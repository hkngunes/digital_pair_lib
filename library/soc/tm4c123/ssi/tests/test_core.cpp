// SPDX-License-Identifier: Apache-2.0
// SSI core tests (plain C++, no SystemC).
#include <vector>

#include "dt/soc/tm4c123/ssi/ssi_core.hpp"
#include "mini_test.hpp"

using namespace dt::soc::tm4c123::ssi;

namespace {
constexpr Ps US = 1000000;  // 1 microsecond in ps

struct Rig {
  Core c;
  std::vector<Word> words;
  std::vector<std::string> events;
  bool irq = false;
  explicit Rig(unsigned idx = 0) : c(Config{idx}) {
    c.on_word_start = [this](const Word& w) { words.push_back(w); };
    c.on_irq = [this](bool v) { irq = v; };
    c.publisher().set_local_sink([this](const dt::obs::Event& e) { events.push_back(e.type); });
    dt::obs::Hub::instance().set_level(c.publisher().source(), dt::obs::Level::Trace);
  }
  bool saw(const std::string& t) const {
    for (auto& e : events) if (e == t) return true;
    return false;
  }
  // 1 MHz master: 16 MHz / (2 * (1 + 7)).
  void master(uint32_t cr0_low, Ps t = 0) {
    c.write(SSICR1, 0, t);
    c.write(SSICPSR, 2, t);
    c.write(SSICR0, (7u << 8) | cr0_low, t);
    c.write(SSICR1, CR1_SSE, t);
  }
};
}  // namespace

TEST(reset_values) {
  Rig r;
  CHECK_EQ(r.c.peek(SSICR0), 0u);
  CHECK_EQ(r.c.peek(SSICR1), 0u);
  CHECK_EQ(r.c.peek(SSISR), 0x3u);
  CHECK_EQ(r.c.peek(SSIRIS), 0x8u);
  CHECK_EQ(r.c.peek(SSIMIS), 0u);
  CHECK_EQ(r.c.peek(SSICC), 0u);
  CHECK_EQ(r.c.peek(0xFE0), 0x22u);
  CHECK_EQ(r.c.peek(0xFF0), 0x0Du);
  CHECK_EQ(r.c.peek(0xFFC), 0xB1u);
  CHECK(r.c.has_register(SSIDMACTL));
  CHECK(!r.c.has_register(0x028));
  CHECK(!r.c.has_register(0x800));
}

TEST(bit_rate_and_prescale) {
  Rig r;
  CHECK_EQ(r.c.bit_rate_hz(), 0.0);      // CPSDVSR = 0 after reset
  r.c.write(SSICPSR, 3, 0);              // odd: bit 0 reads 0 [S-4]
  CHECK_EQ(r.c.peek(SSICPSR), 2u);
  r.c.write(SSICR0, 7u << 8, 0);
  CHECK_NEAR(r.c.bit_rate_hz(), 1e6, 1e-3);
  r.c.set_sysclk_hz(80e6, 0);
  CHECK_NEAR(r.c.bit_rate_hz(), 5e6, 1e-3);
  r.c.write(SSICC, CC_PIOSC, 0);         // PIOSC is 16 MHz whatever the system clock
  CHECK_NEAR(r.c.bit_rate_hz(), 1e6, 1e-3);
}

TEST(invalid_prescale_blocks_transfer) {
  Rig r;
  r.c.write(SSICR0, 0x7, 0);
  r.c.write(SSICR1, CR1_SSE, 0);
  r.c.write(SSIDR, 0x55, 0);
  CHECK(r.words.empty());
  CHECK(r.saw("invalid_prescale"));
  CHECK_EQ(r.c.peek(SSISR) & SR_BSY, SR_BSY);  // data waits in the FIFO
}

TEST(master_word_timing_and_rx) {
  Rig r;
  r.master(CR0_SPH | 0xF);  // Freescale mode 1, 16 bit
  r.c.write(SSIDR, 0xFFFF, 10 * US);
  CHECK_EQ(r.words.size(), 1u);
  const Word w = r.words[0];
  CHECK_EQ(w.tx, 0xFFFFu);
  CHECK_EQ(w.data_bits, 16u);
  CHECK_EQ(w.mode, 1u);
  CHECK(w.cs_begin);
  CHECK_EQ(w.start, 10 * US);
  CHECK_EQ(w.end, 26 * US);  // 16 clocks at 1 MHz
  CHECK_EQ(r.c.peek(SSISR) & SR_BSY, SR_BSY);
  r.c.complete_word(w.seq, 0x1234, w.end);
  CHECK_EQ(r.c.peek(SSISR), SR_TFE | SR_TNF | SR_RNE);
  CHECK_EQ(r.c.read(SSIDR, w.end), 0x1234u);
  CHECK_EQ(r.c.peek(SSISR), SR_TFE | SR_TNF);
}

TEST(sph1_keeps_fss_low_between_queued_words) {
  Rig r;
  r.master(CR0_SPH | 0x7);  // mode 1, 8 bit
  r.c.write(SSIDR, 0x01, 0);
  r.c.write(SSIDR, 0x02, 0);
  CHECK_EQ(r.words.size(), 1u);
  CHECK(r.c.continues_after_current());
  r.c.complete_word(r.words[0].seq, 0xAA, r.words[0].end);
  CHECK_EQ(r.words.size(), 2u);           // starts at once, no gap
  CHECK(!r.words[1].cs_begin);
  CHECK_EQ(r.words[1].start, r.words[0].end);
  CHECK(!r.c.continues_after_current());
  r.c.complete_word(r.words[1].seq, 0xBB, r.words[1].end);
  CHECK_EQ(r.c.read(SSIDR, 0), 0xAAu);
  CHECK_EQ(r.c.read(SSIDR, 0), 0xBBu);
}

TEST(sph0_pulses_fss_and_waits_a_gap) {
  Rig r;
  r.master(0x7);  // mode 0
  r.c.write(SSIDR, 0x01, 0);
  r.c.write(SSIDR, 0x02, 0);
  CHECK(!r.c.continues_after_current());
  r.c.complete_word(r.words[0].seq, 0, r.words[0].end);
  CHECK_EQ(r.words.size(), 1u);           // gap: one SSIClk with Fss high [S-8]
  CHECK_EQ(r.c.next_deadline(), r.words[0].end + 1 * US);
  r.c.advance(r.words[0].end + 1 * US);
  CHECK_EQ(r.words.size(), 2u);
  CHECK(r.words[1].cs_begin);
}

TEST(tx_and_rx_fifo_interrupts) {
  Rig r;
  r.master(0x7);
  r.c.write(SSIIM, INT_TX | INT_RX, 0);
  CHECK(r.irq);                           // TX FIFO empty -> TXRIS
  r.c.write(SSICR1, 0, 0);                // disable so the FIFO fills
  for (unsigned i = 0; i < 5; ++i) r.c.write(SSIDR, i, 0);
  CHECK_EQ(r.c.peek(SSIRIS) & INT_TX, 0u);  // 5 > half
  CHECK(!r.irq);
  r.c.write(SSICR1, CR1_SSE, 0);          // one word goes to the shifter -> 4 left
  CHECK_EQ(r.c.peek(SSIRIS) & INT_TX, INT_TX);
  for (unsigned i = 0; i < 4; ++i) r.c.complete_word(r.words.back().seq, i, r.words.back().end), r.c.advance(r.words.back().end + 1 * US);
  CHECK_EQ(r.c.rx_fifo_count(), 4u);
  CHECK_EQ(r.c.peek(SSIRIS) & INT_RX, INT_RX);  // half full or more
}

TEST(eot_tx_interrupt) {
  Rig r;
  r.master(0x7);
  r.c.write(SSICR1, CR1_SSE | CR1_EOT, 0);
  r.c.write(SSIDR, 0x11, 0);
  CHECK_EQ(r.c.peek(SSIRIS) & INT_TX, 0u);    // FIFO empty but still shifting
  r.c.complete_word(r.words[0].seq, 0, r.words[0].end);
  CHECK_EQ(r.c.peek(SSIRIS) & INT_TX, INT_TX);
}

TEST(overrun_and_clear) {
  Rig r;
  r.master(0x7);
  for (unsigned i = 0; i < 9; ++i) {
    r.c.write(SSIDR, i, r.words.empty() ? 0 : r.words.back().end + 2 * US);
    r.c.complete_word(r.words.back().seq, i, r.words.back().end);
  }
  CHECK_EQ(r.c.rx_fifo_count(), 8u);
  CHECK_EQ(r.c.peek(SSIRIS) & INT_ROR, INT_ROR);
  CHECK(r.saw("rx_overrun"));
  r.c.write(SSIICR, INT_ROR, 0);
  CHECK_EQ(r.c.peek(SSIRIS) & INT_ROR, 0u);
  CHECK_EQ(r.c.peek(SSISR) & SR_RFF, SR_RFF);
}

TEST(receive_timeout) {
  Rig r;
  r.master(0x7);
  r.c.write(SSIDR, 0x5A, 0);
  const Word w = r.words[0];
  r.c.complete_word(w.seq, 0x5A, w.end);
  CHECK_EQ(r.c.next_deadline(), w.end + 32 * US);
  r.c.advance(w.end + 32 * US);
  CHECK_EQ(r.c.peek(SSIRIS) & INT_RT, INT_RT);
  r.c.write(SSIICR, INT_RT, 0);
  CHECK_EQ(r.c.peek(SSIRIS) & INT_RT, 0u);
}

TEST(loopback_returns_tx) {
  Rig r;
  r.master(0xF);
  r.c.write(SSICR1, CR1_SSE | CR1_LBM, 0);
  r.c.write(SSIDR, 0xBEEF, 0);
  CHECK(r.words[0].loopback);
  r.c.complete_word(r.words[0].seq, 0, r.words[0].end);
  CHECK_EQ(r.c.read(SSIDR, 0), 0xBEEFu);
}

TEST(microwire_and_ti_timing) {
  Rig r;
  r.master((2u << CR0_FRF_SHIFT) | 0xB);  // Microwire, 12-bit reply
  r.c.write(SSIDR, 0x3C5, 0);
  CHECK_EQ(r.words[0].wire_bits, 21u);   // 8 + 1 + 12
  CHECK_EQ(r.words[0].end, 21 * US);
  r.c.complete_word(r.words[0].seq, 0xFABC, r.words[0].end);
  CHECK_EQ(r.c.read(SSIDR, 0), 0xABCu);   // reply masked to 12 bits
  Rig t;
  t.master((1u << CR0_FRF_SHIFT) | 0x7);  // TI, 8 bit
  t.c.write(SSIDR, 0x81, 0);
  CHECK_EQ(t.words[0].end, 9 * US);       // frame pulse clock + 8
}

TEST(slave_fifo_paths) {
  Rig r;
  r.c.write(SSICR0, 0x7, 0);
  r.c.write(SSICR1, CR1_MS | CR1_SSE, 0);
  CHECK(!r.c.master());
  r.c.write(SSIDR, 0xA5, 0);
  CHECK(r.words.empty());                 // a slave never starts on its own
  CHECK_EQ(r.c.slave_next_tx(0), 0xA5u);
  CHECK_EQ(r.c.slave_next_tx(0), 0u);     // underrun [S-12]
  CHECK(r.saw("slave_tx_underrun"));
  r.c.slave_word_done(0x3C, 0);
  CHECK_EQ(r.c.read(SSIDR, 0), 0x3Cu);
  r.c.check_slave_clock(2e6, 0);          // 16 MHz / 12 = 1.33 MHz
  CHECK(r.saw("slave_clock_too_fast"));
}

TEST(config_events_and_reserved) {
  Rig r;
  r.master(0x7);
  r.c.write(SSICR0, (7u << 8) | 0xF, 0);
  CHECK(r.saw("config_while_enabled"));
  r.c.write(SSICR0, 0x1, 0);
  CHECK(r.saw("reserved_value"));
  CHECK_EQ(r.c.data_bits(), 4u);          // [S-10]
}

TEST(reset_drops_word_in_flight) {
  Rig r;
  r.master(0x7);
  r.c.write(SSIDR, 0x42, 0);
  const Word w = r.words[0];
  r.c.reset(1 * US);
  r.c.complete_word(w.seq, 0x99, w.end);
  CHECK_EQ(r.c.rx_fifo_count(), 0u);
  CHECK_EQ(r.c.peek(SSISR), 0x3u);
}

TEST(dma_requests) {
  Rig r;
  bool drx = false, dtx = false;
  r.c.on_dma = [&](bool a, bool b) { drx = a; dtx = b; };
  r.master(0x7);
  r.c.write(SSIDMACTL, DMA_TXDMAE | DMA_RXDMAE, 0);
  CHECK(dtx);
  CHECK(!drx);
  r.c.write(SSIDR, 1, 0);
  r.c.complete_word(r.words[0].seq, 7, r.words[0].end);
  CHECK(drx);
}

// µDMA burst requests (board integration, 2026-12-18): TX FIFO half empty, RX FIFO half full.
TEST(dma_burst_requests) {
  Rig r;
  std::vector<std::pair<bool, bool>> b;
  r.c.on_dma_burst = [&](bool rx, bool tx) { b.push_back({rx, tx}); };
  r.master(CR0_SPH | 0x7);                         // mode 1, 8 bit: queued words follow at once
  r.c.write(SSIDMACTL, DMA_RXDMAE | DMA_TXDMAE, 0);
  CHECK(!b.empty() && b.back().second && !b.back().first);   // empty TX FIFO: burst
  for (unsigned i = 0; i < 6; ++i) r.c.write(SSIDR, i, 0);   // 1 shifting + 5 queued
  CHECK(!b.back().second);
  for (unsigned k = 0; k < 4 && k < r.words.size(); ++k) r.c.complete_word(r.words[k].seq, k, r.words[k].end);
  CHECK_EQ(r.c.rx_fifo_count(), 4u);
  CHECK(b.back().first);                           // RX half full
  CHECK(b.back().second);                          // TX at or below half
}

int main() { return mt::run_all(); }
