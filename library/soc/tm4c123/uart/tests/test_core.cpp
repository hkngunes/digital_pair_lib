// Unit tests for the TM4C123 UART core (no SystemC kernel).
#include <cmath>
#include <string>
#include <vector>

#include "dt/soc/tm4c123/uart/uart_core.hpp"
#include "mini_test.hpp"

using namespace dt::soc::tm4c123::uart;
using dt::serial::SerialFrame;

namespace {

constexpr double kSys = 16e6;

// Test harness: a core plus a recorder of everything it outputs.
struct H {
  Core c;
  std::vector<std::pair<SerialFrame, Ps>> sent;   // frames at their end time
  std::vector<std::pair<SerialFrame, Ps>> started;
  std::vector<bool> irqs;
  std::vector<std::string> events;
  Ps t = 0;
  explicit H(Config cfg = Config{}) : c(cfg) {
    c.on_tx_frame = [this](const SerialFrame& f, Ps e) { sent.push_back({f, e}); };
    c.on_tx_start = [this](const SerialFrame& f, Ps s) { started.push_back({f, s}); };
    c.on_irq = [this](bool v) { irqs.push_back(v); };
    c.publisher().set_local_sink([this](const dt::obs::Event& e) { events.push_back(e.type); });
    dt::obs::Hub::instance().set_level(c.publisher().source(), dt::obs::Level::Debug);
  }
  uint32_t rd(uint32_t o) { return c.read(o, t); }
  void wr(uint32_t o, uint32_t v) { c.write(o, v, t); }
  void run_until(Ps until) {
    while (c.next_deadline() <= until) { t = c.next_deadline(); c.advance(t); }
    t = until;
    c.advance(t);
  }
  void run_all() { while (c.next_deadline() != kNever) { t = c.next_deadline(); c.advance(t); } }
  // TivaWare-style configuration: divisor from clock and baud, rounded fraction.
  void config(double baud, uint32_t lcrh = (3u << 5) | LCRH_FEN, uint32_t ctl_extra = 0) {
    wr(CTL, rd(CTL) & ~CTL_UARTEN);
    const double brd = c.uart_clk_hz() / (((ctl_extra & CTL_HSE) ? 8.0 : 16.0) * baud);
    const uint32_t i = static_cast<uint32_t>(brd);
    const uint32_t f = static_cast<uint32_t>((brd - i) * 64 + 0.5);
    wr(IBRD, i);
    wr(FBRD, f);
    wr(LCRH, lcrh);
    wr(CTL, CTL_UARTEN | CTL_TXE | CTL_RXE | ctl_extra);
  }
  bool saw(const std::string& ev) const {
    for (auto& e : events) if (e == ev) return true;
    return false;
  }
};

Ps frame_ps(double bit_s, unsigned bits) { return to_ps(bits * bit_s); }

}  // namespace

TEST(reset_values) {
  H h;
  CHECK_EQ(h.rd(FR), 0x90u);
  CHECK_EQ(h.rd(CTL), 0x300u);
  CHECK_EQ(h.rd(IFLS), 0x12u);
  CHECK_EQ(h.rd(LCRH), 0u);
  CHECK_EQ(h.rd(RIS), 0u);
  CHECK_EQ(h.rd(BIT9AMASK), 0xFFu);
  CHECK_EQ(h.rd(PP), 0x3u);
  CHECK_EQ(h.rd(PERIPHID0), 0x11u);   // board log 2026-12-25
  CHECK_EQ(h.rd(PCELLID3), 0xB1u);
  CHECK(h.c.has_register(CC));
  CHECK(!h.c.has_register(0x050));
}

TEST(baud_divisor_latched_by_lcrh) {
  H h;
  h.wr(IBRD, 8);
  h.wr(FBRD, 44);
  CHECK_EQ(h.c.baud(), 0.0);  // not latched yet
  h.wr(LCRH, 3u << 5);
  // 16 MHz / (16 * (8 + 44/64)) = 115107.9 baud (TivaWare 115200 setting)
  CHECK_NEAR(h.c.baud(), 115107.9, 0.1);
  h.wr(IBRD, 1);  // changes nothing until the next LCRH write
  CHECK_NEAR(h.c.baud(), 115107.9, 0.1);
  CHECK_EQ(h.rd(IBRD), 1u);
}

TEST(clock_sources_and_hse) {
  H h;
  h.c.set_sysclk_hz(80e6, 0);
  h.config(115200);
  CHECK_NEAR(h.c.baud(), 115200, 115200 * 0.002);
  h.wr(CTL, 0);
  h.wr(CC, CC_PIOSC);  // divisor stays, clock becomes 16 MHz
  CHECK_NEAR(h.c.uart_clk_hz(), 16e6, 1);
  CHECK_NEAR(h.c.baud(), 115200 * 16e6 / 80e6, 50);
  h.wr(CC, CC_SYSCLK);
  h.config(1e6, (3u << 5), CTL_HSE);  // HSE: ClkDiv = 8, 80 MHz/(8*1M) = 10
  CHECK_EQ(h.rd(IBRD), 10u);
  CHECK_NEAR(h.c.baud(), 1e6, 1);
}

TEST(transmit_timing_and_flags) {
  H h;
  h.config(115200);
  const double bit = h.c.bit_time_s();
  h.wr(DR, 'A');
  CHECK_EQ(h.started.size(), 1u);
  CHECK(h.rd(FR) & FR_BUSY);
  CHECK(h.rd(FR) & FR_TXFE);  // FIFO empty while the shifter works
  h.run_until(frame_ps(bit, 10) - 1);
  CHECK_EQ(h.sent.size(), 0u);
  h.run_until(frame_ps(bit, 10));
  CHECK_EQ(h.sent.size(), 1u);
  CHECK_EQ(h.sent[0].first.data, 'A');
  CHECK_EQ(h.sent[0].first.bit_count(), 10u);
  CHECK(!(h.rd(FR) & FR_BUSY));
  // back to back
  h.wr(DR, 'B');
  h.wr(DR, 'C');
  h.run_all();
  CHECK_EQ(h.sent.size(), 3u);
  CHECK_EQ(h.sent[2].second - h.sent[1].second, frame_ps(bit, 10));
}

TEST(tx_fifo_full_and_overflow) {
  H h;
  h.config(115200);
  h.wr(CTL, 0);  // disabled: data stays in the FIFO
  for (int i = 0; i < 17; ++i) h.wr(DR, 'a' + i);
  CHECK_EQ(h.c.tx_fifo_count(), 16u);
  CHECK(h.rd(FR) & FR_TXFF);
  CHECK(h.rd(FR) & FR_BUSY);
  CHECK(h.saw("tx_overflow"));
  CHECK_EQ(h.started.size(), 0u);
  h.wr(CTL, CTL_UARTEN | CTL_TXE | CTL_RXE);
  h.run_all();
  CHECK_EQ(h.sent.size(), 16u);
  CHECK_EQ(h.sent[15].first.data, 'p');
}

TEST(tx_interrupt_fifo_level_transition) {
  H h;
  h.config(115200);
  h.wr(IM, INT_TX);
  h.wr(CTL, 0);
  for (int i = 0; i < 12; ++i) h.wr(DR, '0' + i);
  CHECK(!(h.rd(RIS) & INT_TX));  // no interrupt just for being below level at start
  h.wr(CTL, CTL_UARTEN | CTL_TXE | CTL_RXE);   // pops one: 11 left
  CHECK(!(h.rd(RIS) & INT_TX));
  const double bit = h.c.bit_time_s();
  h.run_until(frame_ps(bit, 10) * 3 + 1);       // 3 more popped: 8 left -> crosses 1/2
  CHECK(h.rd(RIS) & INT_TX);
  CHECK(h.c.irq_level());
  h.wr(ICR, INT_TX);
  CHECK(!h.c.irq_level());
  h.run_all();
  CHECK(!(h.rd(RIS) & INT_TX));  // no new crossing after the clear
}

TEST(tx_interrupt_without_fifo_and_eot) {
  H h;
  h.config(115200, 3u << 5);  // FEN = 0
  h.wr(DR, 'x');               // goes straight to the shifter -> holding register empty
  CHECK(h.rd(RIS) & INT_TX);
  h.wr(DR, 'y');               // write clears
  CHECK(!(h.rd(RIS) & INT_TX));
  h.run_all();
  CHECK(h.rd(RIS) & INT_TX);
  // EOT: only after the last stop bit
  H e;
  e.config(115200, (3u << 5) | LCRH_FEN, CTL_EOT);
  e.wr(DR, '1');
  e.wr(DR, '2');
  CHECK(!(e.rd(RIS) & INT_TX));
  e.run_until(frame_ps(e.c.bit_time_s(), 10) + 1);
  CHECK(!(e.rd(RIS) & INT_TX));
  e.run_all();
  CHECK(e.rd(RIS) & INT_TX);
}

TEST(receive_basic_and_rx_interrupt) {
  H h;
  h.config(115200, 3u << 5);  // FIFOs off: interrupt per character
  h.wr(IM, INT_RX);
  h.c.receive_frame(dt::serial::make_frame('x', h.c.baud()), 0);
  CHECK(!(h.rd(FR) & FR_RXFE));
  CHECK(h.c.irq_level());
  CHECK_EQ(h.rd(DR), static_cast<uint32_t>('x'));
  CHECK(h.rd(FR) & FR_RXFE);
  CHECK(!h.c.irq_level());
  // FIFO on, level 1/2 (8)
  H f;
  f.config(115200);
  f.wr(IM, INT_RX);
  for (int i = 0; i < 7; ++i) f.c.receive_frame(dt::serial::make_frame('a' + i, f.c.baud()), 0);
  CHECK(!(f.rd(RIS) & INT_RX));
  f.c.receive_frame(dt::serial::make_frame('h', f.c.baud()), 0);
  CHECK(f.rd(RIS) & INT_RX);
  CHECK_EQ(f.rd(DR), static_cast<uint32_t>('a'));  // 7 left -> below level
  CHECK(!(f.rd(RIS) & INT_RX));
}

TEST(receive_timeout) {
  H h;
  h.config(115200);
  h.wr(IM, INT_RT);
  h.c.receive_frame(dt::serial::make_frame('q', h.c.baud()), 0);
  const Ps rt = to_ps(32 * h.c.bit_time_s());
  h.run_until(rt - 1);
  CHECK(!(h.rd(RIS) & INT_RT));
  h.run_until(rt);
  CHECK(h.rd(RIS) & INT_RT);
  CHECK(h.c.irq_level());
  h.rd(DR);  // FIFO empty -> clears
  CHECK(!(h.rd(RIS) & INT_RT));
}

TEST(parity_framing_break_errors) {
  H h;
  h.config(9600, (3u << 5) | LCRH_FEN | LCRH_PEN | LCRH_EPS);  // 8E1
  const double b = h.c.baud();
  SerialFrame good = dt::serial::make_frame(0x55, b, 8, 'E');
  h.c.receive_frame(good, 0);
  CHECK_EQ(h.rd(DR), 0x55u);
  SerialFrame bad = good;
  bad.parity_bit = !bad.parity_bit;
  h.c.receive_frame(bad, 0);
  const uint32_t e = h.rd(DR);
  CHECK_EQ(e, 0x55u | DR_PE);
  CHECK_EQ(h.rd(RSR_ECR), RSR_PE);
  CHECK(h.rd(RIS) & INT_PE);
  h.wr(RSR_ECR, 0);
  CHECK_EQ(h.rd(RSR_ECR), 0u);
  SerialFrame fe = good;
  fe.stop_ok = false;
  h.c.receive_frame(fe, 0);
  CHECK(h.rd(DR) & DR_FE);
  h.c.receive_frame(dt::serial::make_break(0.01, b), 0);
  CHECK_EQ(h.rd(DR), DR_BE | DR_FE);
  CHECK(h.rd(RIS) & INT_BE);
}

TEST(overrun) {
  H h;
  h.config(115200, 3u << 5);  // depth 1
  h.wr(IM, INT_OE);
  h.c.receive_frame(dt::serial::make_frame('1', h.c.baud()), 0);
  h.c.receive_frame(dt::serial::make_frame('2', h.c.baud()), 0);  // lost
  CHECK(h.rd(RSR_ECR) & RSR_OE);
  CHECK(h.c.irq_level());
  CHECK_EQ(h.rd(DR), static_cast<uint32_t>('1'));
  h.c.receive_frame(dt::serial::make_frame('3', h.c.baud()), 0);
  CHECK_EQ(h.rd(DR), static_cast<uint32_t>('3') | DR_OE);  // [U-5]
}

TEST(baud_mismatch_and_word_length) {
  H h;
  h.config(9600);
  // Sender at 19200 while receiver expects 9600: garbled character.
  h.c.receive_frame(dt::serial::make_frame('U', 19200), 0);
  const uint32_t e = h.rd(DR);
  CHECK((e & 0xFF) != 'U' || (e & DR_FE));
  CHECK(h.saw("baud_mismatch"));
  // 2 % off is still received correctly.
  h.c.receive_frame(dt::serial::make_frame('U', 9600 * 1.02), 0);
  CHECK_EQ(h.rd(DR), static_cast<uint32_t>('U'));
  // 7-bit receiver, 8-bit sender: bit 7 lands on the stop bit sample
  H w;
  w.config(9600, (2u << 5) | LCRH_FEN);
  w.c.receive_frame(dt::serial::make_frame(0x41, 9600), 0);  // bit7 = 0 -> framing error
  CHECK_EQ(w.rd(DR), 0x41u | DR_FE);
}

TEST(stick_parity_transmit) {
  H h;
  h.config(115200, (3u << 5) | LCRH_PEN | LCRH_SPS);  // EPS = 0: parity bit = 1
  h.wr(DR, 0x00);
  h.run_all();
  CHECK(h.sent.at(0).first.has_parity && h.sent.at(0).first.parity_bit);
  h.wr(CTL, 0);
  h.wr(LCRH, (3u << 5) | LCRH_PEN | LCRH_SPS | LCRH_EPS);
  h.wr(CTL, CTL_UARTEN | CTL_TXE);
  h.wr(DR, 0xFF);
  h.run_all();
  CHECK(!h.sent.at(1).first.parity_bit);
  CHECK_EQ(h.sent.at(1).first.bit_count(), 11u);
}

TEST(loopback) {
  H h;
  h.config(115200, (3u << 5) | LCRH_FEN, CTL_LBE);
  h.wr(DR, 'L');
  h.run_all();
  CHECK_EQ(h.sent.size(), 0u);
  CHECK_EQ(h.rd(DR), static_cast<uint32_t>('L'));
  h.c.receive_frame(dt::serial::make_frame('X', h.c.baud()), h.t);  // RX pin ignored
  CHECK(h.rd(FR) & FR_RXFE);
}

TEST(nine_bit_mode) {
  H h;
  h.config(115200, (3u << 5) | LCRH_FEN);
  h.wr(BIT9ADDR, BIT9_EN | 0x42);
  h.wr(IM, INT_9BIT);
  auto f9 = [&](uint8_t v, bool addr) {
    SerialFrame f = dt::serial::make_frame(v, h.c.baud());
    f.has_parity = true;
    f.parity_bit = addr;
    return f;
  };
  h.c.receive_frame(f9(0x10, false), 0);  // data before any address: dropped
  CHECK_EQ(h.c.rx_fifo_count(), 0u);
  h.c.receive_frame(f9(0x42, true), 0);   // our address
  CHECK(h.c.irq_level());
  h.c.receive_frame(f9(0x11, false), 0);
  h.c.receive_frame(f9(0x43, true), 0);   // other address
  h.c.receive_frame(f9(0x12, false), 0);  // dropped
  CHECK_EQ(h.c.rx_fifo_count(), 2u);
  CHECK_EQ(h.rd(DR), 0x42u);
  CHECK_EQ(h.rd(DR), 0x11u);
}

TEST(flow_control_uart1) {
  Config cfg;
  cfg.index = 1;
  cfg.flow_control = true;
  H h(cfg);
  h.config(115200, (3u << 5) | LCRH_FEN, CTL_CTSEN | CTL_RTSEN);
  h.c.set_cts(false, 0);
  h.wr(DR, 'z');
  CHECK_EQ(h.started.size(), 0u);  // CTS deasserted: held
  CHECK(!(h.rd(FR) & FR_CTS));
  CHECK(h.rd(RIS) & INT_CTS);
  h.c.set_cts(true, 0);
  CHECK_EQ(h.started.size(), 1u);
  CHECK(h.rd(FR) & FR_CTS);
  CHECK(h.c.rts_asserted());  // RX FIFO below level
  for (int i = 0; i < 8; ++i) h.c.receive_frame(dt::serial::make_frame('r', h.c.baud()), h.t);
  CHECK(!h.c.rts_asserted());
}

TEST(break_transmit) {
  H h;
  h.config(115200);
  h.wr(LCRH, h.rd(LCRH) | LCRH_BRK);
  CHECK_EQ(h.started.size(), 1u);
  CHECK(h.started[0].first.is_break);
  h.t = to_ps(1e-3);
  h.wr(LCRH, h.rd(LCRH) & ~LCRH_BRK);
  CHECK_EQ(h.sent.size(), 1u);
  CHECK(h.sent[0].first.is_break);
  CHECK_NEAR(h.sent[0].first.break_s, 1e-3, 1e-9);
  CHECK(!h.saw("config_while_enabled"));  // BRK may change while enabled
}

TEST(config_warning_and_invalid_baud) {
  H h;
  h.config(115200);
  h.wr(IBRD, 5);  // while enabled
  CHECK(h.saw("config_while_enabled"));
  H z;
  z.wr(IBRD, 0);
  z.wr(LCRH, 3u << 5);
  CHECK(z.saw("invalid_baud"));
  z.wr(CTL, CTL_UARTEN | CTL_TXE);
  z.wr(DR, 'n');
  CHECK_EQ(z.started.size(), 0u);
}

TEST(disable_mid_character_completes_it) {
  H h;
  h.config(115200);
  h.wr(DR, '1');
  h.wr(DR, '2');
  h.wr(CTL, CTL_TXE | CTL_RXE);  // UARTEN off while '1' is shifting
  h.run_all();
  CHECK_EQ(h.sent.size(), 1u);
  CHECK_EQ(h.c.tx_fifo_count(), 1u);
}

// µDMA burst requests (board integration, 2026-12-18): RX at the IFLS RX level, TX at the
// IFLS TX level; the single requests keep their old meaning.
TEST(dma_burst_requests) {
  H h;
  std::vector<std::pair<bool, bool>> burst;
  h.c.on_dma_burst = [&](bool r, bool t) { burst.push_back({r, t}); };
  h.config(115200);                               // FIFOs on, IFLS reset = 1/2 (8 entries)
  h.wr(DMACTL, DMA_RXDMAE | DMA_TXDMAE);
  CHECK(!burst.empty() && burst.back().second);   // TX FIFO empty -> TX burst
  CHECK(!burst.back().first);
  for (int i = 0; i < 7; ++i) h.c.receive_frame(dt::serial::make_frame('a' + i, h.c.baud()), 0);
  CHECK(!burst.back().first);                     // 7 < 8: no RX burst yet
  h.c.receive_frame(dt::serial::make_frame('h', h.c.baud()), 0);
  CHECK(burst.back().first);                      // 8 entries: RX burst
  for (int i = 0; i < 12; ++i) h.wr(DR, 'A' + i);  // TX FIFO above its level
  CHECK(!burst.back().second);
  h.wr(DMACTL, 0);
  CHECK(!burst.back().first && !burst.back().second);
}

int main() { return mt::run_all(); }
