// SPDX-License-Identifier: Apache-2.0
// uDMA core tests without SystemC. Control structures are written the way TivaWare's
// uDMAChannelControlSet / uDMAChannelTransferSet / uDMAChannelScatterGatherSet do.
#include <cstring>
#include <map>
#include <vector>

#include "dt/soc/tm4c123/udma/udma_core.hpp"
#include "mini_test.hpp"

using namespace dt::soc::tm4c123::udma;

namespace {
constexpr uint32_t SRAM = 0x20000000, SRAM_SIZE = 0x8000;
constexpr uint32_t TABLE = 0x20001000;  // 1 KiB aligned control table
constexpr uint32_t FIFO = 0x4000C000;   // fake peripheral data register (UART0 DR address)

// TivaWare-like constants
constexpr uint32_t SIZE8 = 0x00000000, SIZE32 = 0x22000000, SRC_INC8 = 0, SRC_INC32 = 0x08000000,
                   SRC_NONE = 0x0C000000, DST_INC8 = 0, DST_INC32 = 0x80000000, DST_NONE = 0xC0000000;
uint32_t arb(unsigned n) { unsigned a = 0; while ((1u << a) < n) ++a; return a << 14; }

struct Sys {
  Core core;
  std::vector<uint8_t> sram = std::vector<uint8_t>(SRAM_SIZE, 0);
  std::vector<uint32_t> fifo_writes;
  uint32_t fifo_next = 0x41;
  std::vector<unsigned> done_src, sw_done;
  std::vector<bool> err;
  Ps t = 0;

  explicit Sys(Config c = Config{}) : core(c) {
    core.mem_read = [this](uint32_t a, unsigned n, uint32_t& v, Ps& d) {
      d += 1000;
      if (a == FIFO) { v = fifo_next++; return true; }
      if (a < SRAM || a + n > SRAM + SRAM_SIZE) return false;
      v = 0;
      for (unsigned i = 0; i < n; ++i) v |= uint32_t(sram[a - SRAM + i]) << (8 * i);
      return true;
    };
    core.mem_write = [this](uint32_t a, unsigned n, uint32_t v, Ps& d) {
      d += 1000;
      if (a == FIFO) { fifo_writes.push_back(v); return true; }
      if (a < SRAM || a + n > SRAM + SRAM_SIZE) return false;
      for (unsigned i = 0; i < n; ++i) sram[a - SRAM + i] = uint8_t(v >> (8 * i));
      return true;
    };
    core.on_done = [this](unsigned s, Ps) { done_src.push_back(s); };
    core.on_sw_done = [this](unsigned ch, Ps) { sw_done.push_back(ch); };
    core.on_error_irq = [this](bool l, Ps) { err.push_back(l); };
    wr(reg::CFG, 1);
    wr(reg::CTLBASE, TABLE);
  }
  void wr(uint32_t off, uint32_t v) { core.write(off, v, t); }
  uint32_t rd(uint32_t off) { return core.read(off, t); }
  uint32_t& w32(uint32_t a) { return *reinterpret_cast<uint32_t*>(&sram[a - SRAM]); }
  uint8_t& b8(uint32_t a) { return sram[a - SRAM]; }
  uint32_t sa(unsigned ch, bool alt) const { return TABLE + (alt ? 0x200 : 0) + ch * 16; }
  // uDMAChannelControlSet + uDMAChannelTransferSet
  void setup(unsigned ch, bool alt, uint32_t control, unsigned mode, uint32_t src, uint32_t dst, unsigned n) {
    const uint32_t c = control | (mode & 7) | ((n - 1) << 4);
    const unsigned si = (c >> 26) & 3, di = (c >> 30) & 3;
    w32(sa(ch, alt) + 0) = si == 3 ? src : src + (n << si) - 1;
    w32(sa(ch, alt) + 4) = di == 3 ? dst : dst + (n << di) - 1;
    w32(sa(ch, alt) + 8) = c;
  }
  unsigned run(unsigned max_steps = 100000) {  // step until idle
    unsigned steps = 0;
    while (core.has_work() && steps < max_steps) { auto r = core.step(t); t += r.duration; ++steps; }
    return steps;
  }
  unsigned ctl_size(unsigned ch, bool alt) { uint32_t c = w32(sa(ch, alt) + 8); return (c & 0x3FF7) ? ((c >> 4) & 0x3FF) + 1 : 0; }
  unsigned ctl_mode(unsigned ch, bool alt) { return w32(sa(ch, alt) + 8) & 7; }
};
}  // namespace

TEST(reset_values) {
  Core c;
  CHECK_EQ(c.read(reg::STAT, 0), 0x001F0000u);
  CHECK_EQ(c.read(reg::WAITSTAT, 0), 0x03C3CF00u);
  c.write(reg::CTLBASE, 0x20000123, 0);
  CHECK_EQ(c.read(reg::CTLBASE, 0), 0x20000000u);
  CHECK_EQ(c.read(reg::ALTBASE, 0), 0x20000200u);
  c.write(reg::CFG, 1, 0);
  CHECK_EQ(c.read(reg::STAT, 0), 0x001F0001u);
  CHECK_EQ(c.read(reg::PCELLID0 + 0xC, 0), 0xB1u);
  CHECK(!c.has_register(0x040));
}

TEST(software_auto_memcpy) {
  Sys s;
  for (unsigned i = 0; i < 64; ++i) s.w32(0x20002000 + 4 * i) = 0xA5000000 + i;
  s.setup(30, false, SIZE32 | SRC_INC32 | DST_INC32 | arb(8), 2, 0x20002000, 0x20003000, 64);
  s.wr(reg::ENASET, 1u << 30);
  CHECK(!s.core.has_work());
  s.wr(reg::SWREQ, 1u << 30);
  const unsigned steps = s.run();
  CHECK_EQ(steps, 8u);  // 64 words, arbitration every 8
  for (unsigned i = 0; i < 64; ++i) CHECK_EQ(s.w32(0x20003000 + 4 * i), 0xA5000000 + i);
  CHECK_EQ(s.ctl_size(30, false), 0u);   // uDMAChannelSizeGet() == 0
  CHECK_EQ(s.ctl_mode(30, false), 0u);   // uDMAChannelModeGet() == STOP
  CHECK_EQ(s.rd(reg::ENASET) & (1u << 30), 0u);
  CHECK_EQ(s.rd(reg::CHIS), 1u << 30);
  CHECK_EQ(s.sw_done.size(), 1u);
  CHECK(s.done_src.empty());
  s.wr(reg::CHIS, 1u << 30);
  CHECK_EQ(s.rd(reg::CHIS), 0u);
}

TEST(basic_peripheral_burst) {
  Sys s;  // UART0 TX on channel 9 (encoding 0), 16 bytes, arbitration size 4
  for (unsigned i = 0; i < 16; ++i) s.b8(0x20002000 + i) = uint8_t('a' + i);
  s.setup(9, false, SIZE8 | SRC_INC8 | DST_NONE | arb(4), 1, 0x20002000, FIFO, 16);
  s.wr(reg::ENASET, 1u << 9);
  CHECK(!s.core.has_work());
  s.core.pulse_burst_request(UART0_TX);
  CHECK_EQ(s.run(), 1u);
  CHECK_EQ(s.fifo_writes.size(), 4u);
  CHECK_EQ(s.ctl_size(9, false), 12u);   // written back: 12 left
  CHECK_EQ(s.ctl_mode(9, false), 1u);
  for (int k = 0; k < 3; ++k) { s.core.pulse_burst_request(UART0_TX); s.run(); }
  CHECK_EQ(s.fifo_writes.size(), 16u);
  for (unsigned i = 0; i < 16; ++i) CHECK_EQ(s.fifo_writes[i], uint32_t('a' + i));
  CHECK_EQ(s.done_src.size(), 1u);
  CHECK_EQ(s.done_src.at(0), unsigned(UART0_TX));
  CHECK_EQ(s.rd(reg::ENASET), 0u);
  s.core.pulse_burst_request(UART0_TX);   // channel disabled now: nothing happens
  CHECK_EQ(s.run(), 0u);
}

TEST(level_request_repeats_until_dropped) {
  Sys s;
  s.setup(8, false, SIZE8 | SRC_NONE | DST_INC8 | arb(2), 1, FIFO, 0x20002000, 6);
  s.wr(reg::ENASET, 1u << 8);
  s.core.set_burst_request(UART0_RX, true);
  CHECK_EQ(s.run(), 3u);   // 3 arbitrations of 2 while the level stays high
  CHECK_EQ(s.b8(0x20002000), 0x41);
  CHECK_EQ(s.b8(0x20002005), 0x46);
  CHECK_EQ(s.done_src.size(), 1u);
}

TEST(single_requests_and_useburst) {
  Sys s;
  s.setup(8, false, SIZE8 | SRC_NONE | DST_INC8 | arb(4), 1, FIFO, 0x20002000, 3);
  s.wr(reg::ENASET, 1u << 8);
  s.core.pulse_single_request(UART0_RX);
  s.run();
  CHECK_EQ(s.ctl_size(8, false), 2u);    // a single request moves one item
  s.wr(reg::USEBURSTSET, 1u << 8);
  s.core.pulse_single_request(UART0_RX);
  CHECK_EQ(s.run(), 0u);                 // ignored with USEBURST
  s.core.pulse_burst_request(UART0_RX);
  s.run();
  CHECK_EQ(s.ctl_size(8, false), 0u);    // burst finishes the last 2 (fewer than 4 left)
  CHECK_EQ(s.done_src.size(), 1u);
}

TEST(ping_pong) {
  Sys s;  // UART0 RX ping-pong, two halves of 4 bytes
  const uint32_t c = SIZE8 | SRC_NONE | DST_INC8 | arb(4);
  s.setup(8, false, c, 3, FIFO, 0x20002000, 4);
  s.setup(8, true, c, 3, FIFO, 0x20002100, 4);
  s.wr(reg::ENASET, 1u << 8);
  s.core.pulse_burst_request(UART0_RX);
  s.run();
  CHECK_EQ(s.done_src.size(), 1u);
  CHECK_EQ(s.rd(reg::ALTSET), 1u << 8);   // now on the alternate half
  CHECK_EQ(s.ctl_mode(8, false), 0u);     // primary finished
  s.setup(8, false, c, 3, FIFO, 0x20002200, 4);  // ISR refills the primary
  s.core.pulse_burst_request(UART0_RX);
  s.run();
  CHECK_EQ(s.done_src.size(), 2u);
  CHECK_EQ(s.rd(reg::ALTSET), 0u);
  CHECK_EQ(s.b8(0x20002100), 0x45);
  CHECK(s.rd(reg::ENASET) & (1u << 8));   // primary was refilled: still enabled
  s.core.pulse_burst_request(UART0_RX);
  s.run();
  CHECK_EQ(s.b8(0x20002203), 0x4C);
  CHECK_EQ(s.rd(reg::ENASET) & (1u << 8), 0u);  // alternate not refilled: channel stops
}

namespace {
// uDMATaskStructEntry for a memory scatter-gather task (alternate mode 5, last task auto).
void task(Sys& s, uint32_t at, uint32_t src, uint32_t dst, unsigned n, bool last) {
  const uint32_t c = SIZE32 | SRC_INC32 | DST_INC32 | arb(4) | (last ? 2u : 5u) | ((n - 1) << 4);
  s.w32(at + 0) = src + 4 * n - 1;
  s.w32(at + 4) = dst + 4 * n - 1;
  s.w32(at + 8) = c;
  s.w32(at + 12) = 0;
}
}  // namespace

TEST(memory_scatter_gather) {
  Sys s;
  for (unsigned i = 0; i < 24; ++i) s.w32(0x20004000 + 4 * i) = 0x1000 + i;
  const uint32_t list = 0x20005000;
  task(s, list + 0, 0x20004000, 0x20006000, 8, false);
  task(s, list + 16, 0x20004020, 0x20006100, 8, false);
  task(s, list + 32, 0x20004040, 0x20006200, 8, true);
  // uDMAChannelScatterGatherSet(30, 3, list, 0)
  s.w32(s.sa(30, false) + 0) = list + 3 * 16 - 4;
  s.w32(s.sa(30, false) + 4) = s.sa(30, true) + 12;
  s.w32(s.sa(30, false) + 8) = SIZE32 | SRC_INC32 | DST_INC32 | arb(4) | ((3 * 4 - 1) << 4) | 4;
  s.wr(reg::ALTCLR, 1u << 30);
  s.wr(reg::ENASET, 1u << 30);
  s.wr(reg::SWREQ, 1u << 30);
  s.run();
  for (unsigned i = 0; i < 8; ++i) {
    CHECK_EQ(s.w32(0x20006000 + 4 * i), 0x1000 + i);
    CHECK_EQ(s.w32(0x20006100 + 4 * i), 0x1008 + i);
    CHECK_EQ(s.w32(0x20006200 + 4 * i), 0x1010 + i);
  }
  CHECK_EQ(s.sw_done.size(), 1u);
  CHECK_EQ(s.rd(reg::ENASET), 0u);
}

TEST(peripheral_scatter_gather) {
  Sys s;  // UART0 TX: two tasks of 2 bytes each, request-driven
  s.b8(0x20004000) = 'x'; s.b8(0x20004001) = 'y'; s.b8(0x20004010) = 'z'; s.b8(0x20004011) = 'w';
  const uint32_t list = 0x20005000;
  auto ptask = [&](uint32_t at, uint32_t src, bool last) {
    s.w32(at + 0) = src + 1;
    s.w32(at + 4) = FIFO;
    s.w32(at + 8) = SIZE8 | SRC_INC8 | DST_NONE | arb(4) | (last ? 1u : 7u) | (1u << 4);
  };
  ptask(list, 0x20004000, false);
  ptask(list + 16, 0x20004010, true);
  s.w32(s.sa(9, false) + 0) = list + 2 * 16 - 4;
  s.w32(s.sa(9, false) + 4) = s.sa(9, true) + 12;
  s.w32(s.sa(9, false) + 8) = SIZE32 | SRC_INC32 | DST_INC32 | arb(4) | ((2 * 4 - 1) << 4) | 6;
  s.wr(reg::ENASET, 1u << 9);
  CHECK_EQ(s.run(), 0u);
  s.core.pulse_burst_request(UART0_TX);
  s.run();
  CHECK_EQ(s.fifo_writes.size(), 2u);   // copy of task 1, then task 1 itself
  s.core.pulse_burst_request(UART0_TX);
  s.run();
  CHECK_EQ(s.fifo_writes.size(), 4u);
  CHECK_EQ(s.fifo_writes.at(3), uint32_t('w'));
  CHECK_EQ(s.done_src.size(), 1u);
  CHECK_EQ(s.rd(reg::ENASET), 0u);
}

TEST(priority_and_channel_order) {
  Sys s;
  const uint32_t c = SIZE32 | SRC_INC32 | DST_INC32 | arb(1);
  s.setup(3, false, c, 2, 0x20002000, 0x20003000, 1);
  s.setup(5, false, c, 2, 0x20002000, 0x20003100, 1);
  s.wr(reg::ENASET, (1u << 3) | (1u << 5));
  s.wr(reg::SWREQ, (1u << 3) | (1u << 5));
  CHECK_EQ(s.core.step(0).channel, 3);   // same priority: lower number first
  s.run();
  s.setup(3, false, c, 2, 0x20002000, 0x20003000, 1);
  s.setup(5, false, c, 2, 0x20002000, 0x20003100, 1);
  s.wr(reg::ENASET, (1u << 3) | (1u << 5));
  s.wr(reg::PRIOSET, 1u << 5);
  s.wr(reg::SWREQ, (1u << 3) | (1u << 5));
  CHECK_EQ(s.core.step(0).channel, 5);   // high priority wins
  CHECK_EQ(s.rd(reg::PRIOSET), 1u << 5);
}

TEST(channel_mapping) {
  Sys s;
  s.setup(8, false, SIZE8 | SRC_NONE | DST_INC8 | arb(1), 1, FIFO, 0x20002000, 1);
  s.wr(reg::ENASET, 1u << 8);
  s.wr(reg::CHMAP1, 1u << 0);            // uDMAChannelAssign(UDMA_CH8_UART1RX)
  CHECK_EQ(s.core.source_of(8), int(UART1_RX));
  s.core.pulse_burst_request(UART0_RX);
  CHECK_EQ(s.run(), 0u);
  s.core.pulse_burst_request(UART1_RX);
  CHECK_EQ(s.run(), 1u);
  CHECK_EQ(s.done_src.at(0), unsigned(UART1_RX));
  CHECK_EQ(s.rd(reg::CHASGN), 1u << 8);   // legacy view: secondary
  s.wr(reg::CHASGN, 0);
  CHECK_EQ(s.rd(reg::CHMAP1), 0u);
  s.wr(reg::CHMAP3, 0x3u << 16);         // channel 28 encoding 3 = WTIMER5A
  CHECK_EQ(s.core.source_of(28), int(WTIMER5A));
  CHECK_EQ(source_by_name("adc0_ss3"), int(ADC0_SS3));
  CHECK_STR(source_name(GPIOF), "gpiof");
}

TEST(reqmask_masks_hardware_only) {
  Sys s;
  s.setup(9, false, SIZE8 | SRC_INC8 | DST_NONE | arb(1), 1, 0x20002000, FIFO, 2);
  s.wr(reg::ENASET, 1u << 9);
  s.wr(reg::REQMASKSET, 1u << 9);
  s.core.pulse_burst_request(UART0_TX);
  CHECK_EQ(s.run(), 0u);
  s.wr(reg::SWREQ, 1u << 9);
  CHECK_EQ(s.run(), 1u);
  CHECK_EQ(s.fifo_writes.size(), 1u);
  s.wr(reg::REQMASKCLR, 1u << 9);
  CHECK_EQ(s.run(), 1u);                 // the latched hardware request is served now
  CHECK_EQ(s.done_src.size(), 1u);       // completion of a peripheral channel -> peripheral
}

TEST(bus_error) {
  Sys s;
  s.setup(30, false, SIZE32 | SRC_INC32 | DST_INC32 | arb(4), 2, 0x20002000, 0x30000000, 4);
  s.wr(reg::ENASET, 1u << 30);
  s.wr(reg::SWREQ, 1u << 30);
  s.run();
  CHECK_EQ(s.rd(reg::ERRCLR), 1u);
  CHECK_EQ(s.rd(reg::ENASET), 0u);
  CHECK_EQ(s.err.size(), 1u);
  CHECK(s.err.at(0));
  s.wr(reg::ERRCLR, 1);
  CHECK_EQ(s.rd(reg::ERRCLR), 0u);
  CHECK(!s.err.back());
}

TEST(stop_descriptor_and_master_enable) {
  Sys s;
  s.wr(reg::ENASET, 1u << 30);
  s.wr(reg::CFG, 0);
  s.wr(reg::SWREQ, 1u << 30);
  CHECK(!s.core.has_work());             // master disabled
  s.wr(reg::CFG, 1);
  s.run();                               // zeroed structure = stop: ends at once
  CHECK_EQ(s.sw_done.size(), 1u);
  CHECK_EQ(s.rd(reg::ENASET), 0u);
}

TEST(timing) {
  Config c; c.clk_hz = 80e6; c.arb_overhead_cycles = 4; c.element_cycles = 1;
  Sys s(c);
  s.setup(30, false, SIZE32 | SRC_INC32 | DST_INC32 | arb(4), 2, 0x20002000, 0x20003000, 4);
  s.wr(reg::ENASET, 1u << 30);
  s.wr(reg::SWREQ, 1u << 30);
  auto r = s.core.step(0);
  // 3 control reads + 4*(read+write) + write-back = 12 accesses * 1 ns + 8 cycles * 12.5 ns
  CHECK_EQ(r.duration, Ps(12000 + 100000));
  CHECK_EQ(r.transfers, 4u);
}

int main() { return mt::run_all(); }
