// SPDX-License-Identifier: Apache-2.0
// EMIF1/EMIF2 model tests (no SystemC): registers, chip-select decoding, async and
// SDRAM cycle timing, extended wait and timeout, EMIFxCONFIG protection and master select.
#include "dt/soc/f28388d/emif/emif.hpp"
#include "mini_test.hpp"

using namespace dt::soc::f28388d::emif;
using dt::soc::c2000::BusCtx;

namespace {
BusCtx cpu() { return BusCtx{}; }
BusCtx eallow() { BusCtx c; c.eallow = true; return c; }
void W32(dt::soc::c2000::Peripheral& p, uint32_t off, uint32_t v, BusCtx c = BusCtx{}) {
  p.write(off, uint16_t(v), c);
  p.write(off + 1, uint16_t(v >> 16), c);
}
uint32_t R32(dt::soc::c2000::Peripheral& p, uint32_t off) {
  return p.read(off, cpu()) | uint32_t(p.read(off + 1, cpu())) << 16;
}
uint16_t rd(Emif& e, uint32_t a, Ps* t = nullptr, Master m = Master::Cpu1) {
  uint16_t v = 0;
  e.cpu_access(a, v, false, m, false, t);
  return v;
}
void wr(Emif& e, uint32_t a, uint16_t v, Ps* t = nullptr, Master m = Master::Cpu1) { e.cpu_access(a, v, true, m, false, t); }
// CS_CR from field values (each "cycles - 1"), as EMIF_setAsyncTimingParams builds it.
uint32_t cr(unsigned asize, unsigned ta, unsigned rs, unsigned rst, unsigned rh, unsigned ws, unsigned wst, unsigned wh,
            bool ew = false) {
  async::AsyncCsConfig c;
  c.asize = static_cast<async::DataWidth>(asize); c.ta = uint8_t(ta);
  c.r_setup = uint8_t(rs); c.r_strobe = uint8_t(rst); c.r_hold = uint8_t(rh);
  c.w_setup = uint8_t(ws); c.w_strobe = uint8_t(wst); c.w_hold = uint8_t(wh); c.ew = ew;
  return c.encode();
}
}  // namespace

TEST(reset_values) {
  Emif e;
  CHECK_EQ(R32(e, RCSR), RESET_RCSR);
  CHECK_EQ(R32(e, ASYNC_WCCR), 0x80u);
  CHECK_EQ(R32(e, ASYNC_CS2_CR), 0x3FFFFFFDu);
  CHECK_EQ(R32(e, ASYNC_CS4_CR), 0x3FFFFFFDu);
  CHECK_EQ(R32(e, INT_RAW), 0u);
}

TEST(chip_select_windows_and_data) {
  Emif e;
  SramDevice cs2(1 << 22), cs3(1 << 20), cs4(1 << 20), cs0(1 << 24);
  e.attach(2, &cs2); e.attach(3, &cs3); e.attach(4, &cs4); e.attach(0, &cs0);
  wr(e, 0x100005, 0xBEEF);
  CHECK_EQ(cs2.mem()[10], 0xEF); CHECK_EQ(cs2.mem()[11], 0xBE);   // byte offset = word offset x 2, little endian
  CHECK_EQ(rd(e, 0x100005), 0xBEEF);
  wr(e, 0x200000, 0x1234);                                          // second half of the 2M-word CS2 window
  CHECK_EQ(cs2.mem()[0x200000], 0x34);
  wr(e, 0x300001, 0x3333); CHECK_EQ(cs3.mem()[2], 0x33);
  wr(e, 0x380002, 0x4444); CHECK_EQ(cs4.mem()[4], 0x44);
  wr(e, 0x80000003, 0x0C0C); CHECK_EQ(cs0.mem()[6], 0x0C);
  uint16_t v = 0;
  CHECK(!e.cpu_access(0x0FFFFF, v, false));                         // not an EMIF1 window
  CHECK(!e.cpu_access(0x3E0000, v, false));
  Emif e2(Config{2});
  SramDevice m2(8192);
  e2.attach(2, &m2);
  wr(e2, 0x2FFF, 0xABCD);
  CHECK_EQ(m2.mem()[0x1FFE], 0xCD);
  CHECK(!e2.cpu_access(0x3000, v, false));
  Emif alias(Config{1, 100e6, true});                               // 0x200000 window on CS0 [EM-2]
  alias.attach(0, &cs0);
  wr(alias, 0x200001, 0x5A5A);
  CHECK_EQ(cs0.mem()[2], 0x5A);
}

TEST(open_bus_without_a_device) {
  Emif e;
  CHECK_EQ(rd(e, 0x100000), 0xFFFFu);
}

TEST(async_timing_width_and_turnaround) {
  Emif e(Config{1, 100e6});                                         // 10 ns EMxCLK
  SramDevice m(1 << 20);
  e.attach(2, &m);
  W32(e, ASYNC_CS2_CR, cr(1, 1, 0, 3, 0, 1, 4, 1));                // 16 bit: read 1+4+1 = 6, write 2+5+2 = 9 cycles
  Ps t = 0;
  rd(e, 0x100000, &t); CHECK_EQ(t, 60000u);
  rd(e, 0x100001, &t); CHECK_EQ(t, 60000u);
  wr(e, 0x100000, 1, &t); CHECK_EQ(t, 90000u + 20000u);             // direction change: TA + 1 = 2 cycles
  W32(e, ASYNC_CS2_CR, cr(0, 1, 0, 3, 0, 1, 4, 1));                // 8 bit: two bus cycles per CPU word
  rd(e, 0x100000, &t); CHECK_EQ(t, 120000u + 20000u);
  rd(e, 0x100000, &t); CHECK_EQ(t, 120000u);
  W32(e, ASYNC_CS2_CR, cr(2, 1, 0, 3, 0, 1, 4, 1));                // 32 bit: one cycle with byte enables
  rd(e, 0x100000, &t); CHECK_EQ(t, 60000u);
}

TEST(extended_wait_timeout_and_interrupt) {
  Emif e(Config{1, 100e6});
  SramDevice m(1 << 20, 10);
  e.attach(3, &m);
  bool irq = false;
  e.on_irq = [&](bool l) { irq = l; };
  W32(e, ASYNC_CS3_CR, cr(1, 0, 0, 0, 0, 0, 0, 0, true));          // 3 cycles + EMxWAIT
  W32(e, ASYNC_WCCR, 0);                                             // MAX_EXT_WAIT 0: timeout after 16 cycles
  Ps t = 0;
  rd(e, 0x300000, &t); CHECK_EQ(t, 130000u);                        // 3 + 10 wait cycles
  CHECK_EQ(R32(e, INT_RAW), 0u);
  m.set_wait(100);
  e.write(INT_MSK_SET, INT_AT, cpu());
  rd(e, 0x300000, &t); CHECK_EQ(t, 190000u);                        // 3 + 16, then timeout
  CHECK_EQ(R32(e, INT_RAW) & INT_AT, INT_AT);
  CHECK_EQ(R32(e, INT_MSK) & INT_AT, INT_AT);
  CHECK(irq);
  e.write(INT_MSK, INT_AT, cpu());                                   // EMIF_clearAsyncInterruptStatus
  CHECK_EQ(R32(e, INT_RAW), 0u);
  CHECK(!irq);
  W32(e, ASYNC_CS3_CR, cr(1, 0, 0, 0, 0, 0, 0, 0, false));         // EW = 0: EMxWAIT ignored
  rd(e, 0x300000, &t); CHECK_EQ(t, 30000u);
}

TEST(sdram_rows_banks_and_counters) {
  Emif e(Config{1, 100e6});
  SramDevice m(1 << 24);
  e.attach(0, &m);
  // 16-bit SDRAM (NM), 4 banks, 512-word pages, CL 3; T_RCD 2, T_RP 2, T_WR 2 cycles.
  W32(e, SDRAM_TR, (1u << SDTR_T_RCD_S) | (1u << SDTR_T_RP_S) | (1u << SDTR_T_WR_S));
  W32(e, SDRAM_CR, SDCR_NM | (2u << SDCR_IBANK_S) | 1u | (3u << SDCR_CL_S) | SDCR_BIT_11_9_LOCK);
  CHECK_EQ((R32(e, SDRAM_CR) & SDCR_CL_M) >> SDCR_CL_S, 3u);
  CHECK(!(R32(e, SDRAM_CR) & SDCR_BIT_11_9_LOCK));
  Ps t = 0;
  rd(e, 0x80000000, &t); CHECK_EQ(t, 60000u);                       // activate (2) + CL 3 + 1
  rd(e, 0x80000001, &t); CHECK_EQ(t, 40000u);                       // same row: CL + 1
  rd(e, 0x80000000 + (1u << 11), &t); CHECK_EQ(t, 80000u);          // same bank, next row: precharge + activate
  wr(e, 0x80000000 + (1u << 9), 7, &t); CHECK_EQ(t, 40000u);        // bank 1, first activate + write recovery
  CHECK_EQ(R32(e, TOTAL_SDRAM_AR), 4u);
  CHECK_EQ(R32(e, TOTAL_SDRAM_ACTR), 3u);
  W32(e, SDRAM_CR, SDCR_NM | (2u << SDCR_CL_S));                    // CL without the lock bit: unchanged
  CHECK_EQ((R32(e, SDRAM_CR) & SDCR_CL_M) >> SDCR_CL_S, 3u);
}

TEST(config_protection_commit_and_lock) {
  Emif e;
  EmifConfig c(e);
  SramDevice m(1 << 20);
  e.attach(2, &m);
  std::string violation;
  c.on_protected_write = [&](const std::string& r) { violation = r; };
  c.write(CFG_ACCPROT0, ACCPROT_CPUWR, cpu());                       // no EALLOW
  CHECK(violation == "EMIFxACCPROT0");
  CHECK_EQ(e.accprot(), 0u);
  c.write(CFG_ACCPROT0, ACCPROT_CPUWR | ACCPROT_FETCH, eallow());
  wr(e, 0x100000, 0x1111);
  CHECK_EQ(m.mem()[0], 0);                                           // write dropped
  CHECK_EQ(e.violations(), 1u);
  uint16_t v = 0;
  e.cpu_access(0x100000, v, false, Master::Cpu1, true);              // instruction fetch
  CHECK_EQ(e.violations(), 2u);
  e.cpu_access(0x100000, v, true, Master::Dma1);                     // DMA writes are not CPU writes
  CHECK_EQ(e.violations(), 2u);
  c.write(CFG_COMMIT, 1, eallow());
  c.write(CFG_ACCPROT0, 0, eallow());                                // frozen by COMMIT
  CHECK_EQ(e.accprot(), ACCPROT_CPUWR | ACCPROT_FETCH);
  c.write(CFG_LOCK, 1, eallow());
  c.write(CFG_COMMIT, 0, eallow());                                  // frozen by LOCK
  CHECK_EQ(c.read(CFG_COMMIT, cpu()), 1u);
  c.write(CFG_LOCK, 0, eallow());
  c.write(CFG_COMMIT, 0, eallow());
  c.write(CFG_ACCPROT0, 0, eallow());
  CHECK_EQ(e.accprot(), 0u);
}

TEST(master_select_key_and_grab) {
  Emif e;
  EmifConfig c(e);
  SramDevice m(1 << 20);
  e.attach(2, &m);
  wr(e, 0x100000, 0x2222, nullptr, Master::Cpu2);                    // CPU2 has not grabbed EMIF1
  CHECK_EQ(e.violations(), 1u);
  W32(c, CFG_MSEL, 0x12345670u | MSEL_CPU2_G, eallow());             // wrong key
  CHECK_EQ(e.msel(), uint32_t(MSEL_CPU1_NG));
  c.set_writer(Master::Cpu2);
  W32(c, CFG_MSEL, kMselKey | MSEL_CPU2_G, eallow());                // CPU2 grabs
  CHECK_EQ(c.read(CFG_MSEL, cpu()), uint32_t(MSEL_CPU2_G));
  wr(e, 0x100000, 0x2222, nullptr, Master::Cpu2);
  CHECK_EQ(m.mem()[0], 0x22);
  wr(e, 0x100000, 0x1111, nullptr, Master::Cpu1);                    // CPU1 locked out
  CHECK_EQ(e.violations(), 2u);
  c.set_writer(Master::Cpu1);
  W32(c, CFG_MSEL, kMselKey | MSEL_CPU1_G, eallow());                // cannot take it from CPU2
  CHECK_EQ(e.msel(), uint32_t(MSEL_CPU2_G));
  Emif e2(Config{2});
  wr(e2, 0x2000, 1, nullptr, Master::Cpu2);                          // EMIF2 is CPU1 only
  CHECK_EQ(e2.violations(), 1u);
}

TEST(bridge_wiring_hooks) {
  Emif e;
  unsigned last_cs = 0; uint32_t last_cr = 0;
  e.on_async_config = [&](unsigned cs, uint32_t c, uint32_t) { last_cs = cs; last_cr = c; };
  W32(e, ASYNC_CS4_CR, cr(1, 0, 1, 2, 1, 1, 2, 1));
  CHECK_EQ(last_cs, 4u);
  CHECK_EQ(last_cr, e.cs_cr(4));
  e.async_timeout_pulse();                                           // EMIF16 bridge at_pulse
  CHECK_EQ(R32(e, INT_RAW) & INT_AT, INT_AT);
  e.wait_rise();
  CHECK_EQ(R32(e, INT_RAW) & INT_WR_M, 1u << INT_WR_S);
  Emif e2(Config{2});
  W32(e2, ASYNC_CS3_CR, 0);                                          // EMIF2 has CS2 only
  CHECK_EQ(R32(e2, ASYNC_CS3_CR), 0x3FFFFFFDu);
}

int main() { return mt::run_all(); }
