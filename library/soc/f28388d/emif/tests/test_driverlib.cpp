// SPDX-License-Identifier: Apache-2.0
// TI C2000Ware f2838x driverlib emif.h (inline functions, unchanged) against the EMIF
// model. The configuration follows emif_ex1_16bit_asram (async SRAM on CS2) and
// emif_ex3_16bit_sdram_far (SDRAM on CS0); the memory checks are in the spirit of the
// examples' readWriteMem / walkMemAddr / walkMemData. Built only with -DDT_C2000WARE_DIR.
#include "c2kw_shim.hpp"
#include "dt/soc/f28388d/emif/emif.hpp"
#include "emif.h"
#include "mini_test.hpp"

namespace em = dt::soc::f28388d::emif;
using dtshim::world;

namespace {

struct Rig {
  em::Emif emif1{em::Config{1, 200e6}}, emif2{em::Config{2, 200e6}};
  em::EmifConfig cfg1{emif1}, cfg2{emif2};
  em::SramDevice asram{1u << 16}, sdram{1u << 22};
  explicit Rig() {
    world() = dtshim::World{};
    world().map_words(EMIF1_BASE, em::kFrameWords, emif1);
    world().map_words(EMIF2_BASE, em::kFrameWords, emif2);
    world().map_words(EMIF1CONFIG_BASE, em::kConfigWords, cfg1);
    world().map_words(EMIF2CONFIG_BASE, em::kConfigWords, cfg2);
    for (const auto& w : emif1.windows())
      world().map_ext(w.base, w.words, [this](uint32_t a, uint16_t& v, bool wr) { return emif1.cpu_access(a, v, wr); });
    emif1.attach(2, &asram);
    emif1.attach(0, &sdram);
  }
};

// 32-bit accesses as HWREG does them (two 16-bit words on the C28x peripheral bus).
unsigned read_write_mem(uint32_t start, uint32_t words) {
  unsigned err = 0;
  uint32_t d = 0x01234567u;
  for (uint32_t i = 0; i < words; i += 2, d += 0x11111111u) HWREG(start + i) = d;
  d = 0x01234567u;
  for (uint32_t i = 0; i < words; i += 2, d += 0x11111111u) if (HWREG(start + i) != d) ++err;
  return err;
}
unsigned walk_mem_addr(uint32_t start, unsigned addr_bits) {
  unsigned err = 0;
  for (unsigned b = 0; b < addr_bits; ++b) HWREGH(start + (1u << b)) = uint16_t(b + 1);
  for (unsigned b = 0; b < addr_bits; ++b) if (HWREGH(start + (1u << b)) != b + 1) ++err;
  return err;
}
unsigned walk_mem_data(uint32_t start, uint32_t words) {
  unsigned err = 0;
  for (uint32_t i = 0; i < words; ++i) HWREGH(start + i) = uint16_t(1u << (i % 16));
  for (uint32_t i = 0; i < words; ++i) if (HWREGH(start + i) != uint16_t(1u << (i % 16))) ++err;
  return err;
}

}  // namespace

TEST(ex1_async_sram_on_cs2) {
  Rig r;
  EMIF_selectController(EMIF1CONFIG_BASE, EMIF_CONTROLLER_CPU1_G);
  EMIF_setAccessProtection(EMIF1CONFIG_BASE, 0x0);
  EMIF_commitAccessConfig(EMIF1CONFIG_BASE);
  EMIF_lockAccessConfig(EMIF1CONFIG_BASE);
  CHECK_EQ(r.emif1.msel(), uint32_t(em::MSEL_CPU1_G));
  EMIF_setAsyncMode(EMIF1_BASE, EMIF_ASYNC_CS2_OFFSET, EMIF_ASYNC_NORMAL_MODE);
  EMIF_disableAsyncExtendedWait(EMIF1_BASE, EMIF_ASYNC_CS2_OFFSET);
  EMIF_setAsyncDataBusWidth(EMIF1_BASE, EMIF_ASYNC_CS2_OFFSET, EMIF_ASYNC_DATA_WIDTH_16);
  EMIF_AsyncTimingParams tp;
  tp.rSetup = 0; tp.rStrobe = 3; tp.rHold = 0; tp.turnArnd = 0; tp.wSetup = 0; tp.wStrobe = 1; tp.wHold = 0;
  EMIF_setAsyncTimingParams(EMIF1_BASE, EMIF_ASYNC_CS2_OFFSET, &tp);
  const em::async::AsyncCsConfig c = em::async::AsyncCsConfig::decode(r.emif1.cs_cr(2));
  CHECK(c.asize == em::async::DataWidth::Bits16);
  CHECK_EQ(c.r_strobe, 3); CHECK_EQ(c.w_strobe, 1); CHECK(!c.ew); CHECK(!c.ss);
  CHECK_EQ(read_write_mem(0x100000, 0x8000), 0u);
  CHECK_EQ(walk_mem_addr(0x100000, 15), 0u);
  CHECK_EQ(walk_mem_data(0x100000, 0x800), 0u);
  CHECK_EQ(r.emif1.violations(), 0u);
  // Committed and locked: a later protection change does not take effect.
  EMIF_setAccessProtection(EMIF1CONFIG_BASE, EMIF_ACCPROT0_CPUWRPROT);
  CHECK_EQ(r.emif1.accprot(), 0u);
  CHECK_EQ(dtshim::assert_failures(), 0);
}

TEST(async_interrupt_status_api) {
  Rig r;
  EMIF_enableAsyncInterrupt(EMIF1_BASE, EMIF_ASYNC_INT_AT);
  CHECK_EQ(EMIF_getAsyncInterruptStatus(EMIF1_BASE), 0u);
  r.emif1.async_timeout_pulse();
  CHECK_EQ(EMIF_getAsyncInterruptStatus(EMIF1_BASE), uint32_t(EMIF_ASYNC_INT_AT));
  EMIF_clearAsyncInterruptStatus(EMIF1_BASE, EMIF_ASYNC_INT_AT);
  CHECK_EQ(EMIF_getAsyncInterruptStatus(EMIF1_BASE), 0u);
  EMIF_setAsyncMaximumWaitCycles(EMIF1_BASE, 0x20);
  EMIF_setAsyncWaitPolarity(EMIF1_BASE, EMIF_ASYNC_WAIT_POLARITY_HIGH);
  CHECK_EQ(r.emif1.wccr(), 0x10000020u);
  EMIF_enableAsyncExtendedWait(EMIF1_BASE, EMIF_ASYNC_CS3_OFFSET);
  CHECK(em::async::AsyncCsConfig::decode(r.emif1.cs_cr(3)).ew);
}

TEST(ex3_sdram_on_cs0) {
  Rig r;
  EMIF_selectController(EMIF1CONFIG_BASE, EMIF_CONTROLLER_CPU1_G);
  EMIF_setAccessProtection(EMIF1CONFIG_BASE, 0x0);
  EMIF_SyncTimingParams tp;
  tp.tRfc = 0x6U; tp.tRp = 0x1U; tp.tRcd = 0x1U; tp.tWr = 0x1U; tp.tRas = 0x4U; tp.tRc = 0x6U; tp.tRrd = 0x1U;
  EMIF_setSyncTimingParams(EMIF1_BASE, &tp);
  EMIF_setSyncSelfRefreshExitTmng(EMIF1_BASE, 0x7U);
  EMIF_setSyncRefreshRate(EMIF1_BASE, 781);
  EMIF_SyncConfig sc;
  sc.casLatency = EMIF_SYNC_CAS_LAT_3;
  sc.iBank = EMIF_SYNC_BANK_4;
  sc.narrowMode = EMIF_SYNC_NARROW_MODE_TRUE;
  sc.pageSize = EMIF_SYNC_COLUMN_WIDTH_8;
  EMIF_setSyncMemoryConfig(EMIF1_BASE, &sc);
  CHECK_EQ((HWREG(EMIF1_BASE + EMIF_O_SDRAM_CR) & EMIF_SDRAM_CR_CL_M) >> EMIF_SDRAM_CR_CL_S, 3u);
  CHECK_EQ(HWREG(EMIF1_BASE + EMIF_O_SDRAM_RCR), 781u);
  CHECK_EQ(read_write_mem(0x80000000u, 0x1000), 0u);
  CHECK_EQ(walk_mem_addr(0x80000000u, 20), 0u);
  CHECK_EQ(EMIF_getSyncTotalAccesses(EMIF1_BASE), 2 * 0x1000u + 2 * 20u);  // one per 16-bit word, write + read
  CHECK(EMIF_getSyncTotalActivateAccesses(EMIF1_BASE) > 0);
  EMIF_enableSyncSelfRefresh(EMIF1_BASE);
  CHECK(HWREG(EMIF1_BASE + EMIF_O_SDRAM_CR) & EMIF_SDRAM_CR_SR);
  EMIF_disableSyncSelfRefresh(EMIF1_BASE);
  CHECK(!(HWREG(EMIF1_BASE + EMIF_O_SDRAM_CR) & EMIF_SDRAM_CR_SR));
  CHECK_EQ(dtshim::assert_failures(), 0);
}

TEST(emif2_config_without_master_select) {
  Rig r;
  EMIF_setAccessProtection(EMIF2CONFIG_BASE, EMIF_ACCPROT0_CPUWRPROT);
  CHECK_EQ(r.emif2.accprot(), uint32_t(EMIF_ACCPROT0_CPUWRPROT));
  EMIF_unlockAccessConfig(EMIF2CONFIG_BASE);
  EMIF_setAccessProtection(EMIF2CONFIG_BASE, 0);
  CHECK_EQ(r.emif2.accprot(), 0u);
}

int main() {
  const int rc = mt::run_all();
  std::printf("driverlib ASSERT failures: %d\n", dtshim::assert_failures());
  return rc || dtshim::assert_failures();
}
