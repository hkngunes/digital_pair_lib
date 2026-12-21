// SPDX-License-Identifier: Apache-2.0
// TI C2000Ware f2838x driverlib (epwm.h/.c, adc.h/.c, eqep.h/.c, cmpss.h/.c, xbar.h/.c, compiled
// for the host, unchanged) against the control peripherals (plan step M6). The steps follow the
// C2000Ware examples epwm_ex2 (up-down, AQ, ePWM interrupt), epwm_ex7/ex13 (dead band, sync),
// adc_ex2 (ePWM SOC), eqep_ex2 (unit timer, capture) and cmpss_ex1 (CMPSS -> X-BAR -> DC trip).
// Built only with -DDT_C2000WARE_DIR (see CMakeLists.txt); the host shim of
// soc/f28388d/common/tests sends HWREG/HWREGH to the models.
#include <algorithm>
#include <cstdio>
#include <vector>

#include "adc.h"
#include "c2kw_shim.hpp"
#include "cmpss.h"
#include "dt/soc/c2000/control.hpp"
#include "epwm.h"
#include "eqep.h"
#include "xbar.h"

using dtshim::world;
namespace c2 = dt::soc::c2000;

static int g_fail = 0, g_pass = 0;
#define CHECK(c)                                                              \
  do {                                                                        \
    if (c) ++g_pass;                                                          \
    else { ++g_fail; std::printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } \
  } while (0)

namespace {
constexpr uint64_t NS = 1000, US = 1000000;

struct Rig {
  c2::Gpio gpio{169};
  c2::ControlUnits cu{c2::ControlConfig{16, true, 3, 8, 3.0, 3.3}, gpio};
  uint64_t t = 0;   // model time
  struct Edge { uint64_t t; unsigned pin; bool lv; };
  std::vector<Edge> edges;
  int irq_epwm = 0, irq_tz = 0, irq_adc = 0, irq_qep = 0;
  Rig() {
    world() = dtshim::World{};
    world().access_ps = 5000;   // one SYSCLK per register access
    for (const auto& f : cu.frames()) world().map_words(f.base, f.size, *f.p);
    gpio.on_pin = [this](unsigned p, bool lv, bool) { edges.push_back({t, p, lv}); cu.pin_changed(p); };
    gpio.on_input = [this](unsigned p, bool) { cu.pin_changed(p); };
    gpio.on_ctrl_write = [this](uint32_t) { cu.remap_pins(); };
    cu.on_irq = [this](c2::ControlUnits::Unit u, unsigned, unsigned, unsigned) {
      switch (u) {
        case c2::ControlUnits::Unit::Epwm: ++irq_epwm; break;
        case c2::ControlUnits::Unit::EpwmTz: ++irq_tz; break;
        case c2::ControlUnits::Unit::Adc: ++irq_adc; break;
        case c2::ControlUnits::Unit::Eqep: ++irq_qep; break;
      }
    };
    cu.reset();
    cu.set_clocks(200e6, 100e6, false);   // TBCLKSYNC off while the modules are set up
    world().run_until = [this](dtshim::Ps to) { run_until(to); };
  }
  void run_until(uint64_t to) {
    while (t < to) {
      const uint64_t dt = std::min(to - t, std::max<uint64_t>(1, cu.ps_to_event()));
      t += dt;
      cu.advance(dt);
    }
  }
  void delay(uint64_t ps) { world().now += ps; run_until(world().now); }
  std::vector<Edge> pin(unsigned p) const {
    std::vector<Edge> v;
    for (auto& e : edges) if (e.pin == p) v.push_back(e);
    return v;
  }
};

// GPIO mux by hand (gpio.c is not part of this test): GPIO0/1 = EPWM1A/B, GPIO2/3 = EPWM2A/B,
// GPIO20/21/23 = EQEP1A/B/I.
void pins(Rig& r) {
  r.gpio.ctrl_write(0x06, 0x0055);
  r.gpio.ctrl_write(0x08, 0x4500);
}
}  // namespace

static void test_epwm_ex2() {
  std::printf("epwm_ex2: up-down, AQ on CMPA, interrupt every 3rd zero\n");
  Rig r;
  pins(r);
  EPWM_setTimeBasePeriod(EPWM1_BASE, 2000);
  EPWM_setPhaseShift(EPWM1_BASE, 0U);
  EPWM_setTimeBaseCounter(EPWM1_BASE, 0U);
  EPWM_setCounterCompareValue(EPWM1_BASE, EPWM_COUNTER_COMPARE_A, 500);
  EPWM_setTimeBaseCounterMode(EPWM1_BASE, EPWM_COUNTER_MODE_UP_DOWN);
  EPWM_disablePhaseShiftLoad(EPWM1_BASE);
  EPWM_setClockPrescaler(EPWM1_BASE, EPWM_CLOCK_DIVIDER_1, EPWM_HSCLOCK_DIVIDER_1);
  EPWM_setCounterCompareShadowLoadMode(EPWM1_BASE, EPWM_COUNTER_COMPARE_A, EPWM_COMP_LOAD_ON_CNTR_ZERO);
  EPWM_setActionQualifierAction(EPWM1_BASE, EPWM_AQ_OUTPUT_A, EPWM_AQ_OUTPUT_HIGH, EPWM_AQ_OUTPUT_ON_TIMEBASE_UP_CMPA);
  EPWM_setActionQualifierAction(EPWM1_BASE, EPWM_AQ_OUTPUT_A, EPWM_AQ_OUTPUT_LOW, EPWM_AQ_OUTPUT_ON_TIMEBASE_DOWN_CMPA);
  EPWM_setInterruptSource(EPWM1_BASE, EPWM_INT_TBCTR_ZERO);
  EPWM_enableInterrupt(EPWM1_BASE);
  EPWM_setInterruptEventCount(EPWM1_BASE, 3U);
  CHECK(EPWM_getTimeBasePeriod(EPWM1_BASE) == 2000);
  CHECK(EPWM_getCounterCompareValue(EPWM1_BASE, EPWM_COUNTER_COMPARE_A) == 500);
  r.cu.set_clocks(200e6, 100e6, true);   // SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_TBCLKSYNC)
  r.delay(200 * US);
  // period 2 x 2000 TBCLK = 40 us; high while counter > 500: 2 x 1500 TBCLK = 30 us
  auto a = r.pin(0);
  std::vector<uint64_t> rise, fall;
  for (auto& e : a) (e.lv ? rise : fall).push_back(e.t);
  // the first edges come from the counter's start with TBPRD and CMPA still in their shadows
  // (loaded at the first CTR = 0); from the second period on: 40 us period, 30 us high
  CHECK(rise.size() >= 4);
  CHECK(rise.size() >= 3 && rise[2] - rise[1] == 40 * US);
  bool duty = true;
  for (size_t i = 1; i < rise.size(); ++i) {
    auto f = std::upper_bound(fall.begin(), fall.end(), rise[i]);
    if (f != fall.end() && *f - rise[i] != 30 * US) duty = false;
  }
  CHECK(duty);
  CHECK(r.irq_epwm == 1);   // ETFLG.INT not cleared: one interrupt
  CHECK(EPWM_getEventTriggerInterruptStatus(EPWM1_BASE));
  // the count stopped at 3 while the flag was set: clearing it gives the waiting interrupt
  EPWM_clearEventTriggerInterruptFlag(EPWM1_BASE);
  CHECK(r.irq_epwm == 2);
  EPWM_clearEventTriggerInterruptFlag(EPWM1_BASE);
  r.delay(121 * US);   // 3 more zeros (every 40 us)
  CHECK(r.irq_epwm == 3);
  CHECK(EPWM_getInterruptEventCount(EPWM1_BASE) <= 3);
}

static void test_deadband_sync() {
  std::printf("epwm_ex7/ex13: dead band (active high complementary), sync ePWM1 -> ePWM2\n");
  Rig r;
  pins(r);
  for (uint32_t base : {EPWM1_BASE, EPWM2_BASE}) {
    EPWM_setTimeBasePeriod(base, 999);
    EPWM_setTimeBaseCounterMode(base, EPWM_COUNTER_MODE_UP);
    EPWM_setClockPrescaler(base, EPWM_CLOCK_DIVIDER_1, EPWM_HSCLOCK_DIVIDER_1);
    EPWM_setCounterCompareValue(base, EPWM_COUNTER_COMPARE_A, 400);
    EPWM_setActionQualifierAction(base, EPWM_AQ_OUTPUT_A, EPWM_AQ_OUTPUT_HIGH, EPWM_AQ_OUTPUT_ON_TIMEBASE_ZERO);
    EPWM_setActionQualifierAction(base, EPWM_AQ_OUTPUT_A, EPWM_AQ_OUTPUT_LOW, EPWM_AQ_OUTPUT_ON_TIMEBASE_UP_CMPA);
  }
  EPWM_setRisingEdgeDeadBandDelayInput(EPWM1_BASE, EPWM_DB_INPUT_EPWMA);
  EPWM_setFallingEdgeDeadBandDelayInput(EPWM1_BASE, EPWM_DB_INPUT_EPWMA);
  EPWM_setDeadBandDelayPolarity(EPWM1_BASE, EPWM_DB_RED, EPWM_DB_POLARITY_ACTIVE_HIGH);
  EPWM_setDeadBandDelayPolarity(EPWM1_BASE, EPWM_DB_FED, EPWM_DB_POLARITY_ACTIVE_LOW);
  EPWM_setDeadBandDelayMode(EPWM1_BASE, EPWM_DB_RED, true);
  EPWM_setDeadBandDelayMode(EPWM1_BASE, EPWM_DB_FED, true);
  EPWM_setRisingEdgeDelayCount(EPWM1_BASE, 50);   // 500 ns
  EPWM_setFallingEdgeDelayCount(EPWM1_BASE, 80);  // 800 ns
  EPWM_enableSyncOutPulseSource(EPWM1_BASE, EPWM_SYNC_OUT_PULSE_ON_CNTR_ZERO);
  EPWM_setSyncInPulseSource(EPWM2_BASE, EPWM_SYNC_IN_PULSE_SRC_SYNCOUT_EPWM1);
  EPWM_enablePhaseShiftLoad(EPWM2_BASE);
  EPWM_setPhaseShift(EPWM2_BASE, 300);
  EPWM_setTimeBaseCounter(EPWM2_BASE, 777);
  r.cu.set_clocks(200e6, 100e6, true);
  r.delay(55 * US);
  // A rises 500 ns after the AQ edge (CTR = 0), B (FED, inverted) falls at the AQ edge and
  // rises 800 ns after A fell
  auto a = r.pin(0), b = r.pin(1);
  uint64_t a_r = 0, a_f = 0, b_f = 0, b_r = 0;
  for (auto& e : a) if (e.t > 20 * US) { if (e.lv && !a_r) a_r = e.t; else if (!e.lv && a_r && !a_f) a_f = e.t; }
  for (auto& e : b) if (e.t > 20 * US - 1) { if (!e.lv && !b_f) b_f = e.t; else if (e.lv && b_f && a_f && e.t > a_f && !b_r) b_r = e.t; }
  CHECK(a_r && b_f && a_r - b_f == 500 * NS);
  CHECK(a_f && b_r && b_r - a_f == 800 * NS);
  CHECK(a_f - b_f == 4 * US);   // AQ high for 400 TBCLK
  // ePWM2 locked to ePWM1 + 300
  // both counters at the same instant (two driverlib reads would be one access, 5 ns, apart)
  const unsigned c1 = r.cu.epwm(1).tbctr(), c2v = r.cu.epwm(2).tbctr();
  CHECK((c2v + 1000 - c1) % 1000 == 300);
  CHECK(EPWM_getTimeBaseCounterValue(EPWM2_BASE) != 777);
  CHECK(EPWM_getSyncStatus(EPWM2_BASE));
  EPWM_clearSyncEvent(EPWM2_BASE);
  CHECK(!EPWM_getSyncStatus(EPWM2_BASE));
}

static void test_adc_ex2() {
  std::printf("adc_ex2: ePWM1 SOCA (up CMPA) -> ADCA SOC0, ADCINT1, PPB\n");
  Rig r;
  r.cu.set_analog(0, 0, 2.25);
  ADC_setPrescaler(ADCA_BASE, ADC_CLK_DIV_4_0);
  ADC_setMode(ADCA_BASE, ADC_RESOLUTION_12BIT, ADC_MODE_SINGLE_ENDED);
  ADC_setInterruptPulseMode(ADCA_BASE, ADC_PULSE_END_OF_CONV);
  ADC_enableConverter(ADCA_BASE);
  ADC_setupSOC(ADCA_BASE, ADC_SOC_NUMBER0, ADC_TRIGGER_EPWM1_SOCA, ADC_CH_ADCIN0, 15);
  ADC_setInterruptSource(ADCA_BASE, ADC_INT_NUMBER1, ADC_SOC_NUMBER0);
  ADC_enableInterrupt(ADCA_BASE, ADC_INT_NUMBER1);
  ADC_clearInterruptStatus(ADCA_BASE, ADC_INT_NUMBER1);
  ADC_setupPPB(ADCA_BASE, ADC_PPB_NUMBER1, ADC_SOC_NUMBER0);
  ADC_setPPBReferenceOffset(ADCA_BASE, ADC_PPB_NUMBER1, 3000);
  EPWM_disableADCTrigger(EPWM1_BASE, EPWM_SOC_A);
  EPWM_setADCTriggerSource(EPWM1_BASE, EPWM_SOC_A, EPWM_SOC_TBCTR_U_CMPA);
  EPWM_setADCTriggerEventPrescale(EPWM1_BASE, EPWM_SOC_A, 1);
  EPWM_setCounterCompareValue(EPWM1_BASE, EPWM_COUNTER_COMPARE_A, 0x0800);
  EPWM_setTimeBasePeriod(EPWM1_BASE, 0x1000);
  EPWM_setTimeBaseCounterMode(EPWM1_BASE, EPWM_COUNTER_MODE_STOP_FREEZE);
  EPWM_setClockPrescaler(EPWM1_BASE, EPWM_CLOCK_DIVIDER_1, EPWM_HSCLOCK_DIVIDER_1);
  r.cu.set_clocks(200e6, 100e6, true);
  EPWM_enableADCTrigger(EPWM1_BASE, EPWM_SOC_A);
  EPWM_setTimeBaseCounterMode(EPWM1_BASE, EPWM_COUNTER_MODE_UP);
  int results = 0;
  bool all_ok = true;
  for (int i = 0; i < 5; ++i) {
    while (!ADC_getInterruptStatus(ADCA_BASE, ADC_INT_NUMBER1) && world().now < 2000 * US) r.delay(1 * US);
    if (ADC_readResult(ADCARESULT_BASE, ADC_SOC_NUMBER0) != 3072) all_ok = false;
    ++results;
    ADC_clearInterruptStatus(ADCA_BASE, ADC_INT_NUMBER1);
  }
  CHECK(results == 5 && all_ok && r.irq_adc == 5);
  CHECK(ADC_readPPBResult(ADCARESULT_BASE, ADC_PPB_NUMBER1) == 72);   // 3072 - 3000
  CHECK(!ADC_getInterruptOverflowStatus(ADCA_BASE, ADC_INT_NUMBER1));
  CHECK(EPWM_getADCTriggerFlagStatus(EPWM1_BASE, EPWM_SOC_A));
  // software force
  ADC_setupSOC(ADCA_BASE, ADC_SOC_NUMBER1, ADC_TRIGGER_SW_ONLY, ADC_CH_ADCIN1, 15);
  r.cu.set_analog(0, 1, 0.5);
  ADC_forceSOC(ADCA_BASE, ADC_SOC_NUMBER1);
  r.delay(2 * US);
  CHECK(ADC_readResult(ADCARESULT_BASE, ADC_SOC_NUMBER1) == 682);
}

static void test_eqep_ex2() {
  std::printf("eqep_ex2: quadrature, unit timer latch, capture\n");
  Rig r;
  pins(r);
  r.cu.set_clocks(200e6, 100e6, true);
  EQEP_setDecoderConfig(EQEP1_BASE, EQEP_CONFIG_2X_RESOLUTION | EQEP_CONFIG_QUADRATURE | EQEP_CONFIG_NO_SWAP);
  EQEP_setEmulationMode(EQEP1_BASE, EQEP_EMULATIONMODE_RUNFREE);
  EQEP_setPositionCounterConfig(EQEP1_BASE, EQEP_POSITION_RESET_MAX_POS, 0xFFFFFFFF);
  EQEP_enableUnitTimer(EQEP1_BASE, 200000 - 1);   // 1 ms
  EQEP_setLatchMode(EQEP1_BASE, EQEP_LATCH_UNIT_TIME_OUT);
  EQEP_setCaptureConfig(EQEP1_BASE, EQEP_CAPTURE_CLK_DIV_128, EQEP_UNIT_POS_EVNT_DIV_4);
  EQEP_enableCapture(EQEP1_BASE);
  EQEP_enableInterrupt(EQEP1_BASE, EQEP_INT_UNIT_TIME_OUT);
  EQEP_enableModule(EQEP1_BASE);
  // 4x quadrature at 64 us per count, forward (QA leads)
  static const bool A[4] = {0, 1, 1, 0}, B[4] = {0, 0, 1, 1};
  int ph = 0;
  for (int i = 0; i < 12; ++i) {
    ph = (ph + 1) & 3;
    r.gpio.set_input(20, A[ph]);
    r.gpio.set_input(21, B[ph]);
    r.delay(64 * US);
  }
  CHECK(EQEP_getPosition(EQEP1_BASE) == 12);
  CHECK(EQEP_getDirection(EQEP1_BASE) == 1);
  r.delay(1000 * US - 12 * 64 * US);
  CHECK(r.irq_qep == 1);
  CHECK(EQEP_getInterruptStatus(EQEP1_BASE) & EQEP_INT_UNIT_TIME_OUT);
  CHECK(EQEP_getPositionLatch(EQEP1_BASE) == 12);
  // 4 counts per unit position event, 64 us each: 256 us / (128 x 5 ns) = 400
  CHECK(EQEP_getCapturePeriodLatch(EQEP1_BASE) == 400);
  EQEP_clearInterruptStatus(EQEP1_BASE, EQEP_INT_UNIT_TIME_OUT | EQEP_INT_GLOBAL);
  CHECK(!(EQEP_getInterruptStatus(EQEP1_BASE) & EQEP_INT_UNIT_TIME_OUT));
  for (int i = 0; i < 5; ++i) {
    ph = (ph + 3) & 3;
    r.gpio.set_input(20, A[ph]);
    r.gpio.set_input(21, B[ph]);
    r.delay(10 * US);
  }
  CHECK(EQEP_getPosition(EQEP1_BASE) == 7 && EQEP_getDirection(EQEP1_BASE) == -1);
}

static void test_cmpss_ex1() {
  std::printf("cmpss_ex1: CMPSS1 high -> X-BAR TRIP4 -> DCAEVT1 one-shot trip\n");
  Rig r;
  pins(r);
  CMPSS_enableModule(CMPSS1_BASE);
  CMPSS_configHighComparator(CMPSS1_BASE, CMPSS_INSRC_DAC);
  CMPSS_configDAC(CMPSS1_BASE, CMPSS_DACREF_VDDA | CMPSS_DACVAL_SYSCLK | CMPSS_DACSRC_SHDW);
  CMPSS_setDACValueHigh(CMPSS1_BASE, 2048);
  CMPSS_configOutputsHigh(CMPSS1_BASE, CMPSS_TRIP_ASYNC_COMP | CMPSS_TRIPOUT_ASYNC_COMP);
  CHECK(CMPSS_getDACValueHigh(CMPSS1_BASE) == 2048);
  XBAR_setEPWMMuxConfig(XBAR_TRIP4, XBAR_EPWM_MUX00_CMPSS1_CTRIPH);
  XBAR_enableEPWMMux(XBAR_TRIP4, XBAR_MUX00);
  EPWM_setTimeBasePeriod(EPWM1_BASE, 999);
  EPWM_setTimeBaseCounterMode(EPWM1_BASE, EPWM_COUNTER_MODE_UP);
  EPWM_setClockPrescaler(EPWM1_BASE, EPWM_CLOCK_DIVIDER_1, EPWM_HSCLOCK_DIVIDER_1);
  EPWM_setCounterCompareValue(EPWM1_BASE, EPWM_COUNTER_COMPARE_A, 500);
  EPWM_setActionQualifierAction(EPWM1_BASE, EPWM_AQ_OUTPUT_A, EPWM_AQ_OUTPUT_HIGH, EPWM_AQ_OUTPUT_ON_TIMEBASE_ZERO);
  EPWM_setActionQualifierAction(EPWM1_BASE, EPWM_AQ_OUTPUT_A, EPWM_AQ_OUTPUT_LOW, EPWM_AQ_OUTPUT_ON_TIMEBASE_UP_CMPA);
  EPWM_selectDigitalCompareTripInput(EPWM1_BASE, EPWM_DC_TRIP_TRIPIN4, EPWM_DC_TYPE_DCAH);
  EPWM_setTripZoneDigitalCompareEventCondition(EPWM1_BASE, EPWM_TZ_DC_OUTPUT_A1, EPWM_TZ_EVENT_DCXH_HIGH);
  EPWM_enableTripZoneSignals(EPWM1_BASE, EPWM_TZ_SIGNAL_DCAEVT1);
  EPWM_setTripZoneAction(EPWM1_BASE, EPWM_TZ_ACTION_EVENT_TZA, EPWM_TZ_ACTION_LOW);
  EPWM_enableTripZoneInterrupt(EPWM1_BASE, EPWM_TZ_INTERRUPT_OST);
  r.cu.set_clocks(200e6, 100e6, true);
  r.delay(25 * US);
  CHECK(r.pin(0).size() >= 4);
  r.cu.set_cmpss_input(1, c2::Cmpss::HP, 2.0);   // above 1.65 V
  CHECK(CMPSS_getStatus(CMPSS1_BASE) & CMPSS_STS_HI_FILTOUT);
  CHECK(EPWM_getTripZoneFlagStatus(EPWM1_BASE) & EPWM_TZ_FLAG_OST);
  CHECK(EPWM_getTripZoneFlagStatus(EPWM1_BASE) & EPWM_TZ_FLAG_DCAEVT1);
  CHECK(EPWM_getOneShotTripZoneFlagStatus(EPWM1_BASE) & EPWM_TZ_OST_FLAG_DCAEVT1);
  CHECK(r.irq_tz == 1 && !r.gpio.level(0));
  const size_t n = r.pin(0).size();
  r.cu.set_cmpss_input(1, c2::Cmpss::HP, 1.0);
  r.delay(25 * US);
  CHECK(r.pin(0).size() == n);   // held low
  EPWM_clearTripZoneFlag(EPWM1_BASE, EPWM_TZ_INTERRUPT | EPWM_TZ_FLAG_OST | EPWM_TZ_FLAG_DCAEVT1);
  EPWM_clearOneShotTripZoneFlag(EPWM1_BASE, EPWM_TZ_OST_FLAG_DCAEVT1);
  r.delay(25 * US);
  CHECK(r.pin(0).size() > n + 2);   // switching again
  CHECK(!(EPWM_getTripZoneFlagStatus(EPWM1_BASE) & EPWM_TZ_FLAG_OST));
}

int main() {
  test_epwm_ex2();
  test_deadband_sync();
  test_adc_ex2();
  test_eqep_ex2();
  test_cmpss_ex1();
  std::printf("driverlib ASSERT failures: %d\n", dtshim::assert_failures());
  CHECK(dtshim::assert_failures() == 0);
  std::printf("\n%d passed, %d failed\n", g_pass, g_fail);
  return g_fail ? 1 : 0;
}
