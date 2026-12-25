// SPDX-License-Identifier: Apache-2.0
// Unit tests for the TM4C123 System Control core model (no SystemC).
#include <string>
#include <vector>

#include "dt/soc/tm4c123/sysctl/sysctl_core.hpp"
#include "firmware_sequences.hpp"
#include "mini_test.hpp"

using namespace dt::soc::tm4c123::sysctl;
using namespace dt::soc::tm4c123::sysctl::bits;

// Bus adapter: every access takes `step` seconds of CPU time (LT local time).
struct CoreBus {
  Core& c;
  double t = 0.0;
  double step = 0.1e-6;
  unsigned accesses = 0;
  uint32_t read(uint32_t off) { t += step; ++accesses; return c.read(off, t); }
  void write(uint32_t off, uint32_t v) { t += step; ++accesses; c.write(off, v, t); }
};

struct EventLog {
  std::vector<dt::obs::Event> ev;
  explicit EventLog(Core& c) {
    c.publisher().set_local_sink([this](const dt::obs::Event& e) { ev.push_back(e); });
    dt::obs::Hub::instance().set_level(c.publisher().source(), dt::obs::Level::Debug);
  }
  int count(const std::string& type, const std::string& key = "", const std::string& val = "") const {
    int n = 0;
    for (auto& e : ev)
      if (e.type == type && (key.empty() || (e.data.count(key) && e.data.at(key) == val))) ++n;
    return n;
  }
};

TEST(reset_state_runs_on_piosc_16mhz) {
  Core c;
  CHECK_EQ(c.peek(reg::RCC), 0x078E3AD1u);
  CHECK_EQ(c.peek(reg::RCC2), 0x07C06810u);
  CHECK_EQ(c.peek(reg::PLLSTAT), 0u);
  CHECK_EQ(c.peek(reg::RESC), RESC_POR);
  CHECK_NEAR(c.sysclk_hz(), 16e6, 1);
  CHECK(!c.clocks().pll_locked);
  CHECK_EQ(c.peek(reg::DID1) & 0x00FF0000u, 0x00A10000u);   // PRTNO TM4C123GH6PM [TW]
  CHECK_EQ(c.peek(reg::DID0) & 0x00FF0000u, 0x00050000u);   // CLASS TM4C123 [TW]
  CHECK_EQ(c.peek(reg::SYSPROP) & 1u, 1u);                   // FPU
  // Values read from a real EK-TM4C123GXL (board log 2026-12-25) (A-7, A-16, A-17)
  CHECK_EQ(c.peek(reg::DID0), 0x18050102u);
  CHECK_EQ(c.peek(reg::DC2), 0x030FF337u);
  CHECK_EQ(c.peek(reg::DC3), 0xBFFF8FFFu);
  CHECK_EQ(c.peek(reg::DC4), 0x0004F03Fu);
  CHECK_EQ(c.peek(reg::SYSPROP), 0x00001D31u);
  CHECK_EQ(c.peek(reg::GPIOHBCTL), 0x00007E00u);
  for (uint32_t w : {4u, 9u, 11u, 12u, 18u, 19u, 20u, 21u}) {
    CHECK(c.is_mapped(reg::PP_BASE + 4 * w));
    CHECK_EQ(c.peek(reg::PP_BASE + 4 * w), 0u);
  }
  CHECK(!c.is_mapped(reg::RCGC_BASE + 0x10));                // other blocks: not read on the board
  CHECK_EQ(c.peek(reg::PP_BASE + 0x08), 0x3Fu);              // PPGPIO: ports A-F
  CHECK_EQ(c.peek(reg::PP_BASE + 0x18), 0xFFu);              // PPUART: UART0-7
  CHECK_EQ(c.peek(reg::PR_BASE + 0x08), 0u);
  CHECK(!c.is_mapped(0x00C));   // reserved
  CHECK(c.is_mapped(reg::RCGC_BASE + 0x08));
  CHECK(std::string(c.reg_name(reg::PR_BASE + 0x18)) == "PRUART");
}

TEST(pllfreq_for_16mhz_crystal) {
  const PllParams p = pll_params_for_xtal(kXtal16MHz);
  CHECK(p.valid);
  CHECK_EQ(p.mint, 50u);
  CHECK_EQ(p.n, 1u);
  CHECK_EQ(p.mfrac, 0u);
  // every supported crystal gives a 400 MHz VCO (within MFRAC resolution)
  for (uint32_t x = kXtalMinPll; x <= kXtalMaxPll; ++x) {
    const PllParams q = pll_params_for_xtal(x);
    const double vco = kXtalHz[x] / ((q.q + 1.0) * (q.n + 1.0)) * (q.mint + q.mfrac / 1024.0);
    CHECK_NEAR(vco, 400e6, 400e6 * 2e-4);
  }
  CHECK(!pll_params_for_xtal(0x05).valid);
}

TEST(valvano_pll_init_reaches_80mhz) {
  Core c;
  EventLog log(c);
  CoreBus b{c};
  CHECK(fw::valvano_pll_init(b));
  CHECK_NEAR(c.sysclk_hz(), 80e6, 1);
  CHECK(c.clocks().pll_locked);
  CHECK_EQ(c.peek(reg::PLLSTAT), 1u);
  CHECK_NEAR(c.clocks().pll_vco_hz, 400e6, 1);
  // the poll loop took about pll_lock_s of CPU time
  CHECK(b.t >= c.config().pll_lock_s);
  CHECK(b.t < c.config().pll_lock_s + 20e-6);
  CHECK(log.count("pll_lock") == 1);
  CHECK(log.count("config_warning", "reason", "sysclk_above_maximum") == 0);
  // the MOSC was started although MOSCDIS is still 1 (A-12)
  CHECK(c.peek(reg::RCC) & RCC_MOSCDIS);
  CHECK_NEAR(c.clocks().mosc_hz, 16e6, 1);
}

TEST(tivaware_80mhz_and_clockget) {
  Core c;
  CoreBus b{c};
  CHECK(fw::tivaware_clock_set(b, fw::SYSCTL_SYSDIV_2_5 | fw::SYSCTL_USE_PLL | fw::SYSCTL_XTAL_16MHZ |
                                      fw::SYSCTL_OSC_MAIN));
  CHECK_NEAR(c.sysclk_hz(), 80e6, 1);
  CHECK_EQ(c.peek(reg::RCC) & RCC_MOSCDIS, 0u);   // TivaWare enables the MOSC explicitly
  CHECK(c.peek(reg::RIS) & INT_MOSCPUP);
  // SysCtlClockGet on the model: PLLFREQ0/1 math gives 80 MHz, then the DC1
  // MINSYSDIV cap applies. With the default DC1 (A-7) that is 66.666666 MHz,
  // the TivaWare behaviour reported for TM4C123 at 80 MHz.
  CHECK_EQ(fw::tivaware_clock_get(b), 66666666u);
  Config cfg;
  cfg.dc1 = 0x13331FFF;  // MINSYSDIV = 1 (80 MHz)
  Core c2(cfg);
  CoreBus b2{c2};
  fw::tivaware_clock_set(b2, fw::SYSCTL_SYSDIV_2_5 | fw::SYSCTL_USE_PLL | fw::SYSCTL_XTAL_16MHZ | fw::SYSCTL_OSC_MAIN);
  CHECK_EQ(fw::tivaware_clock_get(b2), 80000000u);
}

TEST(tivaware_40mhz_50mhz_and_osc_modes) {
  struct Case { uint32_t cfg; double hz; } cases[] = {
      {fw::SYSCTL_SYSDIV_5 | fw::SYSCTL_USE_PLL | fw::SYSCTL_XTAL_16MHZ | fw::SYSCTL_OSC_MAIN, 40e6},
      {fw::SYSCTL_SYSDIV_4 | fw::SYSCTL_USE_PLL | fw::SYSCTL_XTAL_16MHZ | fw::SYSCTL_OSC_MAIN, 50e6},
      {fw::SYSCTL_SYSDIV_1 | fw::SYSCTL_USE_OSC | fw::SYSCTL_XTAL_16MHZ | fw::SYSCTL_OSC_MAIN, 16e6},
      {fw::SYSCTL_SYSDIV_4 | fw::SYSCTL_USE_OSC | fw::SYSCTL_XTAL_16MHZ | fw::SYSCTL_OSC_INT, 4e6},
      {fw::SYSCTL_SYSDIV_5 | fw::SYSCTL_USE_PLL | fw::SYSCTL_XTAL_16MHZ | fw::SYSCTL_OSC_INT, 40e6},
  };
  for (auto& k : cases) {
    Core c;
    CoreBus b{c};
    fw::tivaware_clock_set(b, k.cfg);
    CHECK_NEAR(c.sysclk_hz(), k.hz, 1);
    if (c.sysclk_hz() <= 50e6) CHECK_NEAR(fw::tivaware_clock_get(b), k.hz, 1);
  }
}

TEST(pll_not_used_before_lock_and_relock_on_xtal_change) {
  Core c;
  EventLog log(c);
  double t = 1e-3;
  c.write(reg::RCC2, c.peek(reg::RCC2) | RCC2_USERCC2, t);
  c.write(reg::RCC, (c.peek(reg::RCC) & ~RCC_XTAL_M) | (kXtal16MHz << RCC_XTAL_S), t);
  // OSCSRC2 = MOSC, PWRDN2 = 0, BYPASS2 = 0 at once, DIV400 /5
  uint32_t r2 = c.peek(reg::RCC2);
  r2 &= ~(RCC2_OSCSRC2_M | RCC2_PWRDN2 | RCC2_BYPASS2 | 0x1FC00000u);
  r2 |= RCC2_DIV400 | (4u << 22);
  c.write(reg::RCC2, r2, t);
  CHECK_NEAR(c.sysclk_hz(), 16e6, 1);  // runs from the MOSC until locked (A-3)
  CHECK(log.count("config_warning", "reason", "pll_selected_before_lock") == 1);
  c.advance(t + c.config().pll_lock_s);
  CHECK_NEAR(c.sysclk_hz(), 80e6, 1);
  // changing XTAL re-locks (A-2) and gives a mismatch warning (8 MHz setting, 16 MHz crystal)
  t += 1e-3;
  c.write(reg::RCC, (c.peek(reg::RCC) & ~RCC_XTAL_M) | (0x0Eu << RCC_XTAL_S), t);
  CHECK_EQ(c.peek(reg::PLLSTAT), 0u);
  CHECK(log.count("pll_unlock") == 1);
  c.advance(t + c.config().pll_lock_s);
  CHECK_NEAR(c.sysclk_hz(), 160e6, 1);  // PLL multiplies the real crystal
  CHECK(log.count("config_warning", "reason", "sysclk_above_maximum") == 1);
}

TEST(peripheral_clock_gating_and_ready) {
  Core c;
  EventLog log(c);
  const double t0 = 1e-3;
  c.write(reg::RCGC_BASE + 0x08, 0x20, t0);  // RCGCGPIO: port F
  CHECK(c.periph(Periph::GPIO, 5).clk_en);
  CHECK_EQ(c.read(reg::PR_BASE + 0x08, t0), 0u);           // not yet ready
  CHECK_EQ(c.read(reg::RCGC2, t0) & 0x3Fu, 0x20u);         // legacy view (A-4)
  const double ready_t = t0 + 3.0 / 16e6;
  CHECK_EQ(c.read(reg::PR_BASE + 0x08, ready_t), 0x20u);   // after pr_delay_cycles
  CHECK(c.periph(Periph::GPIO, 5).ready);
  CHECK(!c.periph(Periph::GPIO, 4).clk_en);
  // legacy write sets the new register
  c.write(reg::RCGC1, 1u << 0, ready_t);                   // UART0 via RCGC1
  CHECK_EQ(c.peek(reg::RCGC_BASE + 0x18), 1u);
  c.write(reg::RCGC0, 0x00000300u, ready_t);               // ADC0SPD only (storage)
  CHECK_EQ(c.peek(reg::RCGC0), 0x00000300u);
  // bits of absent instances are ignored
  c.write(reg::RCGC_BASE + 0x08, 0xFFu, ready_t);
  CHECK_EQ(c.peek(reg::RCGC_BASE + 0x08), 0x3Fu);
  // clearing the gate drops ready at once
  c.write(reg::RCGC_BASE + 0x08, 0x00, ready_t + 1e-6);
  CHECK_EQ(c.peek(reg::PR_BASE + 0x08), 0u);
  CHECK(log.count("periph_ready", "periph", "gpiof") == 1);
}

TEST(software_peripheral_reset) {
  Core c;
  double t = 1e-3;
  c.write(reg::RCGC_BASE + 0x18, 0x1, t);  // UART0 clock
  c.advance(t += 1e-6);
  CHECK(c.periph(Periph::UART, 0).ready);
  c.write(reg::SR_BASE + 0x18, 0x1, t);    // SRUART: hold in reset
  CHECK(c.periph(Periph::UART, 0).in_reset);
  CHECK(!c.periph(Periph::UART, 0).ready);
  CHECK_EQ(c.peek(reg::SRCR1) & 1u, 1u);   // legacy view
  c.write(reg::SR_BASE + 0x18, 0x0, t += 1e-6);
  CHECK(!c.periph(Periph::UART, 0).in_reset);
  c.advance(t + 1e-6);
  CHECK(c.periph(Periph::UART, 0).ready);
}

TEST(interrupt_status_mask_and_clear) {
  Core c;
  double t = 1e-3;
  c.write(reg::IMC, INT_PLLL, t);
  c.write(reg::RCC, c.peek(reg::RCC) & ~RCC_PWRDN, t);  // power up PLL (PIOSC reference)
  CHECK(!c.irq());
  c.advance(t + c.config().pll_lock_s);
  CHECK(c.peek(reg::RIS) & INT_PLLL);
  CHECK_EQ(c.peek(reg::MISC), INT_PLLL);
  CHECK(c.irq());
  c.write(reg::MISC, INT_PLLL, t + 1e-3);                // write 1 to clear
  CHECK_EQ(c.peek(reg::RIS) & INT_PLLL, 0u);
  CHECK(!c.irq());
  CHECK_EQ(c.peek(reg::PLLSTAT), 1u);                    // lock status itself stays
  c.write(reg::RIS, 0xFFFFFFFF, t + 1e-3);               // read-only
  CHECK_EQ(c.peek(reg::RIS), 0u);
}

TEST(reset_causes) {
  Core c;
  CoreBus b{c};
  fw::valvano_pll_init(b);
  c.write(reg::RCGC_BASE + 0x08, 0x3F, b.t);
  c.system_reset(RESC_SW, b.t + 1e-6);
  CHECK_EQ(c.peek(reg::RESC), RESC_POR | RESC_SW);
  CHECK_NEAR(c.sysclk_hz(), 16e6, 1);          // back to PIOSC
  CHECK_EQ(c.peek(reg::RCC2), 0x07C06810u);
  CHECK_EQ(c.peek(reg::RCGC_BASE + 0x08), 0u);
  c.write(reg::RESC, 0, b.t + 2e-6);           // software clears the causes
  CHECK_EQ(c.peek(reg::RESC), 0u);
  c.system_reset(RESC_WDT0, b.t + 3e-6);
  c.system_reset(RESC_EXT, b.t + 4e-6);
  CHECK_EQ(c.peek(reg::RESC), RESC_WDT0 | RESC_EXT);
  c.power_on_reset(b.t + 5e-6);
  CHECK_EQ(c.peek(reg::RESC), RESC_POR);
}

TEST(mosc_validation_failure_resets) {
  Config cfg;
  cfg.mosc_hz = 0;  // no crystal fitted
  Core c(cfg);
  EventLog log(c);
  double t = 1e-3;
  c.write(reg::MOSCCTL, MOSCCTL_CVAL, t);
  c.write(reg::RCC, c.peek(reg::RCC) & ~RCC_MOSCDIS, t);
  CHECK(log.count("mosc_fault") == 1);
  CHECK_EQ(c.peek(reg::RESC), RESC_POR | RESC_MOSCFAIL);
  CHECK_EQ(c.peek(reg::MOSCCTL), 0u);  // reset happened
  // with MOSCIM = 1 the fault becomes an interrupt and the clock falls back to PIOSC (A-10)
  Core d;
  t = 1e-3;
  d.write(reg::RCC2, (d.peek(reg::RCC2) | RCC2_USERCC2) & ~RCC2_OSCSRC2_M, t);  // run from MOSC
  d.advance(t += 2e-3);
  CHECK_NEAR(d.sysclk_hz(), 16e6, 1);
  d.write(reg::MOSCCTL, MOSCCTL_CVAL | MOSCCTL_MOSCIM, t);
  d.write(reg::IMC, INT_MOF, t);
  d.set_mosc_failed(true, t += 1e-6);
  CHECK(d.peek(reg::RIS) & INT_MOF);
  CHECK(d.irq());
  CHECK_NEAR(d.sysclk_hz(), 16e6, 1);  // PIOSC
  CHECK_EQ(d.peek(reg::RESC), RESC_POR);
}

TEST(mosc_powerup_flag) {
  Core c;
  double t = 1e-3;
  c.write(reg::RCC, c.peek(reg::RCC) & ~RCC_MOSCDIS, t);
  CHECK_EQ(c.peek(reg::RIS) & INT_MOSCPUP, 0u);
  c.advance(t + c.config().mosc_startup_s);
  CHECK(c.peek(reg::RIS) & INT_MOSCPUP);
}

TEST(pwm_divider_and_bypass_divider) {
  Core c;
  double t = 1e-3;
  // PIOSC / (SYSDIV+1) with USESYSDIV, BYPASS: 16 MHz / 4
  uint32_t rcc = c.peek(reg::RCC);
  rcc = (rcc & ~RCC_SYSDIV_M) | (3u << RCC_SYSDIV_S) | RCC_USESYSDIV;
  rcc = (rcc & ~RCC_PWMDIV_M) | (2u << RCC_PWMDIV_S) | RCC_USEPWMDIV;   // /8
  c.write(reg::RCC, rcc, t);
  CHECK_NEAR(c.sysclk_hz(), 4e6, 1);
  CHECK_NEAR(c.clocks().pwm_hz, 0.5e6, 1);
  // LFIOSC and PIOSC/4 sources
  c.write(reg::RCC, (rcc & ~(RCC_USESYSDIV | RCC_OSCSRC_M)) | (OSC_LFIOSC << RCC_OSCSRC_S), t);
  CHECK_NEAR(c.sysclk_hz(), 30e3, 1);
  c.write(reg::RCC2, (c.peek(reg::RCC2) & ~RCC2_OSCSRC2_M) | RCC2_USERCC2 | (OSC_32K << RCC2_OSCSRC2_S), t);
  CHECK_NEAR(c.sysclk_hz(), 32768, 1e-6);
}

TEST(sleep_gating_with_acg_and_deep_sleep_clock) {
  Core c;
  double t = 1e-3;
  c.write(reg::RCGC_BASE + 0x18, 0x3, t);   // UART0, UART1 run
  c.write(reg::SCGC_BASE + 0x18, 0x1, t);   // UART0 in sleep
  c.write(reg::DCGC_BASE + 0x18, 0x0, t);
  c.set_power_mode(PowerMode::Sleep, t);
  CHECK(c.periph(Periph::UART, 1).clk_en);  // ACG = 0: run gating stays
  c.write(reg::RCC, c.peek(reg::RCC) | RCC_ACG, t);
  CHECK(c.periph(Periph::UART, 0).clk_en);
  CHECK(!c.periph(Periph::UART, 1).clk_en);
  c.write(reg::DSLPCLKCFG, (1u << DSLP_O_S) | (3u << DSLP_D_S), t);  // PIOSC / 4
  c.set_power_mode(PowerMode::DeepSleep, t);
  CHECK(!c.periph(Periph::UART, 0).clk_en);
  CHECK_NEAR(c.sysclk_hz(), 4e6, 1);
  c.set_power_mode(PowerMode::Run, t);
  CHECK(c.periph(Periph::UART, 1).clk_en);
  CHECK_NEAR(c.sysclk_hz(), 16e6, 1);
}

TEST(listener_and_reset_hold) {
  Core c;
  double last = 0;
  c.add_clock_listener([&](const ClockState& s) { last = s.sysclk_hz; });
  CoreBus b{c};
  fw::valvano_pll_init(b);
  CHECK_NEAR(last, 80e6, 1);
  c.write(reg::RCGC_BASE + 0x08, 0x20, b.t);
  c.set_reset_hold(true, b.t);
  CHECK(c.periph(Periph::GPIO, 5).in_reset);
  CHECK(c.periph(Periph::GPIO, 0).in_reset);
  c.set_reset_hold(false, b.t);
  CHECK(!c.periph(Periph::GPIO, 0).in_reset);
}

TEST(piosc_calibration_registers) {
  Core c;
  CHECK_EQ((c.peek(reg::PIOSCSTAT) >> 16) & 0x7Fu, 0x40u);
  c.write(reg::PIOSCCAL, PIOSCCAL_UTEN | 0x23 | PIOSCCAL_CAL, 1e-3);
  CHECK_EQ(c.peek(reg::PIOSCCAL), PIOSCCAL_UTEN | 0x23u);
  CHECK_EQ(c.peek(reg::PIOSCSTAT) & 0x7Fu, 0x23u);
  CHECK_EQ((c.peek(reg::PIOSCSTAT) >> 8) & 3u, 1u);  // pass (32.768 kHz present)
}

int main() { return mt::run_all(); }
