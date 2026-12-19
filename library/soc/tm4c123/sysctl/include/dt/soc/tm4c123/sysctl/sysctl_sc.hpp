// SPDX-License-Identifier: Apache-2.0
// TM4C123GH6PM System Control: SystemC/TLM-2.0 component.
//
// Ports (all optional; bind what the board uses). Conventions: library/common
// COMMON_INTERFACES.md (bus B1..B8, irq I1, clock/reset C1..C4).
//   bus             TLM target, 4 KB window (map at 0x400FE000)
//   sysclk_hz       clock out (Hz): CPU, timers, UART, SSI, I2C, GPIO ...
//   pwm_clk_hz      clock out (Hz): PWM modules (RCC.PWMDIV)
//   piosc_hz, mosc_hz, lfiosc_hz, hib_clk_hz   oscillator rates (alternate clocks)
//   adc_clk_hz      clock out (Hz): ADC clock for ADCCC.CS = 0 = PLL VCO / 25 while the PLL runs
//                   and is locked, else the system clock (ADC thread K-1). Added 2026-12-18.
//   usbpll_hz       clock out (Hz): USB PLL output, 60 MHz while it is locked, else 0
//                   (PROPOSALS_can_usb.md P-5). Added 2026-12-18.
//   por             reset in (true = power-on reset held, e.g. hibernation sys_por); on release
//                   RESC = POR. Added 2026-12-18 (PROPOSALS_udma_hib.md P-3).
//   irq             System Control interrupt (NVIC input 28 on TM4C123, A-13)
//   sys_reset       reset out (true = system in reset) -> CPU and every peripheral
//   ext_reset       reset in  (true = RST pin held low; LaunchPad RESET switch / ICDI)
//   sysresetreq     signal in (pulse) from the CPU (AIRCR.SYSRESETREQ)
//   wdt0_reset, wdt1_reset   signal in (pulse) from the watchdogs
//   sleeping, sleepdeep      signal in from the CPU (WFI/WFE; SCR.SLEEPDEEP)
//   gpiohbctl       32-bit vector out: GPIOHBCTL (bit n = port n on AHB)
//   <class>_clk_en[i]  signal out: clock gate of peripheral i (C2, true = running)
//   <class>_rst[i]     reset out:  peripheral i held in reset (SRx bit or sys_reset)
//   <class> = wd, timer, gpio, dma, hib, uart, ssi, i2c, usb, can, adc, acmp, pwm, qei, eeprom, wtimer
//   nv_forward      TLM initiator (optional): accesses to the flash non-volatile registers in
//                   this window (RMCTL 0x0F0, BOOTCFG 0x1D0, USER_REG0..3 0x1E0..0x1EC,
//                   FMPRE0..3 0x200..0x20C, FMPPE0..3 0x400..0x40C) are forwarded here with the
//                   offset unchanged; bind to tm4c123_memory.sysctl_nv. Unbound: address error
//                   as before. (Added by the memory thread, library/common/PROPOSALS_memory.md P-1.)
#pragma once

#include <systemc>
#include <tlm>
#include <tlm_utils/simple_initiator_socket.h>
#include <tlm_utils/simple_target_socket.h>

#include <memory>
#include <string>
#include <vector>

#include "dt/common/clock.hpp"
#include "dt/common/irq.hpp"
#include "dt/common/reg_target.hpp"
#include "dt/common/signal.hpp"
#include "dt/soc/tm4c123/sysctl/sysctl_core.hpp"

namespace dt::soc::tm4c123::sysctl {

// One field per manifest parameter (manifest.yaml is the reference).
struct Params {
  Config core;
  double reset_hold_s = 1e-6;          // sys_reset pulse length for internal resets (MODEL)
  bool reserved_reads_zero = false;    // false: reserved offsets -> bus fault (B5); true: RAZ/WI
  double access_latency_s = 0.0;       // added to the TLM delay per access (MODEL)
};

class Sysctl : public sc_core::sc_module {
 public:
  using SignalOutVec = sc_core::sc_vector<dt::common::SignalOutPort>;
  using ResetOutVec = sc_core::sc_vector<dt::common::ResetOutPort>;

  tlm_utils::simple_target_socket<Sysctl> bus;
  dt::common::ClockOutPort sysclk_hz, pwm_clk_hz, piosc_hz, mosc_hz, lfiosc_hz, hib_clk_hz;
  dt::common::ClockOutPort adc_clk_hz;   // added 2026-12-18, see above
  dt::common::ClockOutPort usbpll_hz;    // added 2026-12-18: 60 MHz while the USB PLL is locked, else 0
  dt::common::ResetInPort por;           // added 2026-12-18, see above
  dt::common::IrqOutPort irq;
  dt::common::ResetOutPort sys_reset;
  dt::common::ResetInPort ext_reset;
  dt::common::SignalInPort sysresetreq, wdt0_reset, wdt1_reset, sleeping, sleepdeep;
  dt::common::Vector32OutPort gpiohbctl;
  tlm_utils::simple_initiator_socket_optional<Sysctl> nv_forward;
  static bool is_flash_nv_offset(uint32_t word_offset);

  SC_HAS_PROCESS(Sysctl);
  explicit Sysctl(sc_core::sc_module_name name, const Params& params = Params{});

  SignalOutVec& clk_en(Periph p) { return *clk_en_[static_cast<unsigned>(p)]; }
  ResetOutVec& rst(Periph p) { return *rst_[static_cast<unsigned>(p)]; }
  // Port lookup by manifest name, e.g. "gpio_clk_en" or "uart_rst".
  SignalOutVec* clk_en_by_name(const std::string& n);
  ResetOutVec* rst_by_name(const std::string& n);

  // ---- Test-system hooks (same simulation clock) ----------------------------------
  Core& core() { return core_; }
  void power_on_reset() { do_reset(bits::RESC_POR); }   // like cycling the board's power
  void press_reset_button() { do_reset(bits::RESC_EXT); }  // short RST pulse
  void set_mosc_failed(bool f) { core_.set_mosc_failed(f, now_s()); kick(); }

 private:
  static double now_s() { return sc_core::sc_time_stamp().to_seconds(); }
  void b_transport(tlm::tlm_generic_payload& gp, sc_core::sc_time& delay);
  unsigned transport_dbg(tlm::tlm_generic_payload& gp);
  void update_method();
  void refresh_outputs();
  void schedule();
  void kick() { refresh_ev_.notify(sc_core::SC_ZERO_TIME); schedule(); }
  void do_reset(uint32_t cause);
  void on_ext_reset();
  void on_por();
  void on_pulse(dt::common::SignalInPort* port, uint32_t cause);
  void on_sleep();
  void end_of_elaboration() override;

  Params params_;
  Core core_;
  dt::common::RegTarget regs_;
  tlm_utils::simple_initiator_socket<Sysctl> fwd_;
  std::vector<std::unique_ptr<SignalOutVec>> clk_en_;
  std::vector<std::unique_ptr<ResetOutVec>> rst_;
  sc_core::sc_event timer_ev_, refresh_ev_;
  double access_now_ = 0.0;  // local time of the bus access in progress
  bool hold_active_ = false, ext_held_ = false, por_held_ = false;
  bool pin_held() const { return ext_held_ || por_held_; }
  double release_at_ = kNever;
};

}  // namespace dt::soc::tm4c123::sysctl
