// SPDX-License-Identifier: Apache-2.0
// C2000 control peripherals together (plan step M6): ePWM, ADC, eQEP and CMPSS with the
// connections between them, shared by the C28x device models (F28379D, F28388D CPU1).
//
//   - bus frames: ePWMn 0x4000 + 0x100 (n-1), eQEPn 0x5100 + 0x40 (n-1), CMPSSn 0x5C80 + 0x20 (n-1),
//     ADCx 0x7400 + 0x80 x, ADCxRESULT 0x0B00 + 0x20 x, INPUTXBAR 0x7900, EPWMXBAR 0x7A00
//     (C2000Ware hw_memmap.h, same on F2837xD and F2838x)
//   - ePWM SOCA/SOCB and CPU timer TINT -> ADC triggers (adc.h ADC_Trigger numbers)
//   - ePWM sync chain: F2838x by SYNCINSEL, F2837xD by the fixed chain (1->2->3, 1->4->5->6,
//     4->7->8->9, 7->10->11->12) [A-XB3]
//   - CMPSS CTRIPH/CTRIPL -> ePWM X-BAR (TRIP4, 5, 7-12) -> ePWM digital compare TRIPINs;
//     input X-BAR INPUT1-3 -> TZ1-3 (active low) and TRIPIN1-3, INPUT6 -> TRIPIN6 [A-XB1, A-XB2]
//   - pins: ePWM outputs drive the GPIO pins whose mux selects them, eQEP inputs follow the
//     pins whose mux selects them (C2000Ware pin_map.h) [A-XB4]
//   - interrupts: ePWMn INT -> PIE 3.n, TZ -> 2.n; ADCx INT1 -> 1.1/1.2/1.3/1.6, INT2-4 ->
//     10.x; eQEPn -> 5.n (hw_ints.h). The device decides which PIE (owner core).
// One timed object for the device: advance() moves every unit by the same steps and handles
// the signals between units (SOC, sync) after each step, so that a unit triggered by another
// one starts at the right time.
#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "dt/soc/c2000/adc.hpp"
#include "dt/soc/c2000/cmpss.hpp"
#include "dt/soc/c2000/epwm.hpp"
#include "dt/soc/c2000/eqep.hpp"
#include "dt/soc/c2000/gpio.hpp"
#include "dt/soc/c2000/periph.hpp"

namespace dt::soc::c2000 {

struct ControlConfig {
  unsigned epwms = 12;        // F2837xD 12, F2838x 16
  bool f2838x = false;        // ePWM sync scheme (SYNCINSEL/SYNCOUTEN)
  unsigned eqeps = 3;
  unsigned cmpss = 8;
  double vrefhi = 3.0;        // ADC reference (TI controlCARD / LaunchPad: 3.0 V) [A-ADC4]
  double vdda = 3.3;
};

class ControlUnits : public Peripheral {
 public:
  enum class Unit { Epwm, EpwmTz, Adc, Eqep };
  struct FrameDef { uint32_t base, size; Peripheral* p; };

  ControlUnits(const ControlConfig& cfg, Gpio& gpio);
  ~ControlUnits() override;
  const char* kind() const override { return "control"; }
  uint16_t read(uint32_t, const BusCtx&) override { return 0; }
  void write(uint32_t, uint16_t, const BusCtx&) override {}
  void reset() override;
  void advance(uint64_t ps) override;
  uint64_t ps_to_event() const override;

  // Bus frames for the device (each write handles the signals it caused before returning).
  const std::vector<FrameDef>& frames() const { return frames_; }

  // ---- device side
  void set_clocks(double sysclk_hz, double epwmclk_hz, bool tbclksync);
  void cpu_timer_tint(unsigned cpu, unsigned timer);   // cpu 1 or 2, timer 0..2
  void pin_changed(unsigned pin);                      // a GPIO pin level changed (input or output)
  void remap_pins();                                   // GPIO mux changed
  // Analog inputs in volts. ADC: adc 0..3 (A..D), channel 0..15. CMPSS: n 1..8, Cmpss::Pin.
  void set_analog(unsigned adc, unsigned ch, double volts);
  double analog(unsigned adc, unsigned ch) const;
  void set_cmpss_input(unsigned n, Cmpss::Pin p, double volts);
  // Interrupt request: the device sends it to the PIE of the core that owns the unit.
  std::function<void(Unit u, unsigned index, unsigned group, unsigned bit)> on_irq;
  std::function<void(const std::string&)> on_protected_write;
  // Input X-BAR INPUTn (1..16) changed: the pin's level or the selected pin (external interrupts).
  std::function<void(unsigned n, bool level)> on_input_xbar;

  Epwm& epwm(unsigned n) { return *epwm_.at(n - 1); }      // 1-based
  Adc& adc(unsigned x) { return *adc_.at(x); }             // 0..3 = A..D
  Eqep& eqep(unsigned n) { return *eqep_.at(n - 1); }      // 1-based
  Cmpss& cmpss(unsigned n) { return *cmpss_.at(n - 1); }   // 1-based
  unsigned epwm_count() const { return unsigned(epwm_.size()); }
  bool trip_out(unsigned k) const;                         // ePWM X-BAR TRIPk (4, 5, 7..12)
  bool input_xbar(unsigned n) const;                       // INPUTn (1..16) level

  // Runs the signals queued by a unit (SOC, sync). Called after each step and bus write.
  void flush();

 private:
  class UnitFrame;
  class InputXbar;
  class EpwmXbar;
  struct PinFn { uint8_t mux; uint8_t kind; uint8_t unit; };   // kind: 0 ePWM A, 1 ePWM B, 2-5 eQEP A,B,S,I
  void defer(std::function<void()> f) { queue_.push_back(std::move(f)); }
  void epwm_sync_out(unsigned n);
  void soc(unsigned n, unsigned which);
  void update_trips();
  void epwm_out(unsigned n, unsigned ch, PinDrive d);

  ControlConfig cfg_;
  Gpio& gpio_;
  std::vector<std::unique_ptr<Epwm>> epwm_;
  std::vector<std::unique_ptr<Adc>> adc_;
  std::vector<std::unique_ptr<AdcResultFrame>> adc_res_;
  std::vector<std::unique_ptr<Eqep>> eqep_;
  std::vector<std::unique_ptr<Cmpss>> cmpss_;
  std::unique_ptr<InputXbar> ixbar_;
  std::unique_ptr<EpwmXbar> exbar_;
  std::vector<std::unique_ptr<UnitFrame>> wrap_;
  std::vector<FrameDef> frames_;
  std::vector<std::function<void()>> queue_;
  bool flushing_ = false;
  std::vector<std::vector<PinFn>> pin_fns_;     // per GPIO pin: the control functions it can take
  std::vector<int16_t> pin_out_;                // per pin: ePWM output driving it (n*2+ch) or -1
  std::vector<std::array<int16_t, 4>> qep_pin_; // per eQEP: pin of A, B, S, I (-1 none)
  std::vector<std::array<double, 16>> ain_;
  std::array<bool, 13> trip_{};                 // ePWM X-BAR TRIPk outputs (index k)
  std::array<bool, 17> inx_{};                  // INPUTn levels
};

}  // namespace dt::soc::c2000
