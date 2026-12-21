// SPDX-License-Identifier: Apache-2.0
// C2000 ADC (type 4: F2837xD and F2838x, ADCA..ADCD), plan step M6. Plain C++, no SystemC.
//
// Register offsets and bit fields: C2000Ware driverlib hw_adc.h / adc.h.
// Modelled:
//   - 16 SOCs (SOCxCTL: ACQPS, CHSEL, TRIGSEL), triggers from the device (software, CPU
//     timers, ePWM SOCA/SOCB, GPIO), SOCFRC1, SOCFLG1, SOCOVF1, ADCINT1/2 re-trigger
//     (INTSOCSEL1/2), priority (SOCPRICTL: high-priority SOCs, round robin pointer)
//   - one converter: sample window (ACQPS + 1) SYSCLK, then the conversion in ADCCLK
//     (CTL2.PRESCALE); the input is sampled at the end of the window (ADCBSY, ADCBSYCHN)
//   - 12-bit single-ended and 16-bit single-ended/differential results against VREFHI/VREFLO
//   - ADCINT1-4: EOC source, enable, continuous mode, pulse at end of window or end of
//     conversion (CTL1.INTPULSEPOS), flags, clear, overflow
//   - power (CTL1.ADCPWDNZ): no conversion while powered down
//   - post-processing blocks 1-4: offset correction (OFFCAL), PPBxRESULT = RESULT - OFFREF
//     (TWOSCMPEN inverts), no PPB events
// Result registers (ADCxRESULT frame) are a separate bus frame: AdcResultFrame.
// Not modelled (registers keep what is written): burst mode, PPB trip events/timestamps,
// trims (offset/INL), open/short detect, ADCEVT outputs.
// Details the headers do not give: DOGRULAMA_NOTLARI.md (A-ADCn).
#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <string>

#include "dt/soc/c2000/periph.hpp"

namespace dt::soc::c2000 {

class Adc : public Peripheral {
 public:
  explicit Adc(unsigned index);   // 0..3 = ADCA..ADCD
  const char* kind() const override { return "adc"; }
  uint16_t read(uint32_t off, const BusCtx& c) override;
  void write(uint32_t off, uint16_t v, const BusCtx& c) override;
  void reset() override;
  void advance(uint64_t ps) override;
  uint64_t ps_to_event() const override;

  // ---- device side
  void set_sysclk_hz(double hz) { sysclk_hz_ = hz; }
  void trigger(unsigned trigsel);              // trigger source number (adc.h ADC_Trigger)
  // Analog input in volts: channel 0..15 (positive input); for differential mode the
  // negative input is the odd channel of the pair (CHSEL even -> CHSEL + 1).
  std::function<double(unsigned ch)> vin;
  double vrefhi = 3.0, vreflo = 0.0;           // reference (TI controlCARD: 3.0 V) [A-ADC4]

  unsigned index() const { return index_; }
  uint16_t result(unsigned soc) const { return result_[soc & 15]; }
  int16_t ppb_result(unsigned ppb) const { return ppb_result_[ppb & 3]; }
  uint16_t result_read(uint32_t off) const;    // ADCxRESULT frame word
  bool powered() const { return r_[0x00] & 0x80; }
  bool busy() const { return busy_; }

  std::function<void(unsigned n)> on_int;      // ADCINTn (1..4) flag set -> PIE
  std::function<void(unsigned soc, unsigned ch, double volts, uint16_t code)> on_conversion;
  std::function<void(const std::string&)> on_protected_write;

 private:
  uint32_t soc_ctl(unsigned s) const { return r_[0x10 + 2 * s] | (uint32_t(r_[0x11 + 2 * s]) << 16); }
  void start_next();
  void end_of_window();
  void end_of_conversion();
  void eoc(unsigned soc, bool at_end);
  void int_event(unsigned n);
  uint16_t convert(unsigned ch) const;
  double adcclk_hz() const;
  uint64_t sysclk_ps() const { return sysclk_hz_ > 0 ? uint64_t(double(kPsPerS) / sysclk_hz_ + 0.5) : 5000; }

  unsigned index_;
  std::array<uint16_t, 0x80> r_{};
  std::array<uint16_t, 16> result_{};
  std::array<int16_t, 4> ppb_result_{};
  double sysclk_hz_ = 200e6;
  uint16_t socflg_ = 0, socovf_ = 0;
  bool busy_ = false, sampled_ = false;
  unsigned cur_soc_ = 0;
  uint16_t cur_code_ = 0;
  uint64_t left_ps_ = 0;                       // time to the end of the window / conversion
  unsigned rr_ = 16;                           // round robin pointer (16 = none yet: SOC0 first)
};

// ADCxRESULT frame (0x0B00 + 0x20 x n): RESULT0..15 at 0..15, PPB1..4 RESULT (32-bit) at 0x10..
class AdcResultFrame : public Peripheral {
 public:
  explicit AdcResultFrame(Adc& a) : adc_(a) {}
  const char* kind() const override { return "adc_result"; }
  uint16_t read(uint32_t off, const BusCtx&) override { return adc_.result_read(off); }
  void write(uint32_t, uint16_t, const BusCtx&) override {}
 private:
  Adc& adc_;
};

}  // namespace dt::soc::c2000
