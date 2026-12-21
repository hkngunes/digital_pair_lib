// SPDX-License-Identifier: Apache-2.0
// C2000 CMPSS (comparator subsystem, F2837xD and F2838x), plan step M6. Plain C++.
//
// Register offsets and bit fields: C2000Ware driverlib hw_cmpss.h / cmpss.h.
// Modelled:
//   - high and low comparators: positive input from the pin (device callback), negative input
//     from the internal 12-bit DAC (DACxVALA) or the pin (COMPxSOURCE), output inversion
//     (COMPxINV), COMPDACE enable
//   - DACs: DACxVALS -> DACxVALA at once (SWLOADSEL = 0) or on the ePWM sync (SWLOADSEL = 1),
//     reference VDDA or VDAC (SELREF)
//   - CTRIPH/CTRIPL and CTRIPOUTH/CTRIPOUTL path select (async, sync, filter, latch) with
//     ASYNCxEN; latch set by the (unfiltered) comparator, cleared by xLATCHCLR or the ePWM
//     sync (xSYNCCLREN); COMPSTS
// Not modelled (registers keep what is written): ramp generator, blanking, digital filter
// timing (the filter passes the comparator output at once), hysteresis, COMPLOCK.
// Details the headers do not give: DOGRULAMA_NOTLARI.md (A-CMPn).
#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <string>

#include "dt/soc/c2000/periph.hpp"

namespace dt::soc::c2000 {

class Cmpss : public Peripheral {
 public:
  explicit Cmpss(unsigned index);   // 1-based
  const char* kind() const override { return "cmpss"; }
  uint16_t read(uint32_t off, const BusCtx& c) override;
  void write(uint32_t off, uint16_t v, const BusCtx& c) override;
  void reset() override;

  // Pin voltages (device side): HP/LP positive inputs, HN/LN external negative inputs.
  enum Pin : unsigned { HP = 0, HN = 1, LP = 2, LN = 3 };
  void set_input(Pin p, double volts);
  void pwm_sync();                         // EPWMSYNCPER of the module selected by BLANKSOURCE
  double vdda = 3.3, vdac = 3.3;           // DAC references [A-CMP1]

  bool ctrip_h() const { return trip_h_; }   // CTRIPH (to the ePWM X-BAR)
  bool ctrip_l() const { return trip_l_; }   // CTRIPL
  unsigned index() const { return index_; }
  double dac_h_volts() const;
  double dac_l_volts() const;
  // CTRIPH or CTRIPL changed (true = H, false = L)
  std::function<void()> on_trip_change;
  std::function<void(const std::string&)> on_protected_write;

 private:
  void evaluate();
  std::array<uint16_t, 0x20> r_{};
  std::array<double, 4> v_{};
  unsigned index_;
  bool comp_h_ = false, comp_l_ = false, latch_h_ = false, latch_l_ = false;
  bool trip_h_ = false, trip_l_ = false;
};

}  // namespace dt::soc::c2000
