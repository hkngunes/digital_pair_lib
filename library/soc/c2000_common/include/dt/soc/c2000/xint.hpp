// SPDX-License-Identifier: Apache-2.0
// C2000 external interrupts XINT1-5 (F2837xD and F2838x: XINT_BASE 0x7070, one copy per C28x CPU;
// C2000Ware hw_xint.h, gpio.h). The lines come from the input X-BAR: INPUT4, 5, 6, 13, 14 ->
// XINT1..5 (data sheet, input X-BAR destinations); the pin is chosen there (GPIO_setInterruptPin).
//
//   0x0-0x4  XINT1CR..XINT5CR   ENABLE bit 0, POLARITY bits 3:2: 1 rising, 3 both edges, 0 (and 2)
//                               falling edge (gpio.h GPIO_IntType) [A-XI1, A-XI2]
//   0x8-0xA  XINT1CTR..XINT3CTR 16-bit SYSCLK counter: 0 at every edge that requests the
//                               interrupt, stands still while the interrupt is disabled [A-XI3]
//
// An edge requests the interrupt, a level does not: a line that is already active when the
// interrupt is enabled gives none. PIE lines (hw_ints.h): 1.4, 1.5, 12.1, 12.2, 12.3 (pie_line).
#pragma once

#include <array>
#include <cstdint>
#include <functional>

#include "dt/soc/c2000/periph.hpp"

namespace dt::soc::c2000 {

class Xint : public Peripheral {
 public:
  static constexpr unsigned kCount = 5;
  static constexpr uint32_t kBase = 0x7070, kFrameWords = 0x10;
  // Input X-BAR input (1-16) that feeds XINTk (1-5), and back (0: the input feeds no XINT).
  static unsigned xbar_input(unsigned k);
  static unsigned from_xbar_input(unsigned input);
  // PIE group and index of XINTk.
  struct PieLine { uint8_t group, index; };
  static PieLine pie_line(unsigned k);

  const char* kind() const override { return "xint"; }
  uint16_t read(uint32_t off, const BusCtx& c) override;
  void write(uint32_t off, uint16_t v, const BusCtx& c) override;
  void reset() override;                 // registers; the line levels belong to the pins and stay
  void advance(uint64_t ps) override;    // the counters
  void set_sysclk_hz(double hz) { sysclk_hz_ = hz; }

  void set_line(unsigned k, bool level);   // XINTk's input (k = 1..5)
  bool line(unsigned k) const { return k >= 1 && k <= kCount && line_[k - 1]; }
  std::function<void(unsigned k)> on_interrupt;   // an enabled edge on XINTk

 private:
  std::array<uint16_t, kCount> cr_{};
  std::array<bool, kCount> line_{};
  std::array<double, 3> ctr_{};            // SYSCLK cycles, modulo 65536
  double sysclk_hz_ = 10e6;
};

}  // namespace dt::soc::c2000
