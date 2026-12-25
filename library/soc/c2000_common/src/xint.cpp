// SPDX-License-Identifier: Apache-2.0
// C2000 external interrupts XINT1-5 (see xint.hpp).
#include "dt/soc/c2000/xint.hpp"

#include <cmath>

namespace dt::soc::c2000 {

namespace {
constexpr uint16_t kEnable = 0x0001, kPolarity = 0x000C;
constexpr unsigned kInputs[Xint::kCount] = {4, 5, 6, 13, 14};
constexpr Xint::PieLine kPie[Xint::kCount] = {{1, 4}, {1, 5}, {12, 1}, {12, 2}, {12, 3}};
}  // namespace

unsigned Xint::xbar_input(unsigned k) { return k >= 1 && k <= kCount ? kInputs[k - 1] : 0; }

unsigned Xint::from_xbar_input(unsigned input) {
  for (unsigned k = 1; k <= kCount; ++k)
    if (kInputs[k - 1] == input) return k;
  return 0;
}

Xint::PieLine Xint::pie_line(unsigned k) { return k >= 1 && k <= kCount ? kPie[k - 1] : PieLine{0, 0}; }

uint16_t Xint::read(uint32_t off, const BusCtx&) {
  if (off < kCount) return cr_[off];
  if (off >= 0x8 && off < 0x8 + ctr_.size()) return uint16_t(ctr_[off - 0x8]);
  return 0;
}

void Xint::write(uint32_t off, uint16_t v, const BusCtx&) {
  if (off < kCount) cr_[off] = v & (kEnable | kPolarity);   // the counters are read only
}

void Xint::reset() {
  cr_.fill(0);
  ctr_.fill(0.0);
}

void Xint::advance(uint64_t ps) {
  for (unsigned i = 0; i < ctr_.size(); ++i)
    if (cr_[i] & kEnable) ctr_[i] = std::fmod(ctr_[i] + double(ps) * sysclk_hz_ / double(kPsPerS), 65536.0);
}

void Xint::set_line(unsigned k, bool level) {
  if (k < 1 || k > kCount || line_[k - 1] == level) return;
  line_[k - 1] = level;
  const uint16_t cr = cr_[k - 1];
  if (!(cr & kEnable)) return;
  const unsigned pol = (cr & kPolarity) >> 2;
  if (pol != 3 && (pol == 1) != level) return;
  if (k <= ctr_.size()) ctr_[k - 1] = 0.0;
  if (on_interrupt) on_interrupt(k);
}

}  // namespace dt::soc::c2000
