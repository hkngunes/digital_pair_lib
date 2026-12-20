// SPDX-License-Identifier: Apache-2.0
// Shared C2000 GPIO data model.
#include "dt/soc/c2000/gpio.hpp"

#include <algorithm>

namespace dt::soc::c2000 {

Gpio::Gpio(unsigned pins, uint32_t ctrl_words)
    : pins_(pins), ctrl_(ctrl_words, 0), latch_((pins + 31) / 32, 0), input_((pins + 31) / 32, 0) {
  reset();
}

void Gpio::reset() {
  std::fill(ctrl_.begin(), ctrl_.end(), 0);
  std::fill(latch_.begin(), latch_.end(), 0);
}

uint32_t Gpio::dir(unsigned port) const {
  const uint32_t o = port * 0x40 + 0x0A;   // GPxDIR (hw_gpio.h GPIO_O_GPADIR = 0xA, ports 0x40 apart)
  if (o + 1 >= ctrl_.size()) return 0;
  return ctrl_[o] | (uint32_t(ctrl_[o + 1]) << 16);
}

bool Gpio::output_enabled(unsigned pin) const { return pin < pins_ && (dir(pin / 32) >> (pin % 32) & 1); }

bool Gpio::level(unsigned pin) const {
  if (pin >= pins_) return false;
  const unsigned p = pin / 32, b = pin % 32;
  return output_enabled(pin) ? (latch_[p] >> b & 1) : (input_[p] >> b & 1);
}

void Gpio::set_input(unsigned pin, bool lv) {
  if (pin >= pins_) return;
  if (lv) input_[pin / 32] |= 1u << (pin % 32);
  else input_[pin / 32] &= ~(1u << (pin % 32));
}

uint16_t Gpio::data_read(uint32_t off) const {
  const unsigned port = off / 8, reg = off % 8;
  if (port >= ports()) return 0;
  uint32_t v = 0;
  if (reg < 2) {   // GPxDAT: outputs read the latch, inputs the pin
    const uint32_t d = dir(port);
    v = (latch_[port] & d) | (input_[port] & ~d);
  }   // SET/CLEAR/TOGGLE read 0
  return reg & 1 ? uint16_t(v >> 16) : uint16_t(v);
}

void Gpio::update_latch(unsigned port, uint32_t nv) {
  const uint32_t old = latch_[port];
  latch_[port] = nv;
  if (!on_output) return;
  const uint32_t ch = (old ^ nv) & dir(port);
  for (unsigned b = 0; b < 32; ++b)
    if (ch >> b & 1) on_output(port * 32 + b, nv >> b & 1);
}

void Gpio::data_write(uint32_t off, uint16_t v) {
  const unsigned port = off / 8, reg = off % 8;
  if (port >= ports()) return;
  const unsigned sh = (reg & 1) ? 16 : 0;
  const uint32_t m = uint32_t(v) << sh;
  const uint32_t keep = ~(uint32_t(0xFFFF) << sh);
  switch (reg / 2) {
    case 0: update_latch(port, (latch_[port] & keep) | m); break;   // DAT writes the latch
    case 1: update_latch(port, latch_[port] | m); break;           // SET
    case 2: update_latch(port, latch_[port] & ~m); break;          // CLEAR
    case 3: update_latch(port, latch_[port] ^ m); break;           // TOGGLE
  }
}

}  // namespace dt::soc::c2000
