// SPDX-License-Identifier: Apache-2.0
// Shared C2000 GPIO data model.
#include "dt/soc/c2000/gpio.hpp"

#include <algorithm>

namespace dt::soc::c2000 {

Gpio::Gpio(unsigned pins, uint32_t ctrl_words)
    : pins_(pins), ctrl_(ctrl_words, 0), latch_((pins + 31) / 32, 0), input_((pins + 31) / 32, 0),
      alt_(pins, -1) {
  reset();
}

void Gpio::reset() {
  std::fill(ctrl_.begin(), ctrl_.end(), 0);
  std::fill(latch_.begin(), latch_.end(), 0);
  std::fill(alt_.begin(), alt_.end(), int8_t(-1));
}

uint32_t Gpio::dir(unsigned port) const {
  const uint32_t o = port * 0x40 + 0x0A;   // GPxDIR (hw_gpio.h GPIO_O_GPADIR = 0xA, ports 0x40 apart)
  if (o + 1 >= ctrl_.size()) return 0;
  return ctrl_[o] | (uint32_t(ctrl_[o + 1]) << 16);
}

unsigned Gpio::mux(unsigned pin) const {
  if (pin >= pins_) return 0;
  const uint32_t base = (pin / 32) * 0x40;
  const unsigned b = pin % 32;
  // GPxMUX1 0x06 (pins 0-15), GPxMUX2 0x08 (16-31); GPxGMUX1 0x20, GPxGMUX2 0x22; 2 bits per pin
  const uint32_t w = b / 8, sh = 2 * (b % 8);
  if (base + 0x20 + w >= ctrl_.size()) return 0;
  return ((ctrl_[base + 0x06 + w] >> sh) & 3) | (((ctrl_[base + 0x20 + w] >> sh) & 3) << 2);
}

bool Gpio::output_enabled(unsigned pin) const { return pin < pins_ && (dir(pin / 32) >> (pin % 32) & 1); }

void Gpio::pin_state(unsigned pin, bool& lv, bool& drv) const {
  const unsigned p = pin / 32, b = pin % 32;
  const int a = alt_[pin];
  if (a == 0 || a == 1) { drv = true; lv = a == 1; return; }
  drv = a < 0 && (dir(p) >> b & 1);
  lv = drv ? (latch_[p] >> b & 1) : (input_[p] >> b & 1);
}

bool Gpio::level(unsigned pin) const {
  if (pin >= pins_) return false;
  bool lv, drv;
  pin_state(pin, lv, drv);
  return lv;
}

bool Gpio::driven(unsigned pin) const {
  if (pin >= pins_) return false;
  bool lv, drv;
  pin_state(pin, lv, drv);
  return drv;
}

void Gpio::set_input(unsigned pin, bool lv) {
  if (pin >= pins_) return;
  const uint32_t m = 1u << (pin % 32);
  const bool old = input_[pin / 32] & m;
  if (lv) input_[pin / 32] |= m;
  else input_[pin / 32] &= ~m;
  if (old != lv && on_input) on_input(pin, lv);
}

void Gpio::set_alt(unsigned pin, int drive) {
  if (pin >= pins_ || alt_[pin] == drive) return;
  bool l0, d0, l1, d1;
  pin_state(pin, l0, d0);
  alt_[pin] = int8_t(drive);
  pin_state(pin, l1, d1);
  if ((l0 != l1 || d0 != d1) && on_pin) on_pin(pin, l1, d1);
}

uint16_t Gpio::data_read(uint32_t off) const {
  const unsigned port = off / 8, reg = off % 8;
  if (port >= ports()) return 0;
  uint32_t v = 0;
  if (reg < 2) {   // GPxDAT: outputs read the latch, inputs the pin, peripheral pins their level
    const uint32_t d = dir(port);
    v = (latch_[port] & d) | (input_[port] & ~d);
    for (unsigned b = 0; b < 32; ++b) {
      const unsigned pin = port * 32 + b;
      if (pin >= pins_ || alt_[pin] < 0) continue;
      if (level(pin)) v |= 1u << b;
      else v &= ~(1u << b);
    }
  }   // SET/CLEAR/TOGGLE read 0
  return reg & 1 ? uint16_t(v >> 16) : uint16_t(v);
}

void Gpio::update_latch(unsigned port, uint32_t nv) {
  const uint32_t old = latch_[port];
  latch_[port] = nv;
  const uint32_t ch = (old ^ nv) & dir(port);
  if (!ch) return;
  for (unsigned b = 0; b < 32; ++b) {
    if (!(ch >> b & 1)) continue;
    const unsigned pin = port * 32 + b;
    if (pin >= pins_ || alt_[pin] >= 0) continue;   // a peripheral drives the pin
    const bool lv = nv >> b & 1;
    if (on_output) on_output(pin, lv);
    if (on_pin) on_pin(pin, lv, true);
  }
}

void Gpio::ctrl_write(uint32_t off, uint16_t v) {
  if (off >= ctrl_.size()) return;
  const bool is_dir = (off % 0x40) == 0x0A || (off % 0x40) == 0x0B;
  if (!is_dir) {
    ctrl_[off] = v;
  } else {
    const unsigned port = off / 0x40, first = port * 32 + ((off % 0x40) == 0x0B ? 16 : 0);
    std::vector<std::pair<bool, bool>> before(16);
    for (unsigned b = 0; b < 16; ++b)
      if (first + b < pins_) pin_state(first + b, before[b].first, before[b].second);
    ctrl_[off] = v;
    for (unsigned b = 0; b < 16; ++b) {
      if (first + b >= pins_) continue;
      bool lv, drv;
      pin_state(first + b, lv, drv);
      if ((lv != before[b].first || drv != before[b].second) && on_pin) on_pin(first + b, lv, drv);
    }
  }
  if (on_ctrl_write) on_ctrl_write(off);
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
