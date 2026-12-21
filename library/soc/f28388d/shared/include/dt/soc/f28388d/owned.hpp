// SPDX-License-Identifier: Apache-2.0
// F28388D peripherals that more than one core can reach (plain C++, no SystemC). Plan step M5.
//
// OwnedFrame: a core's bus frame for a peripheral that one core owns at a time (CPUSELx,
// e.g. SCI A-D by CPUSEL5). The owner reads and writes the peripheral; for any other core
// reads give 0 and writes have no effect, reported once through on_denied [A-SEL2]. Debugger
// access always reaches the peripheral.
//
// CselGpioDataFrame: a core's view of the GPIO data registers (GPIODATA 0x7F00: per port DAT,
// SET, CLEAR, TOGGLE, 32 bits each, 8 words apart). Reads give the pin levels to every core; a
// write changes only the pins whose GPxCSEL selects this core [A-CSEL1].
//
// gpio_csel(): GPxCSEL of a pin, from the GPIO control registers (hw_gpio.h GPIO_O_GPACSEL1 =
// 0x28, ports 0x40 apart, 4 bits per pin, 8 pins per 32-bit register; gpio.c GPIO_setControllerCore).
#pragma once

#include <cstdint>
#include <functional>
#include <string>

#include "dt/soc/c2000/gpio.hpp"
#include "dt/soc/c2000/periph.hpp"

namespace dt::soc::f28388d {

inline unsigned gpio_csel(const dt::soc::c2000::Gpio& g, unsigned pin) {
  const uint32_t off = (pin / 32) * 0x40 + 0x28 + ((pin % 32) / 8) * 2 + ((pin % 8) / 4);
  return (g.ctrl_read(off) >> ((pin % 4) * 4)) & 0xF;
}

class OwnedFrame : public dt::soc::c2000::Peripheral {
 public:
  using Get = std::function<dt::soc::c2000::Peripheral*()>;
  OwnedFrame(Get get, std::function<bool()> mine, const char* kind)
      : get_(std::move(get)), mine_(std::move(mine)), kind_(kind) {}
  const char* kind() const override { return kind_; }
  uint16_t read(uint32_t off, const dt::soc::c2000::BusCtx& c) override {
    auto* p = get_();
    if (!p) return 0;
    if (!c.debug && !mine_()) { denied(false); return 0; }
    return p->read(off, c);
  }
  void write(uint32_t off, uint16_t v, const dt::soc::c2000::BusCtx& c) override {
    auto* p = get_();
    if (!p) return;
    if (!c.debug && !mine_()) { denied(true); return; }
    p->write(off, v, c);
  }
  // A core that does not own the peripheral accessed it (write = true for a write).
  std::function<void(bool write)> on_denied;

 private:
  void denied(bool w) { if (on_denied) on_denied(w); }
  Get get_;
  std::function<bool()> mine_;
  const char* kind_;
};

class CselGpioDataFrame : public dt::soc::c2000::Peripheral {
 public:
  // `core`: the GPxCSEL value of this core (0 CPU1, 2 CPU2).
  CselGpioDataFrame(dt::soc::c2000::Gpio& g, unsigned core) : g_(g), core_(core) {}
  const char* kind() const override { return "gpio_data"; }
  uint16_t read(uint32_t off, const dt::soc::c2000::BusCtx&) override { return g_.data_read(off); }
  void write(uint32_t off, uint16_t v, const dt::soc::c2000::BusCtx& c) override {
    const unsigned port = off / 8, reg = (off % 8) / 2, half = off & 1;
    uint16_t m = 0;
    for (unsigned b = 0; b < 16; ++b)
      if (c.debug || gpio_csel(g_, port * 32 + half * 16 + b) == core_) m = uint16_t(m | (1u << b));
    // DAT: a foreign pin counts when the write would change it; SET/CLEAR/TOGGLE: any 1 bit
    const uint16_t tried = reg == 0 ? uint16_t(v ^ g_.data_read(off)) : v;
    if ((tried & ~m) && on_denied) on_denied(port * 32 + half * 16);
    if (m == 0xFFFF) { g_.data_write(off, v); return; }
    if (!m) return;
    const uint32_t base = port * 8 + half;
    if (reg == 0) {   // DAT: the selected pins take the written value
      g_.data_write(base + 2, uint16_t(v & m));
      g_.data_write(base + 4, uint16_t(~v & m));
    } else {
      g_.data_write(off, uint16_t(v & m));
    }
  }
  // A write tried to change a pin of another core (first pin of the 16-pin half).
  std::function<void(unsigned pin)> on_denied;

 private:
  dt::soc::c2000::Gpio& g_;
  unsigned core_;
};

}  // namespace dt::soc::f28388d
