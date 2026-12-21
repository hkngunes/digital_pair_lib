// SPDX-License-Identifier: Apache-2.0
// C2000 GPIO (shared by the C28x device models): control frame (GPIOCTRL, storage:
// mux/dir/pull-ups; GPxDIR at 0x0A + port * 0x40) and data frame (GPIODATA): per port
// (A, B, ...; 8 words apart) DAT, SET, CLEAR, TOGGLE, 32 bits each (C2000Ware hw_gpio.h).
// The pin count is a device parameter (F2837xD and F2838x: 169 pins, ports A..F).
#pragma once

#include <cstdint>
#include <functional>
#include <utility>
#include <vector>

#include "dt/soc/c2000/periph.hpp"

namespace dt::soc::c2000 {

class Gpio {
 public:
  explicit Gpio(unsigned pins = 169, uint32_t ctrl_words = 0x300);
  void reset();
  uint16_t ctrl_read(uint32_t off) const { return off < ctrl_.size() ? ctrl_[off] : 0; }
  void ctrl_write(uint32_t off, uint16_t v);
  uint16_t data_read(uint32_t off) const;
  void data_write(uint32_t off, uint16_t v);
  bool output_enabled(unsigned pin) const;
  bool level(unsigned pin) const;           // what the pin reads (peripheral, output latch or input)
  void set_input(unsigned pin, bool level);  // board side
  // Pin mux (GPxMUX1/2 + GPxGMUX1/2): (GMUX << 2) | MUX, 0 = GPIO (hw_gpio.h, gpio.c GPIO_setPinConfig).
  unsigned mux(unsigned pin) const;
  // A peripheral drives the pin (M6: ePWM outputs): -1 = none (GPIO), 0 low, 1 high, 2 Hi-Z.
  void set_alt(unsigned pin, int drive);
  int alt(unsigned pin) const { return pin < pins_ ? alt_[pin] : -1; }
  bool driven(unsigned pin) const;          // the device drives the pin (GPIO output or peripheral)
  // GPIO output latch changed on an output pin that the GPIO drives (event "gpio_out").
  std::function<void(unsigned pin, bool level)> on_output;
  // The level the device drives on a pin changed (GPIO latch or peripheral); `driven` false =
  // the device released the pin (input or Hi-Z).
  std::function<void(unsigned pin, bool level, bool driven)> on_pin;
  std::function<void(unsigned pin, bool level)> on_input;   // board changed an input level
  std::function<void(uint32_t off)> on_ctrl_write;          // a GPIO control register was written
  unsigned pins() const { return pins_; }
  unsigned ports() const { return unsigned(latch_.size()); }
  uint32_t ctrl_words() const { return uint32_t(ctrl_.size()); }
  uint32_t data_words() const { return ports() * 8; }

 private:
  uint32_t dir(unsigned port) const;
  void update_latch(unsigned port, uint32_t nv);
  void pin_state(unsigned pin, bool& lv, bool& drv) const;
  unsigned pins_;
  std::vector<uint16_t> ctrl_;
  std::vector<uint32_t> latch_, input_;
  std::vector<int8_t> alt_;
};

// Bus frames for the device's frame table. GPIO registers have no EALLOW model and no
// side effects on reads; the debugger writes them like the CPU.
class GpioCtrlFrame : public Peripheral {
 public:
  explicit GpioCtrlFrame(Gpio& g) : g_(g) {}
  const char* kind() const override { return "gpio_ctrl"; }
  uint16_t read(uint32_t off, const BusCtx&) override { return g_.ctrl_read(off); }
  void write(uint32_t off, uint16_t v, const BusCtx&) override { g_.ctrl_write(off, v); }
 private:
  Gpio& g_;
};

class GpioDataFrame : public Peripheral {
 public:
  explicit GpioDataFrame(Gpio& g) : g_(g) {}
  const char* kind() const override { return "gpio_data"; }
  uint16_t read(uint32_t off, const BusCtx&) override { return g_.data_read(off); }
  void write(uint32_t off, uint16_t v, const BusCtx&) override { g_.data_write(off, v); }
 private:
  Gpio& g_;
};

// F2838x data read frame (GPIODATAREAD 0x7F80): GPxDAT_R, 32 bits per port (2 words), the
// pin levels as GPxDAT reads them; writes have no effect (C2000Ware f2838x hw_gpio.h).
class GpioDataReadFrame : public Peripheral {
 public:
  explicit GpioDataReadFrame(Gpio& g) : g_(g) {}
  const char* kind() const override { return "gpio_data_read"; }
  uint16_t read(uint32_t off, const BusCtx&) override {
    uint16_t v = 0;
    const unsigned first = (off / 2) * 32 + (off & 1) * 16;
    for (unsigned b = 0; b < 16; ++b)
      if (first + b < g_.pins() && g_.level(first + b)) v = uint16_t(v | (1u << b));
    return v;
  }
  void write(uint32_t, uint16_t, const BusCtx&) override {}
 private:
  Gpio& g_;
};

}  // namespace dt::soc::c2000
