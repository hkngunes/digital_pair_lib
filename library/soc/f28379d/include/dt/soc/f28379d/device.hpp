// SPDX-License-Identifier: Apache-2.0
// TMS320F28379D, CPU1 subsystem (plain C++, no SystemC): C28x core + memory map +
// boot ROM model + flash folder + the M1/M2 peripherals (PIE, CPU timers 0-2, SCI A-D,
// clock tree, watchdog, GPIO data, MEMCFG RAM init, flash pump semaphore).
//
// Typical use (what a "digital board" does at power on):
//   dt::soc::f28379d::DeviceConfig cfg;  cfg.flash_dir = "board/flash";
//   dt::soc::f28379d::Device dev(cfg);
//   dev.on_sci_tx = [](unsigned sci, const SciFrame& f) { putchar(f.data); };
//   dev.power_on();                 // loads the firmware found in flash_dir, boot ROM -> 0x080000
//   dev.run_for(1 * kPsPerS);       // 1 s of device time
//
// Addresses are C28x WORD addresses (16-bit words). Unmodelled peripheral frames
// behave as plain register storage (writes read back) and are reported once each
// as "unmodelled_peripheral" events, so start-up code that only configures them
// keeps running; see README / DOGRULAMA_NOTLARI.md for the list.
//
// The shared C2000 parts (CPU bus, frame table, flash folder, boot ROM frame, time loop,
// PIE, CPU timers, SCI, watchdog, GPIO, loader) are in library/soc/c2000_common
// (dt::soc::c2000::DeviceBase). This file adds what is F28379D-specific: the memory map,
// the peripheral frame list, clocks (CLKCFG/CPUSYS), boot pins, MEMCFG RAM init and the
// flash pump semaphore.
#pragma once

#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <vector>

#include "dt/soc/c2000/control.hpp"
#include "dt/soc/c2000/i2c.hpp"
#include "dt/soc/c2000/spi.hpp"
#include "dt/soc/c2000/device_base.hpp"
#include "dt/soc/c2000/gpio.hpp"
#include "dt/soc/f28379d/loader.hpp"
#include "dt/soc/f28379d/peripherals.hpp"

namespace dt::soc::f28379d {

// Memory map constants (word addresses, C2000Ware hw_memmap.h / F2837xD linker files).
namespace map {
constexpr uint32_t kM0 = 0x000000, kM1 = 0x000400, kMSize = 0x400;
constexpr uint32_t kLs0 = 0x008000, kLsSize = 0x800, kLsCount = 6;
constexpr uint32_t kD0 = 0x00B000, kDSize = 0x800;
constexpr uint32_t kGs0 = 0x00C000, kGsSize = 0x1000, kGsCount = 16;
constexpr uint32_t kCla2Cpu = 0x001480, kCpu2Cla = 0x001500, kClaMsgSize = 0x80;
constexpr uint32_t kIpcMsg = 0x03F800, kIpcMsgSize = 0x800;      // CPU2->CPU1 + CPU1->CPU2 message RAM
constexpr uint32_t kFlash = 0x080000, kFlashSize = 0x040000;     // CPU1 flash bank 0, 256K words
constexpr uint32_t kTiOtp = 0x070000, kTiOtpSize = 0x800;        // TI OTP (Device_cal at 0x070260, UID 0x0703C0)
constexpr uint32_t kDeviceCal = 0x070260;
constexpr uint32_t kUid = 0x0703C0;
constexpr uint32_t kDcsmOtp = 0x078000, kDcsmOtpSize = 0x400;
constexpr uint32_t kBootRom = 0x3F8000, kBootRomSize = 0x8000;   // reset vector at 0x3FFFC0
constexpr uint32_t kBootRomDefaultIsr = 0x3FF000;                // model: default ISR stub (SB $,UNC)
// EMIF windows (EMIF_NOTLARI.md E-5, same table as the EMIF16 bridge)
constexpr uint32_t kEmif1Cs2 = 0x100000, kEmif1Cs2End = 0x300000;
constexpr uint32_t kEmif1Cs3 = 0x300000, kEmif1Cs3End = 0x380000;
constexpr uint32_t kEmif1Cs4 = 0x380000, kEmif1Cs4End = 0x3E0000;
constexpr uint32_t kEmif1Cs0 = 0x80000000u, kEmif1Cs0End = 0x90000000u;
constexpr uint32_t kEmif2Cs2 = 0x002000, kEmif2Cs2End = 0x003000;
constexpr uint32_t kEmif2Cs0 = 0x90000000u, kEmif2Cs0End = 0x92000000u;
}  // namespace map

// Flash sectors of bank 0 (F2837xD_FLASH_lnk_cpu1.cmd): A-D 8K, E-J 32K, K-N 8K words.
using c2000::FlashSector;
const std::vector<FlashSector>& flash_sectors();

// Shared settings (flash folder, persistence, hex options, boot = pins|flash|debugger,
// flash_entry, fpu32, trace, unmodelled_as_storage, stop_on_estop): c2000::CommonConfig.
// boot = "pins": GPIO72, GPIO84 = 1,1 -> Get mode -> flash 0x080000.
struct DeviceConfig : c2000::CommonConfig {
  bool gpio72 = true, gpio84 = true;
  double xtal_hz = 10e6;            // LAUNCHXL-F28379D: 10 MHz crystal
};

// GPIO: control frame (0x7C00, storage: mux/dir/pull-ups) and data frame (0x7F00):
// per port (A..F, 8 words apart) DAT, SET, CLEAR, TOGGLE (32-bit each); 169 pins.
using c2000::Gpio;

class Device : public c2000::DeviceBase {
 public:
  explicit Device(DeviceConfig cfg = {});

  // Components
  Pie& pie() { return pie_; }
  Sci& sci(unsigned i) { return *sci_[i]; }                // 0..3 = A..D
  CpuTimer& timer(unsigned i) { return *timer_[i]; }
  ClockCfg& clocks() { return clk_; }
  CpuSys& cpusys() { return cpusys_; }
  Watchdog& watchdog() { return wd_; }
  Gpio& gpio() { return gpio_; }
  const DeviceConfig& config() const { return cfg_; }

  // Control peripherals (M6 of the F28388D plan, shared layer): ePWM1-12, ADCA-D, eQEP1-3,
  // CMPSS1-8, input and ePWM X-BAR.
  c2000::ControlUnits& control() { return *control_; }
  // I2C A-B and SPI A-C (M8 of the F28388D plan, shared layer). Bus outside: on_i2c (one call
  // per phase, the target answers in place; unset: nobody on the bus), on_spi (per character).
  c2000::I2c& i2c(unsigned i) { return *i2c_[i]; }   // 0..1 = A..B
  c2000::Spi& spi(unsigned i) { return *spi_[i]; }   // 0..2 = A..C
  std::function<void(unsigned i2c, c2000::I2cXfer&)> on_i2c;
  std::function<void(unsigned spi, c2000::SpiXfer&)> on_spi;

  // External connections.
  // The level the device drives on a GPIO pin changed (GPIO latch or a peripheral such as an
  // ePWM output); driven = false: the pin is released (input or Hi-Z).
  std::function<void(unsigned pin, bool level, bool driven)> on_pin;
  std::function<void(unsigned sci, const SciFrame&)> on_sci_tx;   // character sent on SCI A..D
  void sci_receive(unsigned sci, const SciFrame& f);
  // EMIF hooks (word address, as the EMIF16 bridge expects). Return false = no device
  // responds (bus error). Unset hook -> reads 0xFFFF, writes ignored, event once.
  ExtMem emif1, emif2;

 protected:
  void reset_hw() override;
  std::string boot_mode_from_pins() const override;
  bool storage_write_hook(StorageFrame& s, uint32_t off, uint16_t v, bool eallow) override;
  void after_periph_write(Peripheral* p) override;

 private:
  static c2000::DeviceInfo make_info();
  void build_map();
  void update_clocks();
  void init_rom_otp();

  DeviceConfig cfg_;
  // memories (owned by DeviceBase)
  std::vector<uint16_t>* otp_ = nullptr;
  std::vector<uint16_t>* rom_ = nullptr;
  // peripherals
  ClockCfg clk_;
  CpuSys cpusys_;
  Pie pie_;
  c2000::PieVectorFrame pie_vectors_{pie_};
  std::unique_ptr<CpuTimer> timer_[3];
  std::unique_ptr<Sci> sci_[4];
  Watchdog wd_;
  Gpio gpio_;
  c2000::GpioCtrlFrame gpio_ctrl_{gpio_};
  c2000::GpioDataFrame gpio_data_{gpio_};
  StorageFrame* memcfg_ = nullptr;
  StorageFrame* ipc_ = nullptr;
  uint16_t pump_low_ = 0;
  std::unique_ptr<c2000::ControlUnits> control_;
  std::unique_ptr<c2000::I2c> i2c_[2];
  std::unique_ptr<c2000::Spi> spi_[3];
};

}  // namespace dt::soc::f28379d
