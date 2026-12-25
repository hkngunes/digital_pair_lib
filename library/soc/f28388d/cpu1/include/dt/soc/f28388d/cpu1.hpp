// SPDX-License-Identifier: Apache-2.0
// TMS320F28388D, CPU1 subsystem (plain C++, no SystemC). Plan step M1: CPU1 alone; M3 adds
// the CPU1<->CPU2 IPC, the shared GS/message RAMs (SharedC28x) and the CPU2 reset control
// (CPU2 itself: soc/f28388d/cpu2, both together: soc/f28388d/c28x_dual). M4 adds the CPU1<->CM
// IPC (0x5CE40), the CPU1<->CM message RAMs and the CM reset control (CMRESCTL); the CM
// itself: soc/f28388d/cm, CPU1 + CM together: soc/f28388d/cpu1_cm. M5 adds the owner selection
// of SCI A-D (DEVCFG CPUSEL5) and of the GPIO pins (GPxCSEL), shared with CPU2 through
// SharedC28x; all three cores together: soc/f28388d/device. M6 adds the control units
// (c2000::ControlUnits: ePWM1-16, ADCA-D, eQEP1-3, CMPSS1-8, X-BARs) and their owner selection
// (CPUSEL0/2/11/12). M8 adds I2C A-B and SPI A-D (c2000::I2c, c2000::Spi) and their owner
// selection (CPUSEL7, CPUSEL6). EMIF1 and EMIF2 (soc/f28388d/emif): registers, EMIFxCONFIG and
// the chip-select windows; EMIF1 is shared with CPU2 (EMIF1MSEL). The board side of a chip
// select is an emif::ExtDevice (emif(1).attach(cs, dev)).
//
// C28x core + F2838x memory map + boot ROM model + flash folder + PIE, CPU timers 0-2,
// SCI A-D, watchdog, GPIO, the F2838x clock tree (PLL with IMULT/REFDIV/ODIV), DCC0-2 (the
// PLL check of driverlib SysCtl_setClock), MEMCFG RAM init and the flash pump semaphore at
// its F2838x address.
//
//   dt::soc::f28388d::Cpu1Config cfg;  cfg.flash_dir = "kart/flash/cpu1";
//   dt::soc::f28388d::Cpu1 cpu1(cfg);
//   cpu1.on_sci_tx = [](unsigned sci, const SciFrame& f) { putchar(f.data); };
//   cpu1.power_on();                 // firmware from flash_dir, boot ROM -> 0x080000
//   cpu1.run_for(1 * kPsPerS);
//
// Addresses are C28x WORD addresses. The shared C2000 parts (CPU bus, frame table, flash
// folder, boot ROM frame, time loop, PIE, CPU timers, SCI, watchdog, GPIO, loader) are in
// library/soc/c2000_common (dt::soc::c2000::DeviceBase).
#pragma once

#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "dt/soc/c2000/control.hpp"
#include "dt/soc/c2000/device_base.hpp"
#include "dt/soc/c2000/gpio.hpp"
#include "dt/soc/c2000/i2c.hpp"
#include "dt/soc/c2000/spi.hpp"
#include "dt/soc/c2000/xint.hpp"
#include "dt/soc/c2000/peripherals.hpp"
#include "dt/soc/f28388d/clocks.hpp"
#include "dt/soc/f28388d/dcc.hpp"
#include "dt/soc/f28388d/emif/emif.hpp"
#include "dt/soc/f28388d/ipc.hpp"
#include "dt/soc/f28388d/owned.hpp"
#include "dt/soc/f28388d/shared_c28x.hpp"

namespace dt::soc::f28388d {

using c2000::Chunk;
using c2000::CpuTimer;
using c2000::FlashSector;
using c2000::Gpio;
using c2000::Image;
using c2000::ImageFormat;
using c2000::Peripheral;
using c2000::Pie;
using c2000::Sci;
using c2000::SciFrame;
using c2000::StorageFrame;
using c2000::Symbol;
using c2000::Watchdog;

// Memory map (word addresses; C2000Ware f2838x hw_memmap.h and 2838x_FLASH_lnk_cpu1.cmd).
namespace map {
constexpr uint32_t kM0 = 0x000000, kM1 = 0x000400, kMSize = 0x400;
constexpr uint32_t kClaToCpu = 0x001480, kCpuToCla = 0x001500, kClaToDma = 0x001680, kDmaToCla = 0x001700;
constexpr uint32_t kClaMsgSize = 0x80;
constexpr uint32_t kLs0 = 0x008000, kLsSize = 0x800, kLsCount = 8;      // LS0-7
constexpr uint32_t kD0 = 0x00C000, kD1 = 0x00C800, kDSize = 0x800;      // D0, D1
constexpr uint32_t kGs0 = shared_map::kGs0, kGsSize = shared_map::kGsSize, kGsCount = shared_map::kGsCount;   // GS0-15 (0xD000..0x1CFFF), shared with CPU2
constexpr uint32_t kCmToCpuMsg = 0x038000;     // CM -> CPU1 (read-only for CPU1), 2 x 0x400
constexpr uint32_t kCpuToCmMsg = 0x039000;     // CPU1 -> CM, 2 x 0x400
constexpr uint32_t kCpu1ToCpu2Msg = 0x03A000;  // CPU1 -> CPU2, 2 x 0x400
constexpr uint32_t kCpu2ToCpu1Msg = 0x03B000;  // CPU2 -> CPU1 (read-only for CPU1), 2 x 0x400
constexpr uint32_t kMsgSize = 0x800;
constexpr uint32_t kFlash = 0x080000, kFlashSize = 0x040000;  // CPU1 flash bank, 256K words
constexpr uint32_t kTiOtp = 0x070000, kTiOtpSize = 0x800;     // TI OTP (UID 0x070200, Device_cal 0x070260)
constexpr uint32_t kUid = 0x070200;
constexpr uint32_t kDeviceCal = 0x070260;
constexpr uint32_t kDcsmOtp = 0x078000, kDcsmOtpSize = 0x400; // Z1 0x078000, Z2 0x078200
constexpr uint32_t kBootRom = 0x3F8000, kBootRomSize = 0x8000;   // reset vector 0x3FFFC0 [A-B5]
constexpr uint32_t kBootRomDefaultIsr = 0x3FF000;             // model: default ISR (SB $,UNC)
constexpr uint32_t kIpcCpu = shared_map::kIpcCpu;   // IPC CPU1<->CPU2 registers (PUMPREQUEST at +0x24)
constexpr uint32_t kIpcCm = shared_map::kIpcCm; // IPC CPU1<->CM registers (no PUMPREQUEST)
constexpr uint32_t kCmConf = 0x05DC00;         // CMCONF: CMRESCTL at +0, PALLOCATE0 at +0x20
constexpr uint32_t kDcc0 = 0x05E700, kDccStride = 0x40;
// EMIF chip-select windows, decoded by the EMIF model (emif_regs.hpp) [A-E1, EM-2]
constexpr uint32_t kEmif1Cs2 = 0x100000, kEmif1Cs4End = 0x3E0000;
constexpr uint32_t kEmif1Cs0 = 0x80000000u, kEmif1Cs0End = 0x90000000u;
constexpr uint32_t kEmif2Cs2 = 0x002000, kEmif2Cs2End = 0x003000;
constexpr uint32_t kEmif2Cs0 = 0x90000000u, kEmif2Cs0End = 0x92000000u;
}  // namespace map

// Flash sectors (2838x_FLASH_lnk_cpu1.cmd FLASH0..13): 0-3 8K, 4-9 32K, 10-13 8K words.
// Names are letters A..N like on F2837xD (sector 0 = 'A').
const std::vector<FlashSector>& flash_sectors();

// Shared settings: c2000::CommonConfig (flash folder, persistence, boot = pins|flash|debugger ...).
struct Cpu1Config : c2000::CommonConfig {
  Cpu1Config() { fpu64 = true; }       // F2838x C28x cores: FPU64 (projects build with fpu64)
  bool gpio72 = true, gpio84 = true;   // boot pins: 1/1 Get mode -> flash 0x080000 [A-B2]
  double xtal_hz = 25e6;               // Hakan's board (TI controlCARD): 25 MHz crystal
  double adc_vrefhi = 3.0;             // ADC VREFHI (V): controlCARD 3.0 V; Hakan's board AD780 [M7]
  // Shared with CPU2 (GS RAM, CPU1<->CPU2 message RAMs, IPC). Null: CPU1 makes its own
  // (CPU1 alone). Must outlive the Cpu1.
  SharedC28x* shared = nullptr;
};

class Cpu1 : public c2000::DeviceBase {
 public:
  explicit Cpu1(Cpu1Config cfg = {});
  ~Cpu1() override;

  Pie& pie() { return pie_; }
  Sci& sci(unsigned i) { return *sci_[i]; }         // 0..3 = A..D
  CpuTimer& timer(unsigned i) { return *timer_[i]; }
  ClockCfg& clocks() { return clk_; }
  CpuSys& cpusys() { return cpusys_; }
  Dcc& dcc(unsigned i) { return *dcc_[i]; }         // 0..2
  Watchdog& watchdog() { return wd_; }
  Gpio& gpio() { return gpio_; }
  const Cpu1Config& config() const { return cfg_; }
  SharedC28x& shared() { return *sh_; }
  Ipc28View& ipc() { return *ipc_view_; }
  // CPU2 reset control (DEVCFG CPU2RESCTL, key 0xA5A5 in 31:16; RSTSTAT.CPU2RES): CPU2 is held
  // in reset after a device reset until CPU1 releases it (Device_bootCPU2).
  bool cpu2_held() const { return cpu2_held_; }
  std::function<void(bool hold)> on_cpu2_reset_control;   // CPU1 changed CPU2RESCTL.RESET
  std::function<void()> on_device_reset;                  // XRS/watchdog/power-on reset of CPU1
  std::function<void(double sysclk_hz)> on_sysclk;        // SYSCLK changed (CPU2 runs from it too)
  // CM reset control (CMCONF CMRESCTL, key 0xA5A5 in 31:16, EALLOW): RESET in bit 0, RESETSTS
  // in bit 1 (1 = CM out of reset). The CM is held in reset after a device reset until CPU1
  // releases it (Device_bootCM) [A-CMR1].
  bool cm_held() const { return cm_held_; }
  Ipc28View& ipc_cm() { return *ipc_cm_view_; }
  std::function<void(bool hold)> on_cm_reset_control;     // CPU1 changed CMRESCTL.RESET
  std::function<void(double cmclk_hz)> on_cmclk;          // CMCLK changed (the CM runs from it)

  // Control peripherals (M6): ePWM1-16, ADCA-D, eQEP1-3, CMPSS1-8, input and ePWM X-BAR. CPU2
  // reaches the units that DEVCFG CPUSEL0/2/11/12 give it; their interrupts go to its PIE.
  c2000::ControlUnits& control() { return *control_; }
  // The level the device drives on a GPIO pin changed (GPIO latch or a peripheral such as an
  // ePWM output); driven = false: the pin is released (input or Hi-Z).
  std::function<void(unsigned pin, bool level, bool driven)> on_pin;

  // External interrupts XINT1-5 of CPU1 (0x7070): input X-BAR INPUT4, 5, 6, 13, 14 -> PIE 1.4, 1.5,
  // 12.1-12.3. CPU2 has its own copy behind the same X-BAR.
  c2000::Xint& xint() { return xint_; }

  // I2C A-B and SPI A-D (M8). CPU2 reaches the modules that DEVCFG CPUSEL7 / CPUSEL6 give it;
  // their interrupts go to the owner's PIE (I2CA 8.1/8.2, I2CB 8.3/8.4, SPIA 6.1/6.2, SPIB 6.3/6.4,
  // SPIC 6.9/6.10, SPID 6.11/6.12; f2838x hw_ints.h). The bus outside: on_i2c (one call per phase,
  // the target answers in place; unset: nobody on the bus) and on_spi (one call per character).
  c2000::I2c& i2c(unsigned i) { return *i2c_[i]; }   // 0..1 = A..B
  c2000::Spi& spi(unsigned i) { return *spi_[i]; }   // 0..3 = A..D
  std::function<void(unsigned i2c, c2000::I2cXfer&)> on_i2c;
  std::function<void(unsigned spi, c2000::SpiXfer&)> on_spi;

  // EMIF1 (n = 1) and EMIF2 (n = 2). EMxCLK = SYSCLK / PERCLKDIVSEL.EMIFxCLKDIV [A-E2]; the CPU
  // waits for every bus cycle [A-E3]. Nothing attached to a chip select: open bus, 0xFFFF.
  emif::Emif& emif(unsigned n) { return n == 2 ? emif2_ : emif1_; }

  // Character sent on SCI A..D (whichever core owns the SCI by CPUSEL5: the pin is the same).
  std::function<void(unsigned sci, const SciFrame&)> on_sci_tx;
  void sci_receive(unsigned sci, const SciFrame& f);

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
  double dcc_clk0(unsigned sel) const;
  double dcc_clk1(unsigned sel) const;

  Cpu1Config cfg_;
  std::vector<uint16_t>* otp_ = nullptr;
  std::vector<uint16_t>* rom_ = nullptr;
  ClockCfg clk_;
  CpuSys cpusys_;
  Pie pie_;
  c2000::PieVectorFrame pie_vectors_{pie_};
  std::unique_ptr<CpuTimer> timer_[3];
  std::unique_ptr<Sci> sci_[4];
  std::unique_ptr<Dcc> dcc_[3];
  Watchdog wd_;
  c2000::Xint xint_;
  Gpio gpio_;
  c2000::GpioCtrlFrame gpio_ctrl_{gpio_};
  CselGpioDataFrame gpio_data_{gpio_, 0};   // writes reach the pins GPxCSEL gives CPU1 (M5)
  std::unique_ptr<OwnedFrame> sci_frame_[4];  // SCI A-D as CPU1 sees them (CPUSEL5, M5)
  std::unique_ptr<c2000::I2c> i2c_[2];          // M8
  std::unique_ptr<c2000::Spi> spi_[4];
  std::unique_ptr<OwnedFrame> i2c_frame_[2];  // as CPU1 sees them (CPUSEL7)
  std::unique_ptr<OwnedFrame> spi_frame_[4];  // (CPUSEL6)
  void make_i2c_spi();
  void make_xint();
  c2000::GpioDataReadFrame gpio_data_read_{gpio_};
  StorageFrame* memcfg_ = nullptr;
  StorageFrame* devcfg_ = nullptr;
  std::unique_ptr<SharedC28x> own_shared_;
  SharedC28x* sh_ = nullptr;
  std::unique_ptr<Ipc28View> ipc_view_;
  std::unique_ptr<Ipc28View> ipc_cm_view_;
  StorageFrame* cmconf_ = nullptr;
  uint16_t cmresctl_lo_ = 0;
  bool cm_held_ = true;
  void set_cm_held(bool hold);
  uint16_t cpu2resctl_lo_ = 0;
  bool cpu2_held_ = true;
  void set_cpu2_held(bool hold);
  emif::Emif emif1_{emif::Config{1}}, emif2_{emif::Config{2}};
  emif::EmifConfig emif1_cfg_{emif1_}, emif2_cfg_{emif2_};
  emif::EmifRegsPort emif_regs_[2] = {{emif1_, emif::Master::Cpu1}, {emif2_, emif::Master::Cpu1}};
  emif::EmifConfigPort emif_config_[2] = {{emif1_cfg_, emif::Master::Cpu1}, {emif2_cfg_, emif::Master::Cpu1}};
  void make_emif();
  std::unique_ptr<c2000::ControlUnits> control_;            // M6
  std::vector<std::unique_ptr<OwnedFrame>> control_frames_; // control units as CPU1 sees them (CPUSELx)
};

}  // namespace dt::soc::f28388d
