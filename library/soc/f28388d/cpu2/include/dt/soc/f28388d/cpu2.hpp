// SPDX-License-Identifier: Apache-2.0
// TMS320F28388D, CPU2 subsystem (plain C++, no SystemC). Plan step M3.
//
// The second C28x core: its own M0/M1, LS0-7, D0/D1, CLA message RAMs, flash bank (0x080000,
// same sectors as CPU1), boot ROM, PIE, CPU timers 0-2, watchdog, MEMCFG; shared with CPU1
// through SharedC28x: GS0-15 (owner = MEMCFG GSxMSEL of CPU1), the message RAMs (CPU2 writes
// 0x3B000, reads 0x3A000) and the CPU1<->CPU2 IPC registers at 0x5CE00 (Ipc28View side 1).
// CPU2 has no clock tree of its own: it runs from CPU1's SYSCLK (set_sysclk_hz).
//
// Boot (C2000Ware device.c Device_bootCPU2): CPU1 writes CPU1TOCPU2IPCBOOTMODE
// (BOOT_KEY 0x5A in 31:24, frequency in MHz in 15:8, copy length in 19:16, mode in 7:0),
// sets IPC flag 0 and releases CPU2 from reset. The CPU2 boot ROM model then reads the mode,
// acknowledges flag 0 and jumps [A-C2B1..A-C2B4]:
//   0x03/0x23/0x43/0x63  flash sector 0/4/8/13 (0x080000, 0x088000, 0x0A8000, 0x0BE000)
//   0x0A/0x2A/0x4A/0x6A  the same sectors ("secure" flash; DCSM is not modelled)
//   0x05                 M0 RAM (0x000000)
//   0x0C                 copy N*100 words of the CPU1->CPU2 message RAM to M1 (0x400) and
//                        jump there (N = bits 19:16)
// Without a valid mode and flag 0 the boot ROM waits (poll_boot() finishes the boot later).
// With boot = "debugger" CPU2 starts at the image entry point when released, like a debugger
// "Load Program" on CPU2.
//
// Shared with CPU1 since plan step M5 (when CPU1 is built with the same SharedC28x): SCI A-D
// by CPUSEL5 (CPU2 reaches an SCI only when CPU1 gave it to CPU2; its interrupts then come to
// CPU2's PIE) and the GPIO data registers by GPxCSEL (CPU2's writes drive the pins selected for
// CPU2; every core reads the pin levels). The GPIO control registers belong to CPU1: on CPU2
// they keep what is written [A-CSEL2]. Without CPU1 (tests) these frames keep what is written.
//
// M6: the control units (ePWM, eQEP, CMPSS, ADC) live in Cpu1; CPU2 reaches the ones DEVCFG
// CPUSEL0/2/11/12 give it (OwnedFrame) and gets their interrupts; its timers' TINT trigger the
// ADCs (29-31) [A-CU2].
// EMIF1 lives in Cpu1 too: CPU2 reads its registers and chip-select windows, and writes them
// after it grabbed EMIF1 (EMIF1MSEL in its EMIF1CONFIG frame) [EM-4, EM-8]. EMIF2 is CPU1's.
// Not modelled (README): the other CPUSELx peripherals (SPI, I2C, CAN ...: on CPU2 their frames
// keep what is written), CPU2<->CM IPC, CLA, DMA.
#pragma once

#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "dt/soc/c2000/device_base.hpp"
#include "dt/soc/c2000/peripherals.hpp"
#include "dt/soc/c2000/xint.hpp"
#include "dt/soc/f28388d/emif/emif.hpp"
#include "dt/soc/f28388d/ipc.hpp"
#include "dt/soc/f28388d/owned.hpp"
#include "dt/soc/f28388d/shared_c28x.hpp"

namespace dt::soc::f28388d {

struct Cpu2Config : c2000::CommonConfig {
  Cpu2Config() { fpu64 = true; boot = "pins"; }   // "pins": CPU2 has no boot pins, the mode comes from IPC
  // Shared with CPU1 (GS RAM, message RAMs, IPC). Null: CPU2 makes its own (tests). Must
  // outlive the Cpu2.
  SharedC28x* shared = nullptr;
};

class Cpu2 : public c2000::DeviceBase {
 public:
  explicit Cpu2(Cpu2Config cfg = {});
  ~Cpu2() override;

  c2000::Pie& pie() { return pie_; }
  c2000::CpuTimer& timer(unsigned i) { return *timer_[i]; }
  c2000::Watchdog& watchdog() { return wd_; }
  Ipc28View& ipc() { return *ipc_view_; }
  c2000::Xint& xint() { return xint_; }   // CPU2's own XINT1-5 behind CPU1's input X-BAR
  SharedC28x& shared() { return *sh_; }
  const Cpu2Config& config() const { return cfg_; }

  // SYSCLK of CPU1's clock tree (CPU2 has none): CPU speed and CPU timers.
  void set_sysclk_hz(double hz);
  double sysclk_hz() const { return sysclk_hz_; }

  // Boot ROM waiting for CPU1 (no valid BOOTMODE key or IPC flag 0 yet).
  bool boot_waiting() const { return boot_waiting_; }
  // Finish a waiting boot if CPU1 has now written the mode and flag 0. true = booted now.
  bool poll_boot();
  // Last boot: what the boot ROM model did ("flash", "m0", "msgram_copy", "wait", ...).
  const std::string& boot_kind() const { return boot_kind_; }

 protected:
  void reset_hw() override;
  std::string boot_mode_from_pins() const override { return "ipc"; }
  bool boot_entry(const std::string& mode, uint32_t& entry) override;
  bool storage_write_hook(c2000::StorageFrame& s, uint32_t off, uint16_t v, bool eallow) override;

 private:
  static c2000::DeviceInfo make_info();
  void build_map();
  void init_rom_otp();
  bool decode_boot(uint32_t& entry);

  Cpu2Config cfg_;
  std::unique_ptr<SharedC28x> own_shared_;
  SharedC28x* sh_ = nullptr;
  std::unique_ptr<Ipc28View> ipc_view_;
  std::vector<uint16_t>* rom_ = nullptr;
  std::vector<uint16_t>* otp_ = nullptr;
  c2000::Pie pie_;
  c2000::PieVectorFrame pie_vectors_{pie_};
  std::unique_ptr<c2000::CpuTimer> timer_[3];
  c2000::Watchdog wd_;
  c2000::Xint xint_;
  c2000::StorageFrame* memcfg_ = nullptr;
  std::unique_ptr<OwnedFrame> sci_frame_[4];          // SCI A-D through CPUSEL5 (M5)
  std::unique_ptr<OwnedFrame> i2c_frame_[2];          // I2C A-B through CPUSEL7 (M8)
  std::unique_ptr<OwnedFrame> spi_frame_[4];          // SPI A-D through CPUSEL6 (M8)
  std::vector<std::unique_ptr<OwnedFrame>> control_frames_;   // ePWM/eQEP/CMPSS/ADC through CPUSELx (M6)
  std::unique_ptr<emif::EmifRegsPort> emif1_regs_;    // EMIF1 as CPU2 sees it (EMIF1MSEL)
  std::unique_ptr<emif::EmifConfigPort> emif1_config_;
  std::unique_ptr<CselGpioDataFrame> gpio_data_;      // GPIO data through GPxCSEL (M5)
  std::unique_ptr<c2000::GpioDataReadFrame> gpio_data_read_;
  double sysclk_hz_ = 10e6;      // INTOSC2 until CPU1 changes the clocks [A-C2C1]
  bool boot_waiting_ = false;
  std::string boot_kind_;
};

}  // namespace dt::soc::f28388d
