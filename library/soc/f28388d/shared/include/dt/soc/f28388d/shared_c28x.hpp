// SPDX-License-Identifier: Apache-2.0
// What the cores of the F28388D share (plain C++, no SystemC): GS0-15 RAM with its owner
// selection (MEMCFG GSxMSEL, written by CPU1), the CPU1<->CPU2 message RAMs and IPC channel
// and (plan step M4) the CPU1<->CM message RAMs and IPC channel. Cpu1, Cpu2 and Cm map these
// into their buses; when a core is built without one (Cpu1 alone, plan step M1), it makes its
// own. The name stays from M3, when only the two C28x cores shared it.
//
//   GS RAM:    0x00D000-0x01CFFF, 16 blocks of 0x1000 words. Owner (GSxMSEL bit n: 0 CPU1,
//              1 CPU2) may read, fetch and write; the other core may read and fetch, its
//              writes have no effect [A-GS1].
//   CPU1->CPU2 message RAM 0x03A000 (0x800 words): CPU1 writes, CPU2 reads.
//   CPU2->CPU1 message RAM 0x03B000 (0x800 words): CPU2 writes, CPU1 reads.
//   CPU1->CM message RAM 0x039000 (0x800 words; CM 0x20080000): CPU1 writes, CM reads.
//   CM->CPU1 message RAM 0x038000 (0x800 words; CM 0x20082000): CM writes, CPU1 reads.
// Addresses are C28x word addresses (both C28x cores see the same addresses). The CM sees a
// message RAM word w at byte address base + 2*w (little endian) [A-CMM1].
//
// Plan step M5 adds the peripherals the two C28x cores share by owner selection:
//   SCI A-D:  the objects live in Cpu1 (sci[i]); DEVCFG CPUSEL5 bits 3:0 (written by CPU1)
//             select the owner, 0 CPU1 / 1 CPU2. Only the owner reaches the registers and
//             gets the interrupts [A-SEL1..A-SEL3].
//   GPIO:     the object lives in Cpu1 (gpio); GPxCSEL (CPU1's GPIO control registers) selects
//             per pin which core's data register writes drive the pin [A-CSEL1..A-CSEL3].
#pragma once

#include <cstdint>
#include <functional>
#include <vector>

#include "dt/soc/c2000/device_base.hpp"
#include "dt/soc/c2000/control.hpp"
#include "dt/soc/c2000/gpio.hpp"
#include "dt/soc/f28388d/ipc.hpp"
#include "dt/soc/f28388d/owned.hpp"

namespace dt::soc::f28388d {

namespace emif { class Emif; class EmifConfig; }   // dt/soc/f28388d/emif/emif.hpp

namespace shared_map {
constexpr uint32_t kGs0 = 0x00D000, kGsSize = 0x1000, kGsCount = 16;
constexpr uint32_t kCpu1ToCpu2Msg = 0x03A000;
constexpr uint32_t kCpu2ToCpu1Msg = 0x03B000;
constexpr uint32_t kMsgSize = 0x800;
constexpr uint32_t kIpcCpu = 0x05CE00;   // CPU1<->CPU2 IPC registers (both cores)
constexpr uint32_t kCmToCpu1Msg = 0x038000;   // CM -> CPU1 (C28x word address)
constexpr uint32_t kCpu1ToCmMsg = 0x039000;   // CPU1 -> CM
constexpr uint32_t kIpcCm = 0x05CE40;    // CPU1<->CM IPC registers (CPU1's view)
}  // namespace shared_map

// Flash sectors of a C28x flash bank (2838x_FLASH_lnk_cpu1.cmd / _cpu2.cmd FLASH0..13, CPU1
// and CPU2 each have their own bank at 0x080000): 0-3 8K, 4-9 32K, 10-13 8K words. Names are
// letters A..N like on F2837xD (sector 0 = 'A').
inline const std::vector<dt::soc::c2000::FlashSector>& c28x_flash_sectors() {
  static const std::vector<dt::soc::c2000::FlashSector> s = {
      {'A', 0x080000, 0x2000}, {'B', 0x082000, 0x2000}, {'C', 0x084000, 0x2000}, {'D', 0x086000, 0x2000},
      {'E', 0x088000, 0x8000}, {'F', 0x090000, 0x8000}, {'G', 0x098000, 0x8000}, {'H', 0x0A0000, 0x8000},
      {'I', 0x0A8000, 0x8000}, {'J', 0x0B0000, 0x8000}, {'K', 0x0B8000, 0x2000}, {'L', 0x0BA000, 0x2000},
      {'M', 0x0BC000, 0x2000}, {'N', 0x0BE000, 0x2000}};
  return s;
}

struct SharedC28x {
  SharedC28x() : gs(shared_map::kGsSize * shared_map::kGsCount, 0),
                 cpu1_to_cpu2(shared_map::kMsgSize, 0), cpu2_to_cpu1(shared_map::kMsgSize, 0),
                 cpu1_to_cm(shared_map::kMsgSize, 0), cm_to_cpu1(shared_map::kMsgSize, 0) {
    cm_ipc.counter_from = &ipc;   // one IPC counter in the device [A-CMI2]
  }

  std::vector<uint16_t> gs;             // GS0..GS15
  std::vector<uint16_t> cpu1_to_cpu2;   // message RAM 0x3A000
  std::vector<uint16_t> cpu2_to_cpu1;   // message RAM 0x3B000
  uint16_t gs_msel = 0;                 // MEMCFG GSxMSEL bits 15:0 (1 = CPU2 owns GSn)
  IpcChannel ipc;                       // CPU1 (side 0) <-> CPU2 (side 1)
  std::vector<uint16_t> cpu1_to_cm;     // message RAM 0x39000 (CM 0x20080000)
  std::vector<uint16_t> cm_to_cpu1;     // message RAM 0x38000 (CM 0x20082000)
  IpcChannel cm_ipc;                    // CPU1 (side 0) <-> CM (side 1)

  // ---- peripherals shared by owner selection (M5)
  uint16_t cpusel5 = 0;                       // DEVCFG CPUSEL5 bits 15:0 (SCI A-D in 3:0)
  dt::soc::c2000::Peripheral* sci[4] = {};    // SCI A-D (in Cpu1); null: no CPU1
  dt::soc::c2000::Gpio* gpio = nullptr;       // GPIO (in Cpu1); null: no CPU1
  // PIE of CPU1 (0) / CPU2 (1): where an owned peripheral raises its interrupt. Set by each core.
  std::function<void(unsigned group, unsigned bit)> pie_raise[2];
  unsigned sci_owner(unsigned i) const { return (cpusel5 >> i) & 1; }   // 0 CPU1, 1 CPU2
  // ---- control peripherals (M6): DEVCFG CPUSEL0 (ePWM1-16), CPUSEL2 (eQEP1-3), CPUSEL11
  // (ADCA-D), CPUSEL12 (CMPSS1-8); bit = 1 -> CPU2 owns the unit (sysctl.h
  // SysCtl_selectCPUForPeripheral). The units live in Cpu1 (control).
  uint16_t cpusel0 = 0, cpusel2 = 0, cpusel11 = 0, cpusel12 = 0;
  dt::soc::c2000::ControlUnits* control = nullptr;
  unsigned control_owner(uint32_t addr) const {   // owner of the unit at a C28x word address
    if (addr >= 0x4000 && addr < 0x5000) return (cpusel0 >> ((addr - 0x4000) / 0x100)) & 1;
    if (addr >= 0x5100 && addr < 0x51C0) return (cpusel2 >> ((addr - 0x5100) / 0x40)) & 1;
    if (addr >= 0x5C80 && addr < 0x5D80) return (cpusel12 >> ((addr - 0x5C80) / 0x20)) & 1;
    if (addr >= 0x7400 && addr < 0x7600) return (cpusel11 >> ((addr - 0x7400) / 0x80)) & 1;
    if (addr >= 0x0B00 && addr < 0x0B80) return (cpusel11 >> ((addr - 0x0B00) / 0x20)) & 1;
    return 0;   // X-BARs: CPU1
  }
  // ---- I2C and SPI (M8): DEVCFG CPUSEL6 (SPIA-D in 3:0), CPUSEL7 (I2CA-B in 1:0); bit = 1 ->
  // CPU2 owns the module (sysctl.h SYSCTL_CPUSEL6_SPI, SYSCTL_CPUSEL7_I2C). The modules live in Cpu1.
  uint16_t cpusel6 = 0, cpusel7 = 0;
  dt::soc::c2000::Peripheral* spi[4] = {};
  dt::soc::c2000::Peripheral* i2c[2] = {};
  unsigned spi_owner(unsigned i) const { return (cpusel6 >> i) & 1; }
  unsigned i2c_owner(unsigned i) const { return (cpusel7 >> i) & 1; }
  // ---- EMIF1: both C28x CPUs see its registers, EMIF1CONFIG and the chip-select windows; the
  // CPU that grabbed it with EMIF1MSEL may write (emif/emif.hpp). The controller lives in Cpu1.
  emif::Emif* emif1 = nullptr;
  emif::EmifConfig* emif1_config = nullptr;
  // ---- external interrupts: the input X-BAR lives in Cpu1, each C28x CPU has its own XINT1-5
  // behind it (c2000::Xint). Line k (1-5) changed; set by each core.
  std::function<void(unsigned k, bool level)> xint_line[2];
  // GPxCSEL of a pin: 0 CPU1, 1 CPU1.CLA1, 2 CPU2, 3 CPU2.CLA1, 4 CM (f2838x gpio.h GPIO_CoreSelect)
  unsigned gpio_core(unsigned pin) const { return gpio ? gpio_csel(*gpio, pin) : 0; }

  // Owner of the GS block holding word address `a` (0 = CPU1, 1 = CPU2).
  unsigned gs_owner(uint32_t a) const {
    return (gs_msel >> ((a - shared_map::kGs0) / shared_map::kGsSize)) & 1;
  }
  // Device reset (XRS): registers to reset values; RAM contents stay (no RAM init on reset).
  void reset() { gs_msel = 0; ipc.reset(); cm_ipc.reset(); cpusel5 = 0; cpusel0 = cpusel2 = cpusel11 = cpusel12 = 0; cpusel6 = cpusel7 = 0; }
};

}  // namespace dt::soc::f28388d
