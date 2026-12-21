// SPDX-License-Identifier: Apache-2.0
// TMS320F28388D, CM subsystem (Cortex-M4 without FPU), plain C++, no SystemC. Plan step M4.
//
// What is in it (C2000Ware f2838x driverlib_cm hw_memmap.h, hw_ints.h, 2838x_FLASH_lnk_cm.cmd):
//   core     library/cpu/cortex_m4f with fpu = false, 64 external interrupts (NUM_INTERRUPTS 80
//            vectors), 3 priority bits; clock CMCLK from CPU1's clock tree (AUXPLL, 125 MHz)
//   memory   boot ROM 0x00000000 (model), flash 0x00200000 (512 KB, flash folder), C1/C0 RAM
//            0x1FFFC000 (16 KB), S0-S3 + E0 RAM 0x20000000 (80 KB), message RAMs 0x20080000
//            (CPU1->CM, read only), 0x20082000 (CM->CPU1), 0x20084000/0x20086000 (CPU2<->CM,
//            plain RAM here: CPU2-CM IPC is outside the plan)
//   UART0    0x4000C000, the TM4C123 UART model (same register set, no UARTCC), clock CMCLK,
//            interrupt 18 (INT_UART0 = vector 34)
//   IPC      CPU1<->CM at 0x400FD000 (IpcCmView); CPU1->CM flags 0-7 drive interrupts 29-36
//            (INT_CPU1TOCMIPC0..7 = vectors 45-52) at the flag level [A-CMI1]
//   other peripheral windows of hw_memmap.h keep what is written (unmodelled_peripheral once)
//
// Boot (C2000Ware device.c Device_bootCM): CPU1 writes CPU1TOCMIPCBOOTMODE (BOOT_KEY 0x5A in
// 31:24), sets IPC flag 0 and releases the CM through CMRESCTL. The boot ROM model then starts
// the core at the boot mode's entry point with SP = 0x20000800 (top of BOOT_RSVD) [A-CMB1..5].
//
//   dt::soc::f28388d::CmConfig cfg;  cfg.flash_dir = "kart/flash/cm";  cfg.shared = &shared;
//   dt::soc::f28388d::Cm cm(cfg);
//   cm.on_uart_tx = [](const dt::serial::SerialFrame& f) { putchar(f.data); };
//   cm.power_on();            // flash loaded, CM held in reset
//   cm.release();             // what CPU1's CMRESCTL write does (cpu1_cm wires it)
//   cm.run_for(1 * kPsPerMs);
#pragma once

#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <vector>

#include "dt/cpu/cortex_m4f/core.hpp"
#include "dt/obs/event.hpp"
#include "dt/serial/serial_frame.hpp"
#include "dt/soc/f28388d/ipc.hpp"
#include "dt/soc/f28388d/shared_c28x.hpp"
#include "dt/soc/tm4c123/uart/uart_core.hpp"

namespace dt::soc::f28388d {

namespace cm_map {
constexpr uint32_t kBootRom = 0x00000000, kBootRomSize = 0x10000;     // 64 KB [A-CMB5]
constexpr uint32_t kFlash = 0x00200000, kFlashSize = 0x80000;         // CMBANK0, 512 KB
constexpr uint32_t kCRam = 0x1FFFC000, kCRamSize = 0x4000;             // C1RAM, C0RAM
constexpr uint32_t kSRam = 0x20000000, kSRamSize = 0x14000;            // S0-S3, E0
constexpr uint32_t kBootSp = 0x20000800;                               // top of BOOT_RSVD
constexpr uint32_t kS0Entry = 0x20000800;                              // S0RAM_RESETISR
constexpr uint32_t kCpu1ToCm = 0x20080000, kCmToCpu1 = 0x20082000;     // 0x1000 bytes each
constexpr uint32_t kCpu2ToCm = 0x20084000, kCmToCpu2 = 0x20086000;
constexpr uint32_t kMsgBytes = 0x1000;
constexpr uint32_t kUart0 = 0x4000C000;
constexpr uint32_t kIpcCpu1 = 0x400FD000, kIpcCpu1Size = 0x80;
constexpr unsigned kNumIrq = 64;                                       // 80 vectors - 16
constexpr unsigned kIrqUart0 = 34 - 16;                                // INT_UART0
constexpr unsigned kIrqCpu1Ipc0 = 45 - 16;                             // INT_CPU1TOCMIPC0
// Flash sectors (2838x_FLASH_lnk_cm.cmd CMBANK0_SECTOR0..13): byte addresses
constexpr uint32_t kSector[14] = {0x200000, 0x204000, 0x208000, 0x20C000, 0x210000, 0x220000, 0x230000,
                                  0x240000, 0x250000, 0x260000, 0x270000, 0x274000, 0x278000, 0x27C000};
}  // namespace cm_map

struct CmConfig {
  // Flash folder: the firmware file in it (.out/.elf/.axf, .hex, .bin at 0x00200000, ...) is
  // programmed into the CM flash at power on. `firmware` overrides the folder search. Segments
  // in RAM are loaded like a debugger would (with an event). No persistence [A-CMF1].
  std::string flash_dir;
  std::string firmware;
  // "ipc": the boot ROM model waits for CPU1's boot mode (Device_bootCM). "debugger": when
  // released, start at the image entry point (like a debugger "Load Program").
  std::string boot = "ipc";
  uint32_t cpuid = 0x410FC241;     // Cortex-M4 r0p1 [A-CMC1]
  bool trace = false;              // "insn" event per instruction (slow)
  bool unmodelled_as_storage = true;   // false: unmodelled peripheral window -> bus error
  // Shared with CPU1 (message RAMs, IPC). Null: the CM makes its own (CM alone, tests).
  SharedC28x* shared = nullptr;
};

class Cm : public dt::cpu::cortex_m4f::MemoryPort {
 public:
  enum class State { Held, BootWait, Running, Stopped };

  explicit Cm(CmConfig cfg = {});
  ~Cm() override;
  Cm(const Cm&) = delete;
  Cm& operator=(const Cm&) = delete;

  // Power on: firmware from the flash folder into flash (RAM segments into RAM), registers to
  // reset values, CM held in reset. Returns false (err set) when no firmware could be loaded;
  // the CM still works (erased flash).
  bool power_on(std::string* err = nullptr);
  // Load an image file without the flash folder (tests/tools).
  bool load_file(const std::string& path, std::string* err = nullptr);
  // Load raw bytes at an address (flash or RAM), for tests.
  bool load_bytes(uint32_t addr, const std::vector<uint8_t>& bytes);

  // Reset control from CPU1 (CMRESCTL): hold() puts the CM into reset, release() takes it out
  // through the boot ROM model. device_reset(): XRS of the device (peripherals, IPC view).
  void hold();
  void release();
  void device_reset();
  State state() const { return state_; }
  bool running() const { return state_ == State::Running; }
  bool stopped() const { return state_ == State::Stopped; }
  const std::string& boot_kind() const { return boot_kind_; }
  // Boot ROM model: check CPU1's boot mode again (called every slice while waiting).
  bool poll_boot();

  // Clock: CMCLK (CPU1's clock tree; 10 MHz until CPU1 sets it).
  void set_clock_hz(double hz);
  double clock_hz() const { return hz_; }

  // Time: run `ps` picoseconds (Held / BootWait / Stopped: time passes, UART still shifts).
  uint64_t run_for(uint64_t ps);
  void skip_to(uint64_t ps);
  uint64_t now_ps() const { return now_; }

  // UART0 line side.
  std::function<void(const dt::serial::SerialFrame&)> on_uart_tx;   // character sent (at its end)
  void uart_receive(const dt::serial::SerialFrame& f);              // character arrives (at its end)
  // A character with the UART's current format and baud rate (tests, consoles).
  void uart_receive_char(uint8_t c);
  dt::soc::tm4c123::uart::Core& uart() { return *uart_; }

  // Debug / tests: the core and memory through the CM's view (no side effects on peripherals).
  dt::cpu::cortex_m4f::Core& core() { return *core_; }
  bool peek32(uint32_t addr, uint32_t& v);
  bool poke32(uint32_t addr, uint32_t v);
  uint32_t peek32(uint32_t addr) { uint32_t v = 0; peek32(addr, v); return v; }
  IpcCmView& ipc() { return *ipc_view_; }
  SharedC28x& shared() { return *sh_; }
  const CmConfig& config() const { return cfg_; }
  std::string symbol_at(uint32_t addr) const;          // "main+0x1a" when the ELF has symbols
  bool symbol_addr(const std::string& name, uint32_t& addr) const;

  // Events: source "f28388d_cm" (subsystem), "f28388d_cm_m4" (core), "f28388d_cm_uart0".
  void set_event_sink(dt::obs::EventSink s);

  // ---- MemoryPort (core side)
  bool read(uint32_t addr, unsigned size, uint32_t& value, const dt::cpu::cortex_m4f::MemAttrs& a) override;
  bool write(uint32_t addr, unsigned size, uint32_t value, const dt::cpu::cortex_m4f::MemAttrs& a) override;
  uint8_t* direct(uint32_t addr, bool for_write, uint32_t& start, uint32_t& end) override;

 private:
  struct Region {
    std::string name;
    uint32_t base = 0, size = 0;
    uint8_t* mem = nullptr;     // byte memory (own or shared)
    bool writable = true;       // CPU writes (false: ignored, reported once)
  };
  struct Storage {              // unmodelled peripheral window: keeps what is written
    std::string name;
    uint32_t base = 0, size = 0;
    std::map<uint32_t, uint32_t> regs;   // 32-bit words by offset
    bool reported = false;
  };

  void build_map();
  void init_rom();
  void reset_regs();            // peripherals and IPC view to reset values
  void start_core(uint32_t entry, const std::string& why);
  bool decode_boot(uint32_t& entry);
  void update_ipc_irqs();
  uint64_t cur_ps() const;      // CM time inside a run (core cycles since the slice start)
  void uart_advance(uint64_t t);
  void emit(const std::string& type, std::map<std::string, std::string> data);
  Region* find(uint32_t addr, unsigned size);
  Storage* find_storage(uint32_t addr);
  bool periph_read(uint32_t addr, unsigned size, uint32_t& v, bool debug);
  bool periph_write(uint32_t addr, unsigned size, uint32_t v, bool debug);
  static std::string hex32(uint32_t v);

  CmConfig cfg_;
  std::unique_ptr<SharedC28x> own_shared_;
  SharedC28x* sh_ = nullptr;
  std::vector<uint8_t> rom_, flash_, cram_, sram_, cpu2_to_cm_, cm_to_cpu2_;
  std::vector<Region> regions_;
  std::vector<Storage> storage_;
  std::unique_ptr<dt::cpu::cortex_m4f::Core> core_;
  std::unique_ptr<dt::soc::tm4c123::uart::Core> uart_;
  std::unique_ptr<IpcCmView> ipc_view_;
  State state_ = State::Held;
  std::string boot_kind_ = "held";
  double hz_ = 10e6;
  double cycle_ps_ = 1e5;
  uint64_t now_ = 0;
  // inside run_for: time and core cycle count at the start of the current core run
  uint64_t run_t0_ = 0, run_c0_ = 0;
  bool in_run_ = false;
  bool sysresetreq_ = false;
  uint32_t irq_lines_ = 0;      // IPC interrupt lines 0-7 as driven to the core
  std::set<std::string> reported_;
  dt::obs::EventSink sink_;
  // loaded image (symbols, entry)
  struct ImageInfo;
  std::unique_ptr<ImageInfo> image_;
};

}  // namespace dt::soc::f28388d
