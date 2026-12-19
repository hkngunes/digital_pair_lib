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
#pragma once

#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <vector>

#include "dt/cpu/c28x/core.hpp"
#include "dt/obs/event.hpp"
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
struct FlashSector { char name; uint32_t addr; uint32_t size; };
const std::vector<FlashSector>& flash_sectors();

struct DeviceConfig {
  // Flash folder: the firmware file in it (.out/.elf, .hex, .txt, .s19/.mot, .bin) is
  // programmed into flash at power on. `firmware` overrides the folder search.
  std::string flash_dir;
  std::string firmware;
  // Keep the flash contents between runs in <flash_dir>/.dt_state/ (or state_dir).
  // The saved flash is used again only while the firmware file is unchanged.
  bool persist_flash = true;
  std::string state_dir;
  HexOptions hex;
  // Boot: "pins" = boot pins below (GPIO72, GPIO84 = 1,1 -> Get mode -> flash 0x080000),
  // "flash" = always flash, "debugger" = load every section (RAM too) and start at the
  // image entry point like a debugger "Load Program".
  std::string boot = "pins";
  bool gpio72 = true, gpio84 = true;
  uint32_t flash_entry = 0x080000;
  double xtal_hz = 10e6;            // LAUNCHXL-F28379D: 10 MHz crystal
  bool fpu32 = true;
  bool trace = false;               // "insn" event per instruction (slow)
  bool unmodelled_as_storage = true;   // false: unmodelled peripheral frame -> bus error
  bool stop_on_estop = true;        // ESTOP0/1 stop the run (like a debugger breakpoint)
};

// Simple storage frame for peripherals that are not modelled yet.
class StorageFrame : public Peripheral {
 public:
  StorageFrame(std::string name, uint32_t words) : name_(std::move(name)), mem_(words, 0) {}
  const char* kind() const override { return name_.c_str(); }
  uint16_t read(uint32_t off, const BusCtx&) override { return off < mem_.size() ? mem_[off] : 0; }
  void write(uint32_t off, uint16_t v, const BusCtx&) override { if (off < mem_.size()) mem_[off] = v; }
  void reset() override { std::fill(mem_.begin(), mem_.end(), 0); for (auto& [o, v] : resets_) mem_[o] = v; }
  void set_reset(uint32_t off, uint16_t v) { resets_[off] = v; if (off < mem_.size()) mem_[off] = v; }
  std::vector<uint16_t>& mem() { return mem_; }
  bool reported = false;
 private:
  std::string name_;
  std::vector<uint16_t> mem_;
  std::map<uint32_t, uint16_t> resets_;
};

// GPIO: control frame (0x7C00, storage: mux/dir/pull-ups) and data frame (0x7F00):
// per port (A..F, 8 words apart) DAT, SET, CLEAR, TOGGLE (32-bit each).
class Gpio {
 public:
  Gpio();
  void reset();
  uint16_t ctrl_read(uint32_t off) const { return off < ctrl_.size() ? ctrl_[off] : 0; }
  void ctrl_write(uint32_t off, uint16_t v) { if (off < ctrl_.size()) ctrl_[off] = v; }
  uint16_t data_read(uint32_t off) const;
  void data_write(uint32_t off, uint16_t v);
  bool output_enabled(unsigned pin) const;
  bool level(unsigned pin) const;           // what the pin reads (output latch or input)
  void set_input(unsigned pin, bool level);  // board side
  std::function<void(unsigned pin, bool level)> on_output;
  static constexpr unsigned kPins = 169;
 private:
  uint32_t dir(unsigned port) const;
  void update_latch(unsigned port, uint32_t nv);
  std::vector<uint16_t> ctrl_;
  uint32_t latch_[6] = {}, input_[6] = {};
};

class Device : public dt::cpu::c28x::MemoryPort {
 public:
  explicit Device(DeviceConfig cfg = {});
  ~Device() override;

  // Power on: find + load the firmware (or the saved flash), then reset.
  bool power_on(std::string* err = nullptr);
  // XRSn reset (also used by the watchdog): peripherals to reset values, boot ROM model.
  void reset(const std::string& cause = "XRS");
  // Load an image without the flash folder (tests/tools). Flash chunks are programmed,
  // RAM chunks are loaded only when `boot == "debugger"` (the device itself never loads RAM).
  bool load_image(const Image& img, std::string* err = nullptr);

  // Run `ps` picoseconds of device time. Returns early when the CPU stopped (ESTOP with
  // stop_on_estop, bus error, halt). Returns the time actually run.
  uint64_t run_for(uint64_t ps);
  // Run until pred() is true (checked after every instruction) or max_ps elapsed.
  bool run_until(const std::function<bool()>& pred, uint64_t max_ps);
  uint64_t now_ps() const { return now_; }
  double now_s() const { return double(now_) / double(kPsPerS); }
  bool stopped() const;

  // Components
  dt::cpu::c28x::Core& cpu() { return *cpu_; }
  Pie& pie() { return pie_; }
  Sci& sci(unsigned i) { return *sci_[i]; }                // 0..3 = A..D
  CpuTimer& timer(unsigned i) { return *timer_[i]; }
  ClockCfg& clocks() { return clk_; }
  CpuSys& cpusys() { return cpusys_; }
  Watchdog& watchdog() { return wd_; }
  Gpio& gpio() { return gpio_; }
  const Image& image() const { return image_; }
  bool has_image() const { return has_image_; }
  const std::string& firmware_path() const { return firmware_path_; }
  const DeviceConfig& config() const { return cfg_; }

  // Side-effect free memory access (debugger view).
  uint16_t peek(uint32_t waddr);
  void poke(uint32_t waddr, uint16_t v);   // RAM and flash array (no programming rules)
  uint32_t peek32(uint32_t waddr) { return peek(waddr) | (uint32_t(peek(waddr + 1)) << 16); }

  // Flash array (bank 0). Programming follows NOR rules: bits only go 1 -> 0.
  void flash_program(uint32_t waddr, const uint16_t* words, size_t n);
  bool flash_erase_sector(uint32_t waddr);
  void flash_erase_all();
  const std::vector<uint16_t>& flash() const { return flash_; }
  bool save_flash_state(std::string* err = nullptr);

  // External connections.
  std::function<void(unsigned sci, const SciFrame&)> on_sci_tx;   // character sent on SCI A..D
  void sci_receive(unsigned sci, const SciFrame& f);
  // EMIF hooks (word address, as the EMIF16 bridge expects). Return false = no device
  // responds (bus error). Unset hook -> reads 0xFFFF, writes ignored, event once.
  using ExtMem = std::function<bool(uint32_t waddr, uint16_t& v, bool write)>;
  ExtMem emif1, emif2;
  void set_event_sink(dt::obs::EventSink s);

  // MemoryPort (CPU side)
  bool read16(uint32_t waddr, uint16_t& value, dt::cpu::c28x::Access a) override;
  bool write16(uint32_t waddr, uint16_t value, dt::cpu::c28x::Access a) override;
  bool read32(uint32_t waddr, uint32_t& value, dt::cpu::c28x::Access a) override;

 private:
  struct Frame {
    uint32_t base = 0, size = 0;
    Peripheral* p = nullptr;
    int special = 0;   // 0 = Peripheral, 1 = PIE vectors, 2 = GPIO ctrl, 3 = GPIO data
  };
  void build_map();
  void add_frame(uint32_t base, uint32_t size, Peripheral* p, int special = 0);
  Frame* find_frame(uint32_t a);
  uint16_t* ram_ptr(uint32_t a);
  bool periph_read(Frame& f, uint32_t a, uint16_t& v, bool debug, bool eallow);
  bool periph_write(Frame& f, uint32_t a, uint16_t v, bool eallow);
  void sync();                      // bring peripherals up to now_
  void schedule();                  // recompute next_evt_
  void update_clocks();
  void boot_rom();
  void init_rom_otp();
  bool pick_firmware(std::string& path, std::string& err) const;
  std::string state_path(const char* leaf) const;
  void emit(const std::string& type, std::map<std::string, std::string> data);
  void protected_write(const std::string& reg);

  DeviceConfig cfg_;
  std::unique_ptr<dt::cpu::c28x::Core> cpu_;
  dt::obs::EventSink sink_;
  // memories
  std::vector<uint16_t> ram_low_;     // 0x0000..0x07FF (M0, M1)
  std::vector<uint16_t> ram_cla_;     // 0x1480..0x157F
  std::vector<uint16_t> ram_lsd_;     // 0x8000..0xBFFF (LS0-5, D0, D1)
  std::vector<uint16_t> ram_gs_;      // 0xC000..0x1BFFF
  std::vector<uint16_t> ram_ipc_;     // 0x3F800..0x3FFFF
  std::vector<uint16_t> flash_, otp_, dcsm_otp_, rom_;
  // peripherals
  ClockCfg clk_;
  CpuSys cpusys_;
  Pie pie_;
  std::unique_ptr<CpuTimer> timer_[3];
  std::unique_ptr<Sci> sci_[4];
  Watchdog wd_;
  Gpio gpio_;
  std::vector<std::unique_ptr<StorageFrame>> storage_;
  StorageFrame* memcfg_ = nullptr;
  StorageFrame* ipc_ = nullptr;
  std::map<uint32_t, Frame> frames_;   // key = base
  std::vector<Peripheral*> timed_;
  // time
  uint64_t now_ = 0, periph_now_ = 0, next_evt_ = 0;
  double cycle_ps_ = 100000.0;
  bool pending_reset_ = false;
  std::string pending_reset_cause_;
  // image / flash folder
  Image image_;
  bool has_image_ = false;
  std::string firmware_path_;
  uint64_t firmware_hash_ = 0;
  bool flash_dirty_ = false;
  std::set<std::string> reported_;
  uint16_t pump_low_ = 0;
};

}  // namespace dt::soc::f28379d
