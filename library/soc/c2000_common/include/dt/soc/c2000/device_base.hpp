// SPDX-License-Identifier: Apache-2.0
// Shared frame of a C2000 C28x CPU subsystem model (plain C++, no SystemC). A device
// model (F28379D CPU1, later F28388D CPU1/CPU2) derives from DeviceBase and fills in:
//   - its memory map: RAM blocks, ROM/OTP blocks, one flash bank (add_ram/add_rom, DeviceInfo)
//   - its peripheral frames (add_frame/add_storage) and the peripherals that need time
//     (add_timed)
//   - reset_hw(): its peripherals back to reset values
//   - optional hooks: boot pins, storage-frame side effects, clock updates after writes
// DeviceBase owns the C28x core, the CPU bus (MemoryPort), the frame table, the flash
// folder (firmware pick + load, persistent flash in <flash_dir>/.dt_state/), the boot ROM
// frame (mode -> entry point, C28x object mode) and the time loop (CPU steps, peripherals
// advanced to the CPU's time, IDLE skipping, pending resets).
//
// Addresses are C28x WORD addresses (16-bit words). Unmodelled peripheral frames
// (StorageFrame) keep what is written and are reported once each as
// "unmodelled_peripheral" events, so start-up code that only configures them keeps running.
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
#include "dt/soc/c2000/loader.hpp"
#include "dt/soc/c2000/peripherals.hpp"

namespace dt::soc::c2000 {

struct FlashSector { char name; uint32_t addr; uint32_t size; };

// Settings every C2000 device model has (a device's own config derives from this).
struct CommonConfig {
  // Flash folder: the firmware file in it (.out/.elf, .hex, .txt, .s19/.mot, .bin) is
  // programmed into flash at power on. `firmware` overrides the folder search.
  std::string flash_dir;
  std::string firmware;
  // Keep the flash contents between runs in <flash_dir>/.dt_state/ (or state_dir).
  // The saved flash is used again only while the firmware file is unchanged.
  bool persist_flash = true;
  std::string state_dir;
  HexOptions hex;
  // Boot: "pins" = the device's boot pins decide (DeviceBase::boot_mode_from_pins),
  // "flash" = always flash, "debugger" = load every section (RAM too) and start at the
  // image entry point like a debugger "Load Program".
  std::string boot = "pins";
  uint32_t flash_entry = 0x080000;
  bool fpu32 = true;
  bool fpu64 = false;                  // FPU64 double-precision instructions (F2838x)
  bool trace = false;                  // "insn" event per instruction (slow)
  bool unmodelled_as_storage = true;   // false: unmodelled peripheral frame -> bus error
  bool stop_on_estop = true;           // ESTOP0/1 stop the run (like a debugger breakpoint)
};

// What differs between devices in the shared code: names and the flash bank.
struct DeviceInfo {
  std::string event_source;     // obs::Event source, e.g. "f28379d"
  std::string state_name;       // flash state file stem in .dt_state, e.g. "f28379d_cpu1_flash"
  std::string state_format;     // first line of the .meta file, e.g. "dt-f28379d-flash-1"
  uint32_t flash_base = 0x080000, flash_size = 0x040000;   // words
  std::vector<FlashSector> sectors;
  uint32_t default_isr = 0;     // boot ROM model: default ISR / wait loop address
};

class DeviceBase : public dt::cpu::c28x::MemoryPort {
 public:
  DeviceBase(const CommonConfig& cfg, DeviceInfo info);
  ~DeviceBase() override;
  DeviceBase(const DeviceBase&) = delete;
  DeviceBase& operator=(const DeviceBase&) = delete;

  // Power on: find + load the firmware (or the saved flash), then reset.
  bool power_on(std::string* err = nullptr);
  // XRSn reset (also used by the watchdog): peripherals to reset values, boot ROM model.
  void reset(const std::string& cause = "XRS");
  // Load an image without the flash folder (tests/tools). Flash chunks are programmed,
  // RAM chunks are loaded only when `boot == "debugger"` (the device itself never loads RAM).
  bool load_image(const Image& img, std::string* err = nullptr);

  // Run `ps` picoseconds of device time. Returns early when the CPU stopped (ESTOP with
  // stop_on_estop, bus error, halt) or the debugger halted it (cpu().debug_*: request, breakpoint,
  // step done), exactly at that instruction. Returns the time actually run.
  uint64_t run_for(uint64_t ps);
  // Run until pred() is true (checked after every instruction) or max_ps elapsed.
  bool run_until(const std::function<bool()>& pred, uint64_t max_ps);
  uint64_t now_ps() const { return now_; }
  double now_s() const { return double(now_) / double(kPsPerS); }
  bool stopped() const;   // the CPU does not run: stopped, or halted by the debugger
  // End the current run_for after the instruction being executed (called from a bus access of that
  // instruction), e.g. when the board has to react before the next one.
  void request_break() { break_req_ = true; next_evt_ = 0; }
  // Let time pass to `ps` without running the CPU (e.g. a second CPU held in reset by another
  // one): peripherals advance, the CPU does nothing. No effect when ps <= now.
  void skip_to(uint64_t ps);

  dt::cpu::c28x::Core& cpu() { return *cpu_; }
  const Image& image() const { return image_; }
  bool has_image() const { return has_image_; }
  const std::string& firmware_path() const { return firmware_path_; }
  const CommonConfig& common_config() const { return ccfg_; }
  const DeviceInfo& info() const { return info_; }

  // Side-effect free memory access (debugger view).
  uint16_t peek(uint32_t waddr);
  void poke(uint32_t waddr, uint16_t v);   // RAM, ROM/OTP and flash array (no programming rules)
  uint32_t peek32(uint32_t waddr) { return peek(waddr) | (uint32_t(peek(waddr + 1)) << 16); }

  // Flash array. Programming follows NOR rules: bits only go 1 -> 0.
  void flash_program(uint32_t waddr, const uint16_t* words, size_t n);
  bool flash_erase_sector(uint32_t waddr);
  void flash_erase_all();
  const std::vector<uint16_t>& flash() const { return flash_; }
  bool save_flash_state(std::string* err = nullptr);

  // External memory hook (word address). Return false = no device responds (bus error).
  using ExtMem = std::function<bool(uint32_t waddr, uint16_t& v, bool write)>;
  // External bus with the kind of the access and its time (an EMIF controller model). `stall_ps`:
  // how long the CPU waits for the bus cycle (added to the device time after the instruction).
  // A debug access must have no side effects. Return false = bus error.
  struct ExtAccess { bool write = false, fetch = false, debug = false; };
  using ExtBus = std::function<bool(uint32_t waddr, uint16_t& v, const ExtAccess& a, uint64_t& stall_ps)>;
  void set_event_sink(dt::obs::EventSink s);

  // MemoryPort (CPU side)
  bool read16(uint32_t waddr, uint16_t& value, dt::cpu::c28x::Access a) override;
  bool write16(uint32_t waddr, uint16_t value, dt::cpu::c28x::Access a) override;
  bool read32(uint32_t waddr, uint32_t& value, dt::cpu::c28x::Access a) override;

 protected:
  struct Frame {
    uint32_t base = 0, size = 0;
    Peripheral* p = nullptr;
    // false: plain data frame (PIE vectors, GPIO): no storage hooks, no clock update and
    // no rescheduling after a write.
    bool notify = true;
  };
  struct MemRegion {
    std::string name;
    uint32_t base = 0, size = 0;
    bool rom = false;            // CPU writes have no effect
    bool debug_write = true;     // poke() may change it
    std::vector<uint16_t> data;
    uint16_t* ext = nullptr;              // shared RAM: memory owned by someone else
    std::function<bool(uint32_t)> writable;   // shared RAM: may this CPU write the word?
    bool contains(uint32_t a) const { return a >= base && a < base + size; }
    uint16_t* at(uint32_t a) { return (ext ? ext : data.data()) + (a - base); }
  };

  // ---- building the device (derived constructor)
  std::vector<uint16_t>& add_ram(std::string name, uint32_t base, uint32_t size);
  std::vector<uint16_t>& add_rom(std::string name, uint32_t base, uint32_t size, bool debug_write = true);
  // RAM that another object owns (shared between CPUs, e.g. GS RAM, message RAMs). `mem` must
  // stay valid for the device's lifetime. CPU writes go through `writable` (null = always):
  // a refused write has no effect and is reported once per region ("ram_write_denied").
  // Debugger access (peek/poke, debugger load) is not checked.
  void add_shared_ram(std::string name, uint32_t base, uint32_t size, uint16_t* mem,
                      std::function<bool(uint32_t waddr)> writable = nullptr);
  void add_frame(uint32_t base, uint32_t size, Peripheral* p, bool notify = true);
  StorageFrame* add_storage(uint32_t base, uint32_t size, const char* name);
  void add_ext_window(uint32_t lo, uint32_t hi, ExtMem* hook, const char* name);
  void add_ext_bus(uint32_t lo, uint32_t hi, ExtBus bus, const char* name);
  // Device time at which an external bus cycle of the running instruction starts (earlier
  // cycles of the same instruction included).
  uint64_t bus_now_ps() const { return now_ + stall_; }
  void add_timed(Peripheral* p) { timed_.push_back(p); }
  void set_vector_pie(Pie* p) { vector_pie_ = p; }   // ENPIE: CPU vectors come from this PIE

  // ---- device hooks
  virtual void reset_hw() = 0;   // peripherals to reset values, clocks recomputed
  // Boot mode for boot = "pins": "flash", "debugger", or anything else (reported as not
  // modelled; the CPU waits at DeviceInfo::default_isr).
  virtual std::string boot_mode_from_pins() const { return "flash"; }
  // Entry point for a boot mode other than "flash"/"debugger" (boot = "pins"). true = the
  // device handles the mode (entry set, side effects such as a copy done), no
  // "boot_mode_not_modelled" event. Default: not handled.
  virtual bool boot_entry(const std::string& /*mode*/, uint32_t& /*entry*/) { return false; }
  // Side effects of a CPU write to a storage frame. true = handled (nothing else happens).
  virtual bool storage_write_hook(StorageFrame&, uint32_t /*off*/, uint16_t /*v*/, bool /*eallow*/) { return false; }
  // Called after a CPU write to a (notify) frame, before rescheduling.
  virtual void after_periph_write(Peripheral*) {}

  // ---- helpers for derived devices
  uint16_t* ram_ptr(uint32_t a);
  void request_reset(const std::string& cause) { pending_reset_ = true; pending_reset_cause_ = cause; }
  void sync();                      // bring peripherals up to now_
  void schedule();                  // recompute next_evt_
  void emit(const std::string& type, std::map<std::string, std::string> data);
  void protected_write(const std::string& reg);   // EALLOW violation (reported once per register)
  bool report_once(const std::string& key) { return reported_.insert(key).second; }
  static std::string hex32(uint32_t v);

  double cycle_ps_ = 100000.0;      // CPU clock period (SYSCLK), set by the device

 private:
  bool cpu_stopped() const;         // stopped() without the debugger
  template <bool kDebug> uint64_t run_loop(uint64_t ps);
  uint64_t run_debug(uint64_t ps);  // run_for while the debugger is in use
  struct ExtWindow { uint32_t lo, hi; ExtMem* hook; const char* name; ExtBus bus; };
  bool ext_bus_access(ExtWindow& w, uint32_t a, uint16_t& v, const ExtAccess& x);
  Frame* find_frame(uint32_t a);
  bool in_flash(uint32_t a) const { return a >= info_.flash_base && a < info_.flash_base + info_.flash_size; }
  bool periph_read(Frame& f, uint32_t a, uint16_t& v, bool debug, bool eallow);
  bool periph_write(Frame& f, uint32_t a, uint16_t v, bool eallow);
  void boot_rom();
  bool pick_firmware(std::string& path, std::string& err) const;
  std::string state_path(const std::string& leaf) const;

  CommonConfig ccfg_;
  DeviceInfo info_;
  std::unique_ptr<dt::cpu::c28x::Core> cpu_;
  dt::obs::EventSink sink_;
  std::vector<std::unique_ptr<MemRegion>> rams_, roms_;
  std::vector<uint16_t> flash_;
  std::vector<std::unique_ptr<StorageFrame>> storage_;
  std::map<uint32_t, Frame> frames_;   // key = base
  std::vector<ExtWindow> ext_;
  std::vector<Peripheral*> timed_;
  Pie* vector_pie_ = nullptr;
  // time
  uint64_t now_ = 0, periph_now_ = 0, next_evt_ = 0;
  uint64_t stall_ = 0;   // external bus time of the instruction being executed
  bool break_req_ = false;   // request_break
  bool pending_reset_ = false;
  std::string pending_reset_cause_;
  // image / flash folder
  Image image_;
  bool has_image_ = false;
  std::string firmware_path_;
  uint64_t firmware_hash_ = 0;
  bool flash_dirty_ = false;
  std::set<std::string> reported_;
};

}  // namespace dt::soc::c2000
