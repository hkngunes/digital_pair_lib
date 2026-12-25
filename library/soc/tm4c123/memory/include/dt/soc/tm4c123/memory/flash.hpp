// SPDX-License-Identifier: Apache-2.0
// TM4C123 flash array + flash memory controller + the non-volatile registers
// it commits (BOOTCFG, USER_REG0..3, FMPRE0..3, FMPPE0..3, RMCTL).
// Plain C++ (no SystemC): time comes in as seconds from the caller.
//
// Firmware-visible behaviour (TivaWare FlashProgram/FlashErase/FlashProtectSave,
// direct register code like Valvano's FlashProgram.c):
//  - FMA/FMD/FMC: write FMD, FMA, then FMC = key<<16 | WRITE/ERASE/MERASE/COMT.
//    Wrong key -> command ignored (event fmc_bad_key).
//  - FMC bits read 1 while the operation runs and clear when it completes;
//    completion sets FCRIS.PRIS. Poll FMC or use the flash interrupt.
//  - FMC2.WRBUF writes the FWBn words whose FWBVAL bits are set into the
//    32-word block selected by FMA (128-byte aligned).
//  - Program can only clear bits (flash AND). Asking for a 0->1 change sets
//    FCRIS.INVDRIS [TIH name "Invalid Data"]; the bit stays 0.
//  - Program/erase of a block whose FMPPE bit is 0 is refused, FCRIS.ARIS set.
//  - Erase = 1 KB block -> 0xFF. MERASE erases every unprotected block (A-5).
//  - Direct bus writes to the flash array are ignored without a bus fault (A-3, seen on the board).
#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <string>

#include "dt/obs/hub.hpp"
#include "dt/soc/tm4c123/memory/backing_store.hpp"
#include "dt/soc/tm4c123/memory/memory_map.hpp"
#include "dt/soc/tm4c123/memory/status.hpp"

namespace dt::soc::tm4c123::memory {

struct FlashConfig {
  double prog_word_s = 30e-6;     // A-6: datasheet Table 24-27 to be checked
  double erase_block_s = 12e-3;   // A-6
  double mass_erase_s = 16e-3;    // A-6
  double commit_s = 30e-6;        // A-6
  bool enforce_read_protect = false;  // A-8: data reads of FMPRE=0 blocks -> error
};

// Non-volatile register image (what COMT writes; survives power-off).
struct FlashNv {
  uint32_t bootcfg = nv::BOOTCFG_RESET;
  std::array<uint32_t, 4> user_reg{0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu};
  std::array<uint32_t, kFmpRegs> fmpre{0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu};
  std::array<uint32_t, kFmpRegs> fmppe{0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu};
  std::string serialize() const;            // "key=0x........" lines
  bool parse(const std::string& text);      // false on syntax error
};

class Flash {
 public:
  explicit Flash(const FlashConfig& cfg = {});

  // ---- array (code window 0x00000000) --------------------------------------
  BackingStore& store() { return store_; }
  uint8_t* data() { return store_.bytes().data(); }
  Status read_array(uint32_t off, uint8_t* dst, unsigned len, bool instruction, double now_s);
  // Debug/loader access, bypasses protection and timing.
  void peek(uint32_t off, uint8_t* dst, unsigned len) const;
  void poke(uint32_t off, const uint8_t* src, unsigned len, bool persist = true);
  // Loader helpers (like an external programmer): erase 1 KB blocks, program bytes.
  void program_erase_block(uint32_t off, bool persist = true);
  void program_erase_all(bool persist = true);

  // ---- controller registers (window 0x400FD000) ----------------------------
  Status reg_read(uint32_t off, uint32_t& v, double now_s, bool debug = false);
  Status reg_write(uint32_t off, uint32_t v, double now_s);

  // ---- system-control NV registers (offsets in the 0x400FE000 window) -------
  Status nv_read(uint32_t off, uint32_t& v) const;
  Status nv_write(uint32_t off, uint32_t v, double now_s);
  static bool is_nv_offset(uint32_t off);

  // ---- time / interrupts ----------------------------------------------------
  void advance(double now_s);            // completes a running operation if due
  double busy_until() const { return busy_until_; }
  bool running() const { return op_ != Op::None; }
  bool busy(double now_s) const { return op_ != Op::None && now_s < busy_until_; }
  bool irq() const { return (fcris_ & fcim_) != 0; }
  void set_eeprom_irq(bool level);       // EEPROM done (rising) -> FCRIS.ERIS latched (A-9)

  // ---- reset ---------------------------------------------------------------
  // Power-on / system reset: volatile registers to reset values, NV registers
  // reloaded from the committed image. rmctl_ba gives the Boot Alias value.
  void reset(bool rmctl_ba);
  FlashNv& nv() { return nv_; }          // committed image (persisted by the owner)
  uint32_t active_key() const;           // key selected by BOOTCFG.KEY at reset
  uint32_t bootcfg() const { return bootcfg_; }
  bool boot_alias() const { return rmctl_ & nv::RMCTL_BA; }
  void set_boot_alias(bool on) { rmctl_ = on ? nv::RMCTL_BA : 0; }

  // ---- hooks ---------------------------------------------------------------
  std::function<void(uint32_t off, uint32_t len)> on_array_changed;  // DMI invalidation etc.
  std::function<void()> on_nv_committed;                             // persist FlashNv
  std::function<void()> on_irq_changed;
  dt::obs::Publisher& pub() { return pub_; }

 private:
  enum class Op { None, Write, Erase, MassErase, Commit, BufWrite };
  bool protected_for_program(uint32_t off) const;
  bool read_protected(uint32_t off) const;
  void start(Op op, double now_s);
  void finish(double now_s);
  void program_word(uint32_t off, uint32_t value, double now_s);
  void set_ris(uint32_t bits);
  void emit(double t, const char* type, std::map<std::string, std::string> d,
            dt::obs::Level l = dt::obs::Level::Info) const { pub_.emit(t, type, std::move(d), l); }

  FlashConfig cfg_;
  BackingStore store_;
  FlashNv nv_;
  // volatile registers
  uint32_t fma_ = 0, fmd_ = 0, fcris_ = 0, fcim_ = 0, fwbval_ = 0, rmctl_ = 0, bootcfg_ = 0;
  uint32_t key_ = fc::KEY_A442;
  std::array<uint32_t, kFlashWriteBufWords> fwb_{};
  std::array<uint32_t, 4> user_reg_{};
  std::array<uint32_t, kFmpRegs> fmpre_{}, fmppe_{};
  // running operation
  Op op_ = Op::None;
  double busy_until_ = 0.0;
  uint32_t op_fma_ = 0, op_fmd_ = 0, op_fwbval_ = 0;
  std::array<uint32_t, kFlashWriteBufWords> op_fwb_{};
  mutable dt::obs::Publisher pub_{"flash"};
};

std::string hex32(uint32_t v);

}  // namespace dt::soc::tm4c123::memory
