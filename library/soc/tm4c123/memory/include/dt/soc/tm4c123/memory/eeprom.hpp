// SPDX-License-Identifier: Apache-2.0
// TM4C123 EEPROM module (2 KB = 32 blocks x 16 words), register level.
// Plain C++; the SystemC wrapper adds the clock gate and the shared flash IRQ.
//
// Firmware view (TivaWare EEPROMInit/Read/Program/BlockProtect...):
//  - EEBLOCK selects a block, EEOFFSET a word in it. EERDWR reads/writes that
//    word; EERDWRINC does the same and then EEOFFSET = (EEOFFSET+1) & 0xF
//    (wraps inside the block; the block does not change) [A-14].
//  - A write starts a program operation: EEDONE.WORKING = 1 until it is done.
//    A write while WORKING is dropped and EEDONE.WRBUSY is set [A-15].
//  - When an operation finishes and EEINT.INT = 1 the EEPROM interrupt level is
//    raised (shared flash vector, FCRIS.ERIS) [A-9].
//  - Protection: EEPROT per block (PROT 0/1/2, ACC), password EEPASS0..2 per
//    block, EEUNLOCK to unlock, block 0 password locks the whole EEPROM. A
//    refused write sets EEDONE.NOPERM [A-16]. EEHIDE hides blocks 1..31 until reset.
//  - EEDBGME = 0xE37B0001 mass-erases everything (data, passwords, protection) [A-7].
//  - Writes are any value (the module hides the internal flash erase).
#pragma once

#include <array>
#include <cstdint>
#include <functional>

#include "dt/obs/hub.hpp"
#include "dt/soc/tm4c123/memory/backing_store.hpp"
#include "dt/soc/tm4c123/memory/memory_map.hpp"
#include "dt/soc/tm4c123/memory/status.hpp"

namespace dt::soc::tm4c123::memory {

struct EepromConfig {
  double write_word_s = 50e-6;   // A-17: datasheet Table 24-28 to be checked
  double mass_erase_s = 10e-3;   // A-17
};

// Non-volatile protection image (persisted together with the data).
struct EepromNv {
  std::array<uint32_t, kEepromBlocks> prot{};          // EEPROT per block
  std::array<std::array<uint32_t, 3>, kEepromBlocks> pass{};  // EEPASS0..2 per block, 0 = none (A-16)
};

class Eeprom {
 public:
  explicit Eeprom(const EepromConfig& cfg = {});

  BackingStore& store() { return store_; }
  EepromNv& nv() { return nv_; }
  uint32_t word(unsigned index) const;          // debug view, index 0..511
  void set_word(unsigned index, uint32_t v, bool persist = true);  // test hook

  Status reg_read(uint32_t off, uint32_t& v, double now_s, bool debug = false);
  Status reg_write(uint32_t off, uint32_t v, double now_s, bool privileged = true);

  void advance(double now_s);
  double busy_until() const { return busy_until_; }
  bool working() const { return working_; }
  bool irq() const { return irq_; }
  void reset();                                  // module reset (SREEPROM) / power-on

  std::function<void()> on_irq_changed;
  std::function<void()> on_nv_changed;           // protection / password changed
  dt::obs::Publisher& pub() { return pub_; }

 private:
  bool has_password(unsigned blk) const;
  bool locked(unsigned blk) const;
  bool can_read(unsigned blk, bool privileged) const;
  bool can_write(unsigned blk, bool privileged) const;
  bool hidden(unsigned blk) const { return blk != 0 && (hide_ >> blk) & 1u; }
  void start(double now_s, double dur);
  void set_irq(bool on);
  Status data_access(bool write, bool inc, uint32_t& v, double now_s, bool privileged, bool debug);

  EepromConfig cfg_;
  BackingStore store_;
  EepromNv nv_;
  uint32_t block_ = 0, offset_ = 0, done_ = 0, eeint_ = 0, hide_ = 0;
  std::array<uint32_t, kEepromBlocks> unlocked_{};  // 1 = unlocked since reset
  std::array<uint32_t, 3> unlock_seq_{};
  unsigned unlock_count_ = 0;
  std::array<uint32_t, 3> pass_seq_{};
  unsigned pass_count_ = 0;
  bool working_ = false, irq_ = false;
  double busy_until_ = 0.0;
  mutable dt::obs::Publisher pub_{"eeprom"};
};

}  // namespace dt::soc::tm4c123::memory
