// SPDX-License-Identifier: Apache-2.0
#include "dt/soc/tm4c123/memory/eeprom.hpp"

#include <cstring>

#include "dt/soc/tm4c123/memory/flash.hpp"  // hex32

namespace dt::soc::tm4c123::memory {

Eeprom::Eeprom(const EepromConfig& cfg) : cfg_(cfg), store_(kEepromSize, 0xFF) { reset(); }

void Eeprom::reset() {
  block_ = offset_ = done_ = eeint_ = hide_ = 0;
  unlocked_.fill(0);
  unlock_count_ = pass_count_ = 0;
  working_ = false;
  busy_until_ = 0.0;
  set_irq(false);
}

uint32_t Eeprom::word(unsigned index) const {
  uint32_t v = 0;
  if (index < kEepromSize / 4) std::memcpy(&v, store_.bytes().data() + index * 4, 4);
  return v;
}

void Eeprom::set_word(unsigned index, uint32_t v, bool persist) {
  if (index >= kEepromSize / 4) return;
  std::memcpy(store_.bytes().data() + index * 4, &v, 4);
  if (persist) store_.write_through(index * 4, 4);
}

bool Eeprom::has_password(unsigned blk) const {
  const auto& p = nv_.pass[blk];
  return p[0] || p[1] || p[2];
}
bool Eeprom::locked(unsigned blk) const {
  if (blk != 0 && has_password(0) && !unlocked_[0]) return true;  // block 0 password covers all
  return has_password(blk) && !unlocked_[blk];
}
bool Eeprom::can_read(unsigned blk, bool privileged) const {
  if (hidden(blk)) return false;
  if ((nv_.prot[blk] & ee::EEPROT_ACC) && !privileged) return false;
  const uint32_t prot = nv_.prot[blk] & ee::EEPROT_PROT_M;
  if (locked(blk) && (prot == ee::EEPROT_RWPW || prot == ee::EEPROT_RONPW)) return false;
  return true;
}
bool Eeprom::can_write(unsigned blk, bool privileged) const {
  if (hidden(blk)) return false;
  if ((nv_.prot[blk] & ee::EEPROT_ACC) && !privileged) return false;
  if ((nv_.prot[blk] & ee::EEPROT_PROT_M) == ee::EEPROT_RONPW) return false;
  return !locked(blk);
}

void Eeprom::set_irq(bool on) {
  if (irq_ == on) return;
  irq_ = on;
  if (on_irq_changed) on_irq_changed();
}

void Eeprom::start(double now_s, double dur) {
  working_ = true;
  busy_until_ = now_s + dur;
  set_irq(false);
}

void Eeprom::advance(double now_s) {
  if (working_ && now_s >= busy_until_) {
    working_ = false;
    if (eeint_ & ee::EEINT_INT) set_irq(true);
  }
}

Status Eeprom::data_access(bool write, bool inc, uint32_t& v, double now_s, bool privileged, bool debug) {
  const unsigned idx = block_ * kEepromWordsPerBlock + offset_;
  if (!write) {
    if (!can_read(block_, privileged)) {
      v = 0;  // A-16
      if (!debug) pub_.emit(now_s, "eeprom_read_refused", {{"block", std::to_string(block_)}}, dt::obs::Level::Warn);
    } else {
      v = word(idx);
    }
    if (inc && !debug) offset_ = (offset_ + 1) & 0xF;
    return Status::Ok;
  }
  done_ &= ~(ee::EEDONE_NOPERM | ee::EEDONE_WRBUSY);
  if (working_) {
    done_ |= ee::EEDONE_WRBUSY;
    pub_.emit(now_s, "eeprom_write_busy", {{"block", std::to_string(block_)}}, dt::obs::Level::Warn);
  } else if (!can_write(block_, privileged)) {
    done_ |= ee::EEDONE_NOPERM;
    pub_.emit(now_s, "eeprom_write_refused", {{"block", std::to_string(block_)}}, dt::obs::Level::Warn);
  } else {
    set_word(idx, v);
    start(now_s, cfg_.write_word_s);
    pub_.emit(now_s, "eeprom_write", {{"block", std::to_string(block_)}, {"offset", std::to_string(offset_)},
                                      {"value", hex32(v)}});
  }
  if (inc) offset_ = (offset_ + 1) & 0xF;
  return Status::Ok;
}

Status Eeprom::reg_read(uint32_t off, uint32_t& v, double now_s, bool debug) {
  if (!debug) advance(now_s);
  switch (off) {
    case ee::EESIZE: v = ee::EESIZE_VALUE; return Status::Ok;
    case ee::EEBLOCK: v = block_; return Status::Ok;
    case ee::EEOFFSET: v = offset_; return Status::Ok;
    case ee::EERDWR: return data_access(false, false, v, now_s, true, debug);
    case ee::EERDWRINC: return data_access(false, true, v, now_s, true, debug);
    case ee::EEDONE:
      v = done_ | (working_ ? ee::EEDONE_WORKING : 0);
      return Status::Ok;
    case ee::EESUPP: v = 0; return Status::Ok;  // no retry needed in the model
    case ee::EEUNLOCK: v = locked(block_) ? 0 : 1; return Status::Ok;
    case ee::EEPROT: v = nv_.prot[block_]; return Status::Ok;
    case ee::EEPASS0: case ee::EEPASS1: case ee::EEPASS2:
      v = nv_.pass[block_][(off - ee::EEPASS0) / 4] ? 1 : 0;  // A-16: value itself is not readable
      return Status::Ok;
    case ee::EEINT: v = eeint_; return Status::Ok;
    case ee::EEHIDE: v = hide_; return Status::Ok;
    case ee::EEDBGME: v = 0; return Status::Ok;
    case ee::EEPROMPP: v = ee::EEPROMPP_2KB; return Status::Ok;
    default: return Status::AddressError;
  }
}

Status Eeprom::reg_write(uint32_t off, uint32_t v, double now_s, bool privileged) {
  advance(now_s);
  switch (off) {
    case ee::EEBLOCK:
      if (v >= kEepromBlocks) {
        pub_.emit(now_s, "eeprom_bad_block", {{"block", std::to_string(v)}}, dt::obs::Level::Warn);
        return Status::Ok;  // A-18: out-of-range block number ignored
      }
      block_ = v;
      unlock_count_ = pass_count_ = 0;
      return Status::Ok;
    case ee::EEOFFSET: offset_ = v & 0xF; return Status::Ok;
    case ee::EERDWR: return data_access(true, false, v, now_s, privileged, false);
    case ee::EERDWRINC: return data_access(true, true, v, now_s, privileged, false);
    case ee::EEUNLOCK: {
      if (v == 0xFFFFFFFFu) {  // TivaWare EEPROMBlockLock writes 0xFFFFFFFF (A-16)
        unlocked_[block_] = 0;
        unlock_count_ = 0;
        pub_.emit(now_s, "eeprom_lock", {{"block", std::to_string(block_)}}, dt::obs::Level::Debug);
        return Status::Ok;
      }
      if (unlock_count_ < 3) unlock_seq_[unlock_count_++] = v;
      const auto& p = nv_.pass[block_];
      const unsigned need = p[2] ? 3 : p[1] ? 2 : p[0] ? 1 : 0;
      if (need && unlock_count_ == need) {
        bool ok = true;
        for (unsigned i = 0; i < need; ++i) ok = ok && unlock_seq_[i] == p[i];
        unlocked_[block_] = ok ? 1 : 0;
        unlock_count_ = 0;
        pub_.emit(now_s, ok ? "eeprom_unlock" : "eeprom_unlock_failed", {{"block", std::to_string(block_)}},
                  ok ? dt::obs::Level::Debug : dt::obs::Level::Warn);
      }
      return Status::Ok;
    }
    case ee::EEPROT:
      if (locked(block_)) {
        done_ |= ee::EEDONE_NOPERM;
        return Status::Ok;
      }
      nv_.prot[block_] = v & (ee::EEPROT_PROT_M | ee::EEPROT_ACC);
      if (on_nv_changed) on_nv_changed();
      return Status::Ok;
    case ee::EEPASS0: case ee::EEPASS1: case ee::EEPASS2: {
      const unsigned i = (off - ee::EEPASS0) / 4;
      if (locked(block_) || nv_.pass[block_][i] != 0) {  // A-16: set once, only while unlocked
        done_ |= ee::EEDONE_NOPERM;
        return Status::Ok;
      }
      nv_.pass[block_][i] = v;
      unlocked_[block_] = 1;  // the writer knows it; locks at next reset
      if (on_nv_changed) on_nv_changed();
      pub_.emit(now_s, "eeprom_password_set", {{"block", std::to_string(block_)}, {"word", std::to_string(i)}});
      return Status::Ok;
    }
    case ee::EEINT:
      eeint_ = v & ee::EEINT_INT;
      if (!eeint_) set_irq(false);
      return Status::Ok;
    case ee::EEHIDE:
      hide_ |= v & ~1u;  // block 0 cannot be hidden; cleared only by reset [TIH mask 0xFFFFFFFE]
      return Status::Ok;
    case ee::EEDBGME:
      if ((v >> 16) == ee::EEDBGME_KEY && (v & ee::EEDBGME_ME)) {
        std::memset(store_.bytes().data(), 0xFF, kEepromSize);
        store_.write_all();
        nv_ = EepromNv{};
        unlocked_.fill(0);
        if (on_nv_changed) on_nv_changed();
        start(now_s, cfg_.mass_erase_s);
        pub_.emit(now_s, "eeprom_mass_erase", {});
      }
      return Status::Ok;
    case ee::EESIZE: case ee::EEDONE: case ee::EESUPP: case ee::EEPROMPP:
      return Status::Ok;  // read-only (A-13)
    default:
      return Status::AddressError;
  }
}

}  // namespace dt::soc::tm4c123::memory
