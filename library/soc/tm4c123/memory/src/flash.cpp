// SPDX-License-Identifier: Apache-2.0
#include "dt/soc/tm4c123/memory/flash.hpp"

#include <bitset>
#include <cstdio>
#include <cstring>
#include <sstream>

namespace dt::soc::tm4c123::memory {

std::string hex32(uint32_t v) {
  char b[16];
  std::snprintf(b, sizeof b, "0x%08X", v);
  return b;
}

// ------------------------------------------------------------- FlashNv ----
std::string FlashNv::serialize() const {
  std::ostringstream o;
  o << "# TM4C123 non-volatile flash registers (written by the memory model)\n";
  o << "bootcfg=" << hex32(bootcfg) << "\n";
  for (unsigned i = 0; i < 4; ++i) o << "user_reg" << i << "=" << hex32(user_reg[i]) << "\n";
  for (unsigned i = 0; i < kFmpRegs; ++i) o << "fmpre" << i << "=" << hex32(fmpre[i]) << "\n";
  for (unsigned i = 0; i < kFmpRegs; ++i) o << "fmppe" << i << "=" << hex32(fmppe[i]) << "\n";
  return o.str();
}

bool FlashNv::parse(const std::string& text) {
  std::istringstream in(text);
  std::string line;
  while (std::getline(in, line)) {
    if (line.empty() || line[0] == '#') continue;
    const auto eq = line.find('=');
    if (eq == std::string::npos) return false;
    const std::string k = line.substr(0, eq);
    uint32_t v = 0;
    try { v = static_cast<uint32_t>(std::stoul(line.substr(eq + 1), nullptr, 0)); }
    catch (...) { return false; }
    auto idx = [&](const char* p) -> int {
      const std::size_t n = std::strlen(p);
      if (k.compare(0, n, p) != 0 || k.size() != n + 1) return -1;
      return k[n] - '0';
    };
    int i;
    if (k == "bootcfg") bootcfg = v;
    else if ((i = idx("user_reg")) >= 0 && i < 4) user_reg[i] = v;
    else if ((i = idx("fmpre")) >= 0 && i < static_cast<int>(kFmpRegs)) fmpre[i] = v;
    else if ((i = idx("fmppe")) >= 0 && i < static_cast<int>(kFmpRegs)) fmppe[i] = v;
    else return false;
  }
  return true;
}

// --------------------------------------------------------------- Flash ----
Flash::Flash(const FlashConfig& cfg) : cfg_(cfg), store_(kFlashSize, 0xFF) { reset(false); }

void Flash::reset(bool rmctl_ba) {
  op_ = Op::None;
  busy_until_ = 0.0;
  fma_ = fmd_ = fcris_ = fcim_ = fwbval_ = 0;
  fwb_.fill(0);
  bootcfg_ = nv_.bootcfg;
  key_ = (bootcfg_ & nv::BOOTCFG_KEY) ? fc::KEY_A442 : fc::KEY_71D5;
  user_reg_ = nv_.user_reg;
  fmpre_ = nv_.fmpre;
  fmppe_ = nv_.fmppe;
  rmctl_ = rmctl_ba ? nv::RMCTL_BA : 0;
}

uint32_t Flash::active_key() const { return key_; }

bool Flash::protected_for_program(uint32_t off) const {
  const uint32_t blk = off / kFlashProtectBlock;
  return ((fmppe_[blk / 32] >> (blk % 32)) & 1u) == 0;
}
bool Flash::read_protected(uint32_t off) const {
  const uint32_t blk = off / kFlashProtectBlock;
  return ((fmpre_[blk / 32] >> (blk % 32)) & 1u) == 0;
}

Status Flash::read_array(uint32_t off, uint8_t* dst, unsigned len, bool instruction, double now_s) {
  if (off + len > kFlashSize) return Status::AddressError;
  if (!instruction && read_protected(off)) {
    emit(now_s, "flash_read_protected", {{"offset", hex32(off)}, {"enforced", cfg_.enforce_read_protect ? "1" : "0"}},
         dt::obs::Level::Debug);
    if (cfg_.enforce_read_protect) return Status::GenericError;
  }
  std::memcpy(dst, data() + off, len);
  return Status::Ok;
}

void Flash::peek(uint32_t off, uint8_t* dst, unsigned len) const {
  for (unsigned i = 0; i < len; ++i)
    dst[i] = (off + i < kFlashSize) ? store_.bytes()[off + i] : 0;
}

void Flash::poke(uint32_t off, const uint8_t* src, unsigned len, bool persist) {
  if (off >= kFlashSize) return;
  if (off + len > kFlashSize) len = kFlashSize - off;
  std::memcpy(data() + off, src, len);
  if (persist) store_.write_through(off, len);
  if (on_array_changed) on_array_changed(off, len);
}

void Flash::program_erase_block(uint32_t off, bool persist) {
  off &= ~(kFlashEraseBlock - 1);
  if (off >= kFlashSize) return;
  std::memset(data() + off, 0xFF, kFlashEraseBlock);
  if (persist) store_.write_through(off, kFlashEraseBlock);
  if (on_array_changed) on_array_changed(off, kFlashEraseBlock);
}

void Flash::program_erase_all(bool persist) {
  std::memset(data(), 0xFF, kFlashSize);
  if (persist) store_.write_all();
  if (on_array_changed) on_array_changed(0, kFlashSize);
}

void Flash::set_ris(uint32_t bits) {
  const bool before = irq();
  fcris_ |= bits;
  if (irq() != before && on_irq_changed) on_irq_changed();
}

void Flash::set_eeprom_irq(bool level) {
  const bool before = irq();
  if (level) fcris_ |= fc::ERIS;  // latched; cleared through FCMISC (A-9)
  if (irq() != before && on_irq_changed) on_irq_changed();
}

// ---------------------------------------------------- controller registers --
Status Flash::reg_read(uint32_t off, uint32_t& v, double now_s, bool debug) {
  if (!debug) advance(now_s);
  if (off >= fc::FWB0 && off <= fc::FWB31 && (off & 3) == 0) { v = fwb_[(off - fc::FWB0) / 4]; return Status::Ok; }
  switch (off) {
    case fc::FMA: v = fma_; return Status::Ok;
    case fc::FMD: v = fmd_; return Status::Ok;
    case fc::FMC:
      v = 0;
      if (op_ == Op::Write) v = fc::FMC_WRITE;
      else if (op_ == Op::Erase) v = fc::FMC_ERASE;
      else if (op_ == Op::MassErase) v = fc::FMC_MERASE;
      else if (op_ == Op::Commit) v = fc::FMC_COMT;
      return Status::Ok;
    case fc::FCRIS: v = fcris_; return Status::Ok;
    case fc::FCIM: v = fcim_; return Status::Ok;
    case fc::FCMISC: v = fcris_ & fcim_; return Status::Ok;
    case fc::FMC2: v = (op_ == Op::BufWrite) ? fc::FMC2_WRBUF : 0; return Status::Ok;
    case fc::FWBVAL: v = fwbval_; return Status::Ok;
    case fc::FSIZE: v = fc::FSIZE_256KB; return Status::Ok;
    case fc::SSIZE: v = fc::SSIZE_32KB; return Status::Ok;
    case fc::ROMSWMAP: v = 0; return Status::Ok;  // A-12: no SafeRTOS/extra SW in ROM assumed
    default: return Status::AddressError;
  }
}

Status Flash::reg_write(uint32_t off, uint32_t v, double now_s) {
  advance(now_s);
  if (off >= fc::FWB0 && off <= fc::FWB31 && (off & 3) == 0) {
    const unsigned i = (off - fc::FWB0) / 4;
    fwb_[i] = v;
    fwbval_ |= 1u << i;
    return Status::Ok;
  }
  switch (off) {
    case fc::FMA: fma_ = v; return Status::Ok;
    case fc::FMD: fmd_ = v; return Status::Ok;
    case fc::FCIM: {
      const bool before = irq();
      fcim_ = v & fc::INT_MASK;
      if (irq() != before && on_irq_changed) on_irq_changed();
      return Status::Ok;
    }
    case fc::FCMISC: {  // write 1 to clear [TIH] "Masked Interrupt Status and Clear"
      const bool before = irq();
      fcris_ &= ~(v & fc::INT_MASK);
      if (irq() != before && on_irq_changed) on_irq_changed();
      return Status::Ok;
    }
    case fc::FWBVAL: fwbval_ = v; return Status::Ok;
    case fc::FCRIS: case fc::FSIZE: case fc::SSIZE: case fc::ROMSWMAP:
      return Status::Ok;  // read-only: write ignored (A-13)
    case fc::FMC: case fc::FMC2: break;
    default: return Status::AddressError;
  }
  const uint32_t cmd_bits = v & 0xFFFFu;
  if (cmd_bits == 0) return Status::Ok;
  if ((v >> 16) != key_) {
    emit(now_s, "fmc_bad_key", {{"reg", off == fc::FMC ? "FMC" : "FMC2"}, {"value", hex32(v)},
                                {"expected_key", hex32(key_)}}, dt::obs::Level::Warn);
    return Status::Ok;
  }
  if (op_ != Op::None) {
    emit(now_s, "fmc_busy_ignored", {{"value", hex32(v)}}, dt::obs::Level::Warn);
    return Status::Ok;
  }
  if (off == fc::FMC2) {
    if (cmd_bits & fc::FMC2_WRBUF) start(Op::BufWrite, now_s);
    return Status::Ok;
  }
  if (cmd_bits & fc::FMC_WRITE) start(Op::Write, now_s);
  else if (cmd_bits & fc::FMC_ERASE) start(Op::Erase, now_s);
  else if (cmd_bits & fc::FMC_MERASE) start(Op::MassErase, now_s);
  else if (cmd_bits & fc::FMC_COMT) start(Op::Commit, now_s);
  return Status::Ok;
}

void Flash::start(Op op, double now_s) {
  op_fma_ = fma_;
  op_fmd_ = fmd_;
  const uint32_t a = fma_ & (kFlashSize - 1);
  double dur = cfg_.prog_word_s;
  const char* name = "write";
  switch (op) {
    case Op::Write:
      if (protected_for_program(a)) {
        set_ris(fc::ARIS);
        emit(now_s, "flash_access_violation", {{"op", "write"}, {"offset", hex32(a)}}, dt::obs::Level::Warn);
        return;
      }
      break;
    case Op::BufWrite: {
      if (protected_for_program(a)) {
        set_ris(fc::ARIS);
        emit(now_s, "flash_access_violation", {{"op", "buffered_write"}, {"offset", hex32(a)}}, dt::obs::Level::Warn);
        return;
      }
      op_fwb_ = fwb_;
      op_fwbval_ = fwbval_;
      const unsigned n = static_cast<unsigned>(std::bitset<32>(fwbval_).count());
      dur = cfg_.prog_word_s * (n ? n : 1);  // A-6
      name = "buffered_write";
      break;
    }
    case Op::Erase:
      if (protected_for_program(a)) {
        set_ris(fc::ARIS);
        emit(now_s, "flash_access_violation", {{"op", "erase"}, {"offset", hex32(a)}}, dt::obs::Level::Warn);
        return;
      }
      dur = cfg_.erase_block_s;
      name = "erase";
      break;
    case Op::MassErase: dur = cfg_.mass_erase_s; name = "mass_erase"; break;
    case Op::Commit: dur = cfg_.commit_s; name = "commit"; break;
    case Op::None: return;
  }
  op_ = op;
  busy_until_ = now_s + dur;
  emit(now_s, "flash_op_start", {{"op", name}, {"fma", hex32(op_fma_)}, {"fmd", hex32(op_fmd_)}},
       dt::obs::Level::Debug);
}

void Flash::advance(double now_s) {
  if (op_ != Op::None && now_s >= busy_until_) finish(busy_until_);
}

void Flash::program_word(uint32_t off, uint32_t value, double now_s) {
  off &= (kFlashSize - 1) & ~3u;
  uint32_t old;
  std::memcpy(&old, data() + off, 4);  // host is little-endian like the target (bus.hpp B3)
  if (~old & value) {
    set_ris(fc::INVDRIS);
    emit(now_s, "flash_invalid_data", {{"offset", hex32(off)}, {"old", hex32(old)}, {"new", hex32(value)}},
         dt::obs::Level::Warn);
  }
  const uint32_t nw = old & value;
  std::memcpy(data() + off, &nw, 4);
  store_.write_through(off, 4);
  if (on_array_changed) on_array_changed(off, 4);
}

void Flash::finish(double t) {
  const Op op = op_;
  op_ = Op::None;
  const uint32_t a = op_fma_ & (kFlashSize - 1);
  switch (op) {
    case Op::Write:
      program_word(a, op_fmd_, t);
      emit(t, "flash_program", {{"offset", hex32(a & ~3u)}, {"value", hex32(op_fmd_)}});
      break;
    case Op::BufWrite: {
      const uint32_t base = a & ~(kFlashWriteBufWords * 4 - 1);
      for (unsigned i = 0; i < kFlashWriteBufWords; ++i)
        if (op_fwbval_ & (1u << i)) program_word(base + 4 * i, op_fwb_[i], t);
      fwbval_ &= ~op_fwbval_;
      emit(t, "flash_program", {{"offset", hex32(base)}, {"words", std::to_string(std::bitset<32>(op_fwbval_).count())},
                                {"buffered", "1"}});
      break;
    }
    case Op::Erase:
      program_erase_block(a);
      emit(t, "flash_erase", {{"offset", hex32(a & ~(kFlashEraseBlock - 1))}, {"size", "1024"}});
      break;
    case Op::MassErase: {
      bool skipped = false;
      for (uint32_t o = 0; o < kFlashSize; o += kFlashEraseBlock) {
        if (protected_for_program(o)) { skipped = true; continue; }
        std::memset(data() + o, 0xFF, kFlashEraseBlock);
      }
      store_.write_all();
      if (on_array_changed) on_array_changed(0, kFlashSize);
      if (skipped) set_ris(fc::ARIS);
      emit(t, "flash_mass_erase", {{"protected_blocks_skipped", skipped ? "1" : "0"}});
      break;
    }
    case Op::Commit: {
      const uint32_t f = op_fma_;
      std::string what;
      if (f < 2 * kFmpRegs) {
        const unsigned i = f / 2;
        if (f & 1) { nv_.fmppe[i] &= fmppe_[i]; what = "FMPPE" + std::to_string(i); }
        else { nv_.fmpre[i] &= fmpre_[i]; what = "FMPRE" + std::to_string(i); }
      } else if (f >= fc::COMT_USERREG0 && f < fc::COMT_USERREG0 + 4) {
        const unsigned i = f - fc::COMT_USERREG0;
        nv_.user_reg[i] &= op_fmd_;  // A-4: committed bits can only go 1 -> 0
        user_reg_[i] = nv_.user_reg[i];
        what = "USER_REG" + std::to_string(i);
      } else if (f == fc::COMT_BOOTCFG) {
        nv_.bootcfg = (nv_.bootcfg & op_fmd_) & ~nv::BOOTCFG_NW;
        bootcfg_ = nv_.bootcfg;  // key change takes effect after power-on reset (A-4)
        what = "BOOTCFG";
      } else {
        emit(t, "flash_commit_invalid", {{"fma", hex32(f)}}, dt::obs::Level::Warn);
        break;
      }
      emit(t, "flash_commit", {{"register", what}, {"fmd", hex32(op_fmd_)}});
      if (on_nv_committed) on_nv_committed();
      break;
    }
    case Op::None: return;
  }
  set_ris(fc::PRIS);
}

// ------------------------------------------------------------ NV registers --
bool Flash::is_nv_offset(uint32_t off) {
  return off == nv::RMCTL || off == nv::BOOTCFG || (off >= nv::USERREG0 && off <= nv::USERREG3) ||
         (off >= nv::FMPRE0 && off <= nv::FMPRE3) || (off >= nv::FMPPE0 && off <= nv::FMPPE3);
}

Status Flash::nv_read(uint32_t off, uint32_t& v) const {
  if (off & 3) return Status::AddressError;
  if (off == nv::RMCTL) { v = rmctl_; return Status::Ok; }
  if (off == nv::BOOTCFG) { v = bootcfg_; return Status::Ok; }
  if (off >= nv::USERREG0 && off <= nv::USERREG3) { v = user_reg_[(off - nv::USERREG0) / 4]; return Status::Ok; }
  if (off >= nv::FMPRE0 && off <= nv::FMPRE3) { v = fmpre_[(off - nv::FMPRE0) / 4]; return Status::Ok; }
  if (off >= nv::FMPPE0 && off <= nv::FMPPE3) { v = fmppe_[(off - nv::FMPPE0) / 4]; return Status::Ok; }
  return Status::AddressError;
}

Status Flash::nv_write(uint32_t off, uint32_t v, double now_s) {
  if (off & 3) return Status::AddressError;
  if (off == nv::RMCTL) {  // W1C [DS?]
    if (v & nv::RMCTL_BA) {
      rmctl_ &= ~nv::RMCTL_BA;
      emit(now_s, "boot_alias_cleared", {}, dt::obs::Level::Debug);
    }
    return Status::Ok;
  }
  if (off == nv::BOOTCFG) {  // A-10: only changes through FMD + COMT
    emit(now_s, "bootcfg_direct_write_ignored", {{"value", hex32(v)}}, dt::obs::Level::Debug);
    return Status::Ok;
  }
  if (off >= nv::USERREG0 && off <= nv::USERREG3) { user_reg_[(off - nv::USERREG0) / 4] = v; return Status::Ok; }
  if (off >= nv::FMPRE0 && off <= nv::FMPRE3) { fmpre_[(off - nv::FMPRE0) / 4] &= v; return Status::Ok; }  // A-11
  if (off >= nv::FMPPE0 && off <= nv::FMPPE3) { fmppe_[(off - nv::FMPPE0) / 4] &= v; return Status::Ok; }  // A-11
  return Status::AddressError;
}

}  // namespace dt::soc::tm4c123::memory
