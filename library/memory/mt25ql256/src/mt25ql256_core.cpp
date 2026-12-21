// SPDX-License-Identifier: Apache-2.0
#include "dt/memory/mt25ql256/mt25ql256_core.hpp"

#include <algorithm>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <stdexcept>

namespace dt::memory::mt25ql256 {

using dt::obs::Level;

namespace {
constexpr uint8_t E = 1, D = 2, Q = 4, ALL = 7;
using K = Core::Kind;

// [DS Table 19] Command set. Dummy clocks are the factory defaults per protocol
// (extended / dual / quad); -1 = the command does not exist in that protocol.
const Core::Cmd kCmds[] = {
    // ---- reset, identification
    {0x66, K::ResetEnable, "RESET ENABLE", 0, 1, 1, false, {0, 0, 0}, ALL, false},
    {0x99, K::ResetMemory, "RESET MEMORY", 0, 1, 1, false, {0, 0, 0}, ALL, false},
    {0x9E, K::ReadId, "READ ID", 0, 1, 1, false, {0, -1, -1}, E, false},
    {0x9F, K::ReadId, "READ ID", 0, 1, 1, false, {0, -1, -1}, E, false},
    {0xAF, K::ReadId, "MULTIPLE I/O READ ID", 0, 1, 1, false, {0, 0, 0}, ALL, false},
    {0x5A, K::ReadSfdp, "READ SERIAL FLASH DISCOVERY PARAMETER", 3, 1, 1, false, {8, 8, 8}, ALL, false},
    // ---- read memory, 3 or 4 address bytes by mode
    {0x03, K::ReadArray, "READ", 34, 1, 1, false, {0, -1, -1}, E, false},
    {0x0B, K::ReadArray, "FAST READ", 34, 1, 1, false, {8, 8, 10}, ALL, true},
    {0x3B, K::ReadArray, "DUAL OUTPUT FAST READ", 34, 1, 2, false, {8, 8, -1}, E | D, true},
    {0xBB, K::ReadArray, "DUAL INPUT/OUTPUT FAST READ", 34, 2, 2, false, {8, 8, -1}, E | D, true},
    {0x6B, K::ReadArray, "QUAD OUTPUT FAST READ", 34, 1, 4, false, {8, -1, 10}, E | Q, true},
    {0xEB, K::ReadArray, "QUAD INPUT/OUTPUT FAST READ", 34, 4, 4, false, {10, -1, 10}, E | Q, true},
    {0x0D, K::ReadArray, "DTR FAST READ", 34, 1, 1, true, {6, 6, 8}, ALL, true},
    {0x3D, K::ReadArray, "DTR DUAL OUTPUT FAST READ", 34, 1, 2, true, {6, 6, -1}, E | D, true},
    {0xBD, K::ReadArray, "DTR DUAL INPUT/OUTPUT FAST READ", 34, 2, 2, true, {6, 6, -1}, E | D, true},
    {0x6D, K::ReadArray, "DTR QUAD OUTPUT FAST READ", 34, 1, 4, true, {6, -1, 8}, E | Q, true},
    {0xED, K::ReadArray, "DTR QUAD INPUT/OUTPUT FAST READ", 34, 4, 4, true, {8, -1, 8}, E | Q, true},
    {0xE7, K::ReadArray, "QUAD INPUT/OUTPUT WORD READ", 34, 4, 4, false, {4, -1, 4}, E | Q, false},
    // ---- read memory, always 4 address bytes
    {0x13, K::ReadArray, "4-BYTE READ", 4, 1, 1, false, {0, -1, -1}, E, false},
    {0x0C, K::ReadArray, "4-BYTE FAST READ", 4, 1, 1, false, {8, 8, 10}, ALL, true},
    {0x3C, K::ReadArray, "4-BYTE DUAL OUTPUT FAST READ", 4, 1, 2, false, {8, 8, -1}, E | D, true},
    {0xBC, K::ReadArray, "4-BYTE DUAL INPUT/OUTPUT FAST READ", 4, 2, 2, false, {8, 8, -1}, E | D, true},
    {0x6C, K::ReadArray, "4-BYTE QUAD OUTPUT FAST READ", 4, 1, 4, false, {8, -1, 10}, E | Q, true},
    {0xEC, K::ReadArray, "4-BYTE QUAD INPUT/OUTPUT FAST READ", 4, 4, 4, false, {10, -1, 10}, E | Q, true},
    {0x0E, K::ReadArray, "4-BYTE DTR FAST READ", 4, 1, 1, true, {6, 6, 8}, ALL, true},
    {0xBE, K::ReadArray, "4-BYTE DTR DUAL INPUT/OUTPUT FAST READ", 4, 2, 2, true, {6, 6, -1}, E | D, true},
    {0xEE, K::ReadArray, "4-BYTE DTR QUAD INPUT/OUTPUT FAST READ", 4, 4, 4, true, {8, -1, 8}, E | Q, true},
    // ---- write control, registers
    {0x06, K::WriteEnable, "WRITE ENABLE", 0, 1, 1, false, {0, 0, 0}, ALL, false},
    {0x04, K::WriteDisable, "WRITE DISABLE", 0, 1, 1, false, {0, 0, 0}, ALL, false},
    {0x05, K::ReadSr, "READ STATUS REGISTER", 0, 1, 1, false, {0, 0, 0}, ALL, false},
    {0x70, K::ReadFsr, "READ FLAG STATUS REGISTER", 0, 1, 1, false, {0, 0, 0}, ALL, false},
    {0xB5, K::ReadNvcr, "READ NONVOLATILE CONFIGURATION REGISTER", 0, 1, 1, false, {0, 0, 0}, ALL, false},
    {0x85, K::ReadVcr, "READ VOLATILE CONFIGURATION REGISTER", 0, 1, 1, false, {0, 0, 0}, ALL, false},
    {0x65, K::ReadEvcr, "READ ENHANCED VOLATILE CONFIGURATION REGISTER", 0, 1, 1, false, {0, 0, 0}, ALL, false},
    {0xC8, K::ReadEar, "READ EXTENDED ADDRESS REGISTER", 0, 1, 1, false, {0, 0, 0}, ALL, false},
    {0x01, K::WriteSr, "WRITE STATUS REGISTER", 0, 1, 1, false, {0, 0, 0}, ALL, false},
    {0xB1, K::WriteNvcr, "WRITE NONVOLATILE CONFIGURATION REGISTER", 0, 1, 1, false, {0, 0, 0}, ALL, false},
    {0x81, K::WriteVcr, "WRITE VOLATILE CONFIGURATION REGISTER", 0, 1, 1, false, {0, 0, 0}, ALL, false},
    {0x61, K::WriteEvcr, "WRITE ENHANCED VOLATILE CONFIGURATION REGISTER", 0, 1, 1, false, {0, 0, 0}, ALL, false},
    {0xC5, K::WriteEar, "WRITE EXTENDED ADDRESS REGISTER", 0, 1, 1, false, {0, 0, 0}, ALL, false},
    {0x50, K::ClearFsr, "CLEAR FLAG STATUS REGISTER", 0, 1, 1, false, {0, 0, 0}, ALL, false},
    // ---- program
    {0x02, K::Program, "PAGE PROGRAM", 34, 1, 1, false, {0, 0, 0}, ALL, false},
    {0xA2, K::Program, "DUAL INPUT FAST PROGRAM", 34, 1, 2, false, {0, 0, -1}, E | D, false},
    {0xD2, K::Program, "EXTENDED DUAL INPUT FAST PROGRAM", 34, 2, 2, false, {0, 0, -1}, E | D, false},
    {0x32, K::Program, "QUAD INPUT FAST PROGRAM", 34, 1, 4, false, {0, -1, 0}, E | Q, false},
    {0x38, K::Program, "EXTENDED QUAD INPUT FAST PROGRAM", 34, 4, 4, false, {0, -1, 0}, E | Q, false},
    {0x12, K::Program, "4-BYTE PAGE PROGRAM", 4, 1, 1, false, {0, 0, 0}, ALL, false},
    {0x34, K::Program, "4-BYTE QUAD INPUT FAST PROGRAM", 4, 1, 4, false, {0, -1, 0}, E | Q, false},
    {0x3E, K::Program, "4-BYTE QUAD INPUT EXTENDED FAST PROGRAM", 4, 4, 4, false, {0, -1, 0}, E | Q, false},
    // ---- erase
    {0x52, K::Erase32k, "32KB SUBSECTOR ERASE", 34, 1, 1, false, {0, 0, 0}, ALL, false},
    {0x20, K::Erase4k, "4KB SUBSECTOR ERASE", 34, 1, 1, false, {0, 0, 0}, ALL, false},
    {0xD8, K::Erase64k, "SECTOR ERASE", 34, 1, 1, false, {0, 0, 0}, ALL, false},
    {0xC7, K::BulkErase, "BULK ERASE", 0, 1, 1, false, {0, 0, 0}, ALL, false},
    {0x60, K::BulkErase, "BULK ERASE", 0, 1, 1, false, {0, 0, 0}, ALL, false},
    {0xDC, K::Erase64k, "4-BYTE SECTOR ERASE", 4, 1, 1, false, {0, 0, 0}, ALL, false},
    {0x21, K::Erase4k, "4-BYTE 4KB SUBSECTOR ERASE", 4, 1, 1, false, {0, 0, 0}, ALL, false},
    {0x75, K::Suspend, "PROGRAM/ERASE SUSPEND", 0, 1, 1, false, {0, 0, 0}, ALL, false},
    {0x7A, K::Resume, "PROGRAM/ERASE RESUME", 0, 1, 1, false, {0, 0, 0}, ALL, false},
    // ---- OTP
    {0x4B, K::ReadOtp, "READ OTP ARRAY", 34, 1, 1, false, {8, 8, 10}, ALL, true},
    {0x42, K::ProgramOtp, "PROGRAM OTP ARRAY", 34, 1, 1, false, {0, 0, 0}, ALL, false},
    // ---- address mode, protocol, power
    {0xB7, K::Enter4b, "ENTER 4-BYTE ADDRESS MODE", 0, 1, 1, false, {0, 0, 0}, ALL, false},
    {0xE9, K::Exit4b, "EXIT 4-BYTE ADDRESS MODE", 0, 1, 1, false, {0, 0, 0}, ALL, false},
    {0x35, K::EnterQuad, "ENTER QUAD INPUT/OUTPUT MODE", 0, 1, 1, false, {0, 0, 0}, ALL, false},
    {0xF5, K::ExitQuad, "RESET QUAD INPUT/OUTPUT MODE", 0, 1, 1, false, {0, 0, 0}, ALL, false},
    {0xB9, K::EnterDpd, "ENTER DEEP POWER DOWN", 0, 1, 1, false, {0, 0, 0}, ALL, false},
    {0xAB, K::ReleaseDpd, "RELEASE FROM DEEP POWER DOWN", 0, 1, 1, false, {0, 0, 0}, ALL, false},
    // ---- sector protection (lock bits)
    {0xE8, K::ReadVLock, "READ VOLATILE LOCK BITS", 34, 1, 1, false, {0, 0, 0}, ALL, false},
    {0xE5, K::WriteVLock, "WRITE VOLATILE LOCK BITS", 34, 1, 1, false, {0, 0, 0}, ALL, false},
    {0xE0, K::ReadVLock, "4-BYTE READ VOLATILE LOCK BITS", 4, 1, 1, false, {0, 0, 0}, ALL, false},
    {0xE1, K::WriteVLock, "4-BYTE WRITE VOLATILE LOCK BITS", 4, 1, 1, false, {0, 0, 0}, ALL, false},
    {0xE2, K::ReadNvLock, "READ NONVOLATILE LOCK BITS", 4, 1, 1, false, {0, 0, 0}, ALL, false},
    {0xE3, K::WriteNvLock, "WRITE NONVOLATILE LOCK BITS", 4, 1, 1, false, {0, 0, 0}, ALL, false},
    {0xE4, K::EraseNvLock, "ERASE NONVOLATILE LOCK BITS", 0, 1, 1, false, {0, 0, 0}, ALL, false},
    // ---- not modelled [F-19]: accepted, reported, ignored
    {0x2D, K::NotModeled, "READ SECTOR PROTECTION", 0, 1, 1, false, {0, 0, 0}, ALL, false},
    {0x2C, K::NotModeled, "PROGRAM SECTOR PROTECTION", 0, 1, 1, false, {0, 0, 0}, ALL, false},
    {0xA7, K::NotModeled, "READ GLOBAL FREEZE BIT", 0, 1, 1, false, {0, 0, 0}, ALL, false},
    {0xA6, K::NotModeled, "WRITE GLOBAL FREEZE BIT", 0, 1, 1, false, {0, 0, 0}, ALL, false},
    {0x27, K::NotModeled, "READ PASSWORD / CRC", 0, 1, 1, false, {0, 0, 0}, ALL, false},
    {0x28, K::NotModeled, "WRITE PASSWORD", 0, 1, 1, false, {0, 0, 0}, ALL, false},
    {0x29, K::NotModeled, "UNLOCK PASSWORD", 0, 1, 1, false, {0, 0, 0}, ALL, false},
    {0x96, K::NotModeled, "READ GENERAL PURPOSE READ REGISTER", 0, 1, 1, false, {0, 0, 0}, ALL, false},
    {0x9B, K::NotModeled, "INTERFACE ACTIVATION / CRC", 0, 1, 1, false, {0, 0, 0}, ALL, false},
};

// [DS Tables 10/11] Highest SCLK (MHz) per dummy clock count 1..14, per read class:
// 0 FAST READ, 1 DUAL OUTPUT, 2 DUAL I/O, 3 QUAD OUTPUT, 4 QUAD I/O.
const uint8_t kStrMhz[5][14] = {
    {94, 112, 129, 133, 133, 133, 133, 133, 133, 133, 133, 133, 133, 133},
    {79, 97, 106, 115, 125, 133, 133, 133, 133, 133, 133, 133, 133, 133},
    {60, 77, 86, 97, 106, 115, 125, 133, 133, 133, 133, 133, 133, 133},
    {44, 61, 78, 97, 106, 115, 125, 133, 133, 133, 133, 133, 133, 133},
    {39, 48, 58, 69, 78, 86, 97, 106, 115, 125, 133, 133, 133, 133}};
const uint8_t kDtrMhz[5][14] = {
    {59, 73, 82, 90, 90, 90, 90, 90, 90, 90, 90, 90, 90, 90},
    {45, 59, 68, 76, 83, 90, 90, 90, 90, 90, 90, 90, 90, 90},
    {40, 49, 59, 65, 75, 83, 90, 90, 90, 90, 90, 90, 90, 90},
    {26, 40, 59, 65, 75, 83, 90, 90, 90, 90, 90, 90, 90, 90},
    {20, 30, 39, 49, 58, 68, 78, 85, 90, 90, 90, 90, 90, 90}};

std::string hex(uint32_t v, int w = 2) {
  char b[16];
  std::snprintf(b, sizeof b, "0x%0*X", w, v);
  return b;
}

bool is_program_or_erase(K k) {
  return k == K::Program || k == K::ProgramOtp || k == K::Erase4k || k == K::Erase32k ||
         k == K::Erase64k || k == K::BulkErase;
}
bool is_erase(K k) { return k == K::Erase4k || k == K::Erase32k || k == K::Erase64k || k == K::BulkErase; }
bool is_read(K k) {
  switch (k) {
    case K::ReadArray: case K::ReadSfdp: case K::ReadId: case K::ReadSr: case K::ReadFsr:
    case K::ReadNvcr: case K::ReadVcr: case K::ReadEvcr: case K::ReadEar: case K::ReadOtp:
    case K::ReadVLock: case K::ReadNvLock:
      return true;
    default:
      return false;
  }
}
bool needs_wel(K k) {
  switch (k) {
    case K::WriteSr: case K::WriteNvcr: case K::WriteVcr: case K::WriteEvcr: case K::WriteEar:
    case K::Program: case K::ProgramOtp: case K::Erase4k: case K::Erase32k: case K::Erase64k:
    case K::BulkErase: case K::WriteVLock: case K::WriteNvLock: case K::EraseNvLock:
      return true;
    default:
      return false;
  }
}
size_t data_bytes_needed(K k) {
  switch (k) {
    case K::WriteSr: case K::WriteVcr: case K::WriteEvcr: case K::WriteEar: case K::WriteVLock:
    case K::Program: case K::ProgramOtp:
      return 1;
    case K::WriteNvcr:
      return 2;
    default:
      return 0;
  }
}
bool has_data_in(K k) { return data_bytes_needed(k) > 0; }
}  // namespace

const char* protocol_name(Protocol p) {
  switch (p) {
    case Protocol::Extended: return "extended";
    case Protocol::Dual: return "dual";
    case Protocol::Quad: return "quad";
  }
  return "?";
}

const Core::Cmd* Core::find_command(uint8_t op) {
  for (const auto& c : kCmds)
    if (c.op == op) return &c;
  return nullptr;
}

// ============================================================================ setup ====
Core::Core(Config cfg) : cfg_(cfg) {
  switch (cfg_.timing) {
    case Timing::Typical: dur_ = Durations::typical(); break;
    case Timing::Max: dur_ = Durations::maximum(); break;
    case Timing::Instant: dur_ = Durations::instant(); break;
  }
  mem_.assign(kSizeBytes, cfg_.fill);
  otp_.fill(0xFF);
  vlock_.assign(kSectors, 0);
  nvlock_.assign(kSectors, false);
  sr_nv_ = cfg_.status_nv & sr::kNvMask;
  nvcr_ = cfg_.nvcr;
  build_sfdp();
  apply_nvcr_defaults();
}

// [DS Tables 8-10] volatile registers take their power-up / reset values from the NVCR.
void Core::apply_nvcr_defaults() {
  four_byte_ = !(nvcr_ & 0x0001);
  ear_ = (nvcr_ & 0x0002) ? 0 : 1;  // 128Mb segment select: 1 = lowest
  const unsigned dummy = (nvcr_ >> 12) & 0xF;
  const unsigned xipm = (nvcr_ >> 9) & 0x7;
  const unsigned drive = (nvcr_ >> 6) & 0x7;
  vcr_ = static_cast<uint8_t>((dummy << 4) | (xipm == 7 ? 0x08 : 0x00) | 0x03);
  evcr_ = static_cast<uint8_t>(((nvcr_ & 0x08) ? 0x80 : 0) | ((nvcr_ & 0x04) ? 0x40 : 0) |
                               ((nvcr_ & 0x20) ? 0x20 : 0) | ((nvcr_ & 0x10) ? 0x10 : 0) | 0x08 |
                               drive);
  // [F-10] XIP at power-on: the first S#-low period starts at the address phase.
  static const uint8_t kXip[8] = {0x0B, 0x3B, 0xBB, 0x6B, 0xEB, 0, 0, 0};
  xip_cmd_ = kXip[xipm];
}

void Core::build_sfdp() {
  // [F-16] JESD216 (rev 1.0) header + 9-DWORD basic flash parameter table written from the
  // command table; the factory SFDP of the real part has more tables.
  sfdp_.assign(256, 0xFF);
  const uint8_t hdr[16] = {'S', 'F', 'D', 'P', 0x00, 0x01, 0x00, 0xFF,
                           0x00, 0x00, 0x01, 0x09, 0x30, 0x00, 0x00, 0xFF};
  std::copy(hdr, hdr + 16, sfdp_.begin());
  uint32_t dw[9];
  dw[0] = 0x1u | 0x4u | 0xE0u | (0x20u << 8) | (1u << 16) | (1u << 17) | (1u << 19) | (1u << 20) |
          (1u << 21) | (1u << 22) | (0x1FFu << 23);
  dw[1] = 256u * 1024 * 1024 - 1;                    // density in bits - 1
  dw[2] = 10u | (0xEBu << 8) | (8u << 16) | (0x6Bu << 24);   // 1-4-4, 1-1-4
  dw[3] = 8u | (0x3Bu << 8) | (8u << 16) | (0xBBu << 24);    // 1-1-2, 1-2-2
  dw[4] = 0xFFFFFFFFu;                                       // 2-2-2 and 4-4-4 supported
  dw[5] = 0x0000FFFFu | (8u << 16) | (0x0Bu << 24);          // 2-2-2 FAST READ
  dw[6] = 0x0000FFFFu | (10u << 16) | (0x0Bu << 24);         // 4-4-4 FAST READ
  dw[7] = 12u | (0x20u << 8) | (15u << 16) | (0x52u << 24);  // 4 KB 20h, 32 KB 52h
  dw[8] = 16u | (0xD8u << 8);                                // 64 KB D8h
  for (int i = 0; i < 9; ++i)
    for (int b = 0; b < 4; ++b) sfdp_[0x30 + 4 * i + b] = static_cast<uint8_t>(dw[i] >> (8 * b));
}

void Core::power_on(double t_s) {
  selected_ = false;
  do_reset(t_s, "power_on");
}

void Core::do_reset(double t_s, const char* why) {
  if (active_ || susp_prog_ || susp_erase_) {
    // [F-11] An interrupted PROGRAM/ERASE leaves the array as it was before the operation.
    const Op& op = active_ ? *active_ : (susp_prog_ ? *susp_prog_ : *susp_erase_);
    emit(t_s, "operation_aborted", {{"operation", is_erase(op.kind) ? "erase" : "program"},
                                    {"address", hex(op.addr, 7)}}, Level::Warn);
  }
  active_.reset();
  susp_prog_.reset();
  susp_erase_.reset();
  suspend_at_ = -1.0;
  wel_ = false;
  fsr_err_ = 0;
  dpd_ = false;
  dpd_at_ = wake_at_ = -1.0;
  reset_enabled_ = false;
  std::fill(vlock_.begin(), vlock_.end(), 0);  // [F-14]
  apply_nvcr_defaults();
  ph_ = Ph::Done;
  emit(t_s, "reset", {{"cause", why}});
}

// ============================================================================ time =====
void Core::advance(double t_s) {
  for (;;) {
    if (dpd_at_ >= 0.0 && t_s >= dpd_at_) {
      dpd_ = true;
      dpd_at_ = -1.0;
      emit(t_s, "deep_power_down", {{"state", "entered"}});
    }
    if (wake_at_ >= 0.0 && t_s >= wake_at_) {
      wake_at_ = -1.0;
      emit(t_s, "deep_power_down", {{"state", "released"}});
    }
    if (!active_) break;
    if (suspend_pending() && suspend_at_ <= t_s && suspend_at_ < active_->end_s) {
      Op op = std::move(*active_);
      active_.reset();
      op.remaining_s = op.end_s - suspend_at_;
      const bool erase = is_erase(op.kind);
      emit(suspend_at_, "suspended", {{"operation", erase ? "erase" : "program"},
                                      {"remaining_s", std::to_string(op.remaining_s)}});
      (erase ? susp_erase_ : susp_prog_) = std::move(op);
      suspend_at_ = -1.0;
      continue;
    }
    if (active_->end_s <= t_s) {
      Op op = std::move(*active_);
      active_.reset();
      suspend_at_ = -1.0;  // a suspend that comes after the end has no effect
      finish_op(op, op.end_s);
      continue;
    }
    break;
  }
}

double Core::next_event_s() const {
  double n = -1.0;
  auto take = [&n](double v) { if (v >= 0.0 && (n < 0.0 || v < n)) n = v; };
  take(dpd_at_);
  take(wake_at_);
  if (active_) {
    take(active_->end_s);
    if (suspend_pending()) take(suspend_at_);
  }
  return n;
}

void Core::start_op(Op op, double dur_s, double t_s) {
  if (fail_next_ && is_program_or_erase(op.kind)) {
    op.fail = true;
    fail_next_ = false;
  }
  op.end_s = t_s + dur_s;
  active_ = std::move(op);
  advance(t_s);  // zero-time operations finish now
}

void Core::finish_op(Op& op, double t_s) {
  wel_ = false;  // [DS] cleared whether the operation succeeds or not
  switch (op.kind) {
    case K::WriteSr:
      sr_nv_ = static_cast<uint8_t>(op.value) & sr::kNvMask;
      emit(t_s, "register_write", {{"register", "status"}, {"value", hex(sr_nv_)}}, Level::Debug);
      break;
    case K::WriteNvcr:
      nvcr_ = op.value;
      emit(t_s, "register_write", {{"register", "nvcr"}, {"value", hex(nvcr_, 4)}}, Level::Debug);
      break;
    case K::Program:
    case K::ProgramOtp: {
      if (op.fail) {
        fsr_err_ |= fsr::kProgram;
        emit(t_s, "program_failed", {{"address", hex(op.addr, 7)}}, Level::Warn);
        break;
      }
      const uint32_t base = op.addr & ~(kPageBytes - 1);
      for (size_t i = 0; i < op.data.size(); ++i) {
        if (op.kind == K::Program) {
          const uint32_t a = base | ((op.addr + static_cast<uint32_t>(i)) & (kPageBytes - 1));
          mem_[a] &= op.data[i];  // NOR: bits only go 1 -> 0
        } else {
          otp_[(op.addr + i) % (kOtpBytes + 1)] &= op.data[i];
        }
      }
      ++programs_;
      emit(t_s, op.kind == K::Program ? "program_done" : "otp_program_done",
           {{"address", hex(op.addr, 7)}, {"bytes", std::to_string(op.data.size())}});
      break;
    }
    case K::Erase4k:
    case K::Erase32k:
    case K::Erase64k:
    case K::BulkErase:
      if (op.fail) {
        fsr_err_ |= fsr::kErase;
        emit(t_s, "erase_failed", {{"address", hex(op.addr, 7)}}, Level::Warn);
        break;
      }
      std::fill(mem_.begin() + op.addr, mem_.begin() + op.addr + op.len, cfg_.fill);
      ++erases_;
      emit(t_s, "erase_done", {{"address", hex(op.addr, 7)}, {"bytes", std::to_string(op.len)}});
      break;
    case K::WriteNvLock:
      nvlock_[op.addr / kSectorBytes] = true;
      emit(t_s, "nv_lock", {{"sector", std::to_string(op.addr / kSectorBytes)}, {"locked", "1"}});
      break;
    case K::EraseNvLock:
      std::fill(nvlock_.begin(), nvlock_.end(), false);
      emit(t_s, "nv_lock", {{"sector", "all"}, {"locked", "0"}});
      break;
    default:
      break;
  }
}

// ============================================================================ registers ==
uint8_t Core::status() const {
  return static_cast<uint8_t>(sr_nv_ | (wel_ ? sr::kWel : 0) | (active_ ? sr::kWip : 0));
}

uint8_t Core::flag_status() const {
  return static_cast<uint8_t>((active_ ? 0 : fsr::kReady) | fsr_err_ |
                              (susp_erase_ ? fsr::kEraseSuspend : 0) |
                              (susp_prog_ ? fsr::kProgramSuspend : 0) | (four_byte_ ? fsr::kAddr4 : 0));
}

Protocol Core::protocol() const {
  if (!(evcr_ & 0x80)) return Protocol::Quad;
  if (!(evcr_ & 0x40)) return Protocol::Dual;
  return Protocol::Extended;
}

// [DS Table 4] BP[3:0] / TB, then the lock bits.
bool Core::sector_protected(uint32_t s) const {
  const unsigned bp = ((sr_nv_ & sr::kBp3) ? 8 : 0) | ((sr_nv_ & sr::kBp2) ? 4 : 0) |
                      ((sr_nv_ & sr::kBp1) ? 2 : 0) | ((sr_nv_ & sr::kBp0) ? 1 : 0);
  if (bp) {
    const uint32_t count = bp >= 10 ? kSectors : (1u << (bp - 1));
    const bool bottom = sr_nv_ & sr::kTb;
    if (bottom ? s < count : s >= kSectors - count) return true;
  }
  return (vlock_[s] & 1) || nvlock_[s];
}

bool Core::range_protected(uint32_t addr, uint32_t len) const {
  for (uint32_t s = addr / kSectorBytes; s <= (addr + len - 1) / kSectorBytes; ++s)
    if (sector_protected(s)) return true;
  return false;
}

bool Core::range_in_suspended_erase(uint32_t addr, uint32_t len) const {
  if (!susp_erase_) return false;
  return addr < susp_erase_->addr + susp_erase_->len && susp_erase_->addr < addr + len;
}

uint32_t Core::effective_address() const {
  if (addr_bytes_ == 4) return addr_ & (kSizeBytes - 1);  // A[31:25] ignored [F-4]
  return ((ear_ & 1u) << 24) | (addr_ & 0xFFFFFFu);
}

unsigned Core::lanes_for(Ph ph) const {
  const Protocol p = protocol();
  if (p == Protocol::Quad) return 4;
  if (p == Protocol::Dual) return 2;
  if (ph == Ph::Addr) return cmd_->addr_lanes;
  if (ph == Ph::DataIn || ph == Ph::DataOut) return cmd_->data_lanes;
  return 1;
}

bool Core::dtr_for(Ph ph) const {
  if (dtr_protocol()) return true;  // [F-6] DTR protocol: command, address and data on both edges
  if (ph == Ph::Cmd) return false;
  return cmd_ && cmd_->dtr;
}

unsigned Core::dummy_clocks(const Cmd& c) const {
  int d = c.dummy[static_cast<int>(protocol())];
  if (d < 0) d = 0;
  if (c.vcr_dummy) {
    const unsigned n = vcr_ >> 4;
    if (n != 0 && n != 15) d = static_cast<int>(n);  // [DS Table 9] 0000 and 1111 = default
  }
  return static_cast<unsigned>(d);
}

void Core::check_clock(const Cmd& c, unsigned dummy, double sclk_hz, double t_s) {
  if (!cfg_.check_clock || sclk_hz <= 0.0 || dummy == 0 || c.kind != K::ReadArray) return;
  int cls = 0;
  if (c.data_lanes == 2) cls = c.addr_lanes == 2 ? 2 : 1;
  if (c.data_lanes == 4) cls = c.addr_lanes == 4 ? 4 : 3;
  const bool dtr = c.dtr || dtr_protocol();
  const unsigned d = std::min(dummy, 14u);
  const double max_hz = (dtr ? kDtrMhz : kStrMhz)[cls][d - 1] * 1e6;
  if (sclk_hz > max_hz)
    emit(t_s, "dummy_cycles_too_few", {{"command", c.name}, {"dummy", std::to_string(dummy)},
                                       {"sclk_mhz", std::to_string(sclk_hz / 1e6)},
                                       {"max_mhz", std::to_string(max_hz / 1e6)}}, Level::Warn);
}

// ============================================================================ SPI =====
void Core::select(double t_s) {
  advance(t_s);
  selected_ = true;
  frame_t0_ = t_s;
  clock_checked_ = false;
  ph_ = Ph::Cmd;
  cmd_ = nullptr;
  from_xip_ = false;
  shreg_ = 0;
  ph_bits_ = 0;
  addr_bytes_ = 0;
  addr_ = 0;
  dummy_left_ = dummy_total_ = 0;
  xip_confirm_ = true;
  din_.clear();
  in_byte_ = 0;
  in_bits_ = 0;
  out_ptr_ = out_count_ = 0;
  out_bits_ = 0;
  if (reset_low_) { ph_ = Ph::Ignore; return; }
  if (xip_cmd_ && !dpd_) {
    // [DS XIP] no command code: the S#-low period starts with the address.
    cmd_ = find_command(xip_cmd_);
    from_xip_ = true;
    if (!admit(*cmd_, t_s)) { ph_ = Ph::Ignore; return; }
    addr_bytes_ = cmd_->addr == 34 ? (four_byte_ ? 4 : 3) : cmd_->addr;
    ph_ = Ph::Addr;
  }
}

bool Core::admit(const Cmd& c, double t_s) {
  const char* why = nullptr;
  if (reset_low_) {
    why = "reset_pin_low";
  } else if (dpd_ || dpd_at_ >= 0.0) {
    if (c.kind != K::ReleaseDpd) why = "deep_power_down";
  } else if (wake_at_ >= 0.0) {
    why = "leaving_deep_power_down";  // [F-17]
  } else if (active_) {
    // [DS] during PROGRAM/ERASE only status polling, suspend and reset are decoded
    const bool ok = c.kind == K::ReadSr || c.kind == K::ReadFsr ||
                    (c.kind == K::Suspend && is_program_or_erase(active_->kind)) ||
                    ((c.kind == K::ResetEnable || c.kind == K::ResetMemory) &&
                     active_->kind != K::WriteSr && active_->kind != K::WriteNvcr);
    if (!ok) why = "busy";
  } else if (susp_prog_ || susp_erase_) {
    // [F-18] allowed while suspended: reads, write enable/disable, clear flags, resume,
    // reset, volatile lock bits, and PROGRAM during an erase suspend.
    const bool ok = is_read(c.kind) || c.kind == K::WriteEnable || c.kind == K::WriteDisable ||
                    c.kind == K::ClearFsr || c.kind == K::Resume || c.kind == K::ResetEnable ||
                    c.kind == K::ResetMemory || c.kind == K::WriteVLock ||
                    (c.kind == K::Program && susp_erase_ && !susp_prog_);
    if (!ok) why = "suspended";
  }
  if (!why && !(c.protocols & (1u << static_cast<unsigned>(protocol())))) why = "not_in_protocol";
  if (why) {
    emit(t_s, "command_ignored", {{"opcode", hex(c.op)}, {"command", c.name}, {"reason", why},
                                  {"protocol", protocol_name(protocol())}}, Level::Warn);
    return false;
  }
  return true;
}

void Core::start_command(double t_s) {
  const uint8_t op = static_cast<uint8_t>(shreg_);
  shreg_ = 0;
  ph_bits_ = 0;
  cmd_ = find_command(op);
  if (!cmd_) {
    emit(t_s, "unknown_command", {{"opcode", hex(op)}}, Level::Warn);
    ph_ = Ph::Ignore;
    return;
  }
  if (cmd_->kind == K::NotModeled) {
    emit(t_s, "not_modeled", {{"opcode", hex(op)}, {"command", cmd_->name}}, Level::Warn);
    ph_ = Ph::Ignore;
    return;
  }
  if (!admit(*cmd_, t_s)) { ph_ = Ph::Ignore; return; }
  emit(t_s, "command", {{"opcode", hex(op)}, {"command", cmd_->name}}, Level::Debug);
  if (cmd_->addr) {
    addr_bytes_ = cmd_->addr == 34 ? (four_byte_ ? 4 : 3) : cmd_->addr;
    ph_ = Ph::Addr;
    return;
  }
  after_address(t_s);
}

void Core::after_address(double t_s) {
  const unsigned d = (is_read(cmd_->kind) && cmd_->kind != K::ReadId && cmd_->kind != K::ReadSr &&
                      cmd_->kind != K::ReadFsr && cmd_->kind != K::ReadNvcr &&
                      cmd_->kind != K::ReadVcr && cmd_->kind != K::ReadEvcr &&
                      cmd_->kind != K::ReadEar)
                         ? dummy_clocks(*cmd_)
                         : 0;
  if (d && !clock_checked_) {
    check_clock(*cmd_, d, sclk_hz_, t_s);
    clock_checked_ = true;
  }
  if (d) {
    ph_ = Ph::Dummy;
    dummy_left_ = dummy_total_ = d;
    return;
  }
  enter_data_phase();
}

void Core::enter_data_phase() {
  out_bits_ = 0;
  out_count_ = 0;
  switch (cmd_->kind) {
    case K::ReadArray: out_ptr_ = effective_address(); ph_ = Ph::DataOut; break;
    case K::ReadSfdp: out_ptr_ = addr_ & 0xFFFFFFu; ph_ = Ph::DataOut; break;
    case K::ReadOtp: out_ptr_ = effective_address() % (kOtpBytes + 1); ph_ = Ph::DataOut; break;
    case K::ReadVLock:
    case K::ReadNvLock: out_ptr_ = effective_address() / kSectorBytes; ph_ = Ph::DataOut; break;
    default:
      if (is_read(cmd_->kind)) { out_ptr_ = 0; ph_ = Ph::DataOut; }
      else ph_ = has_data_in(cmd_->kind) ? Ph::DataIn : Ph::Done;
  }
  if (ph_ == Ph::DataOut && cmd_->kind == K::ReadArray && susp_erase_ &&
      range_in_suspended_erase(out_ptr_, 1))
    emit(frame_t0_, "read_in_suspended_erase", {{"address", hex(out_ptr_, 7)}}, Level::Warn);
}

uint8_t Core::next_out_byte(double t_s) {
  ++out_count_;
  switch (cmd_->kind) {
    case K::ReadArray: {
      const uint8_t b = mem_[out_ptr_];
      const unsigned wrap = vcr_ & 0x3;
      if (cmd_->vcr_dummy && wrap != 3) {  // [DS Table 9] 16/32/64-byte wrap for fast reads [F-5]
        const uint32_t w = 16u << wrap;
        out_ptr_ = (out_ptr_ & ~(w - 1)) | ((out_ptr_ + 1) & (w - 1));
      } else {
        out_ptr_ = (out_ptr_ + 1) % kSizeBytes;  // [DS] continues to 0 after the last byte
      }
      return b;
    }
    case K::ReadSfdp: {
      const uint32_t a = out_ptr_++;
      return a < sfdp_.size() ? sfdp_[a] : 0xFF;
    }
    case K::ReadId: {
      const uint32_t i = out_ptr_++;
      static const uint8_t head[6] = {kManufacturerId, kMemoryType, kCapacity, kRemainingIdBytes,
                                      kExtendedDeviceId, 0x00};
      if (i < 6) return head[i];
      if (i < 20) return cfg_.uid[i - 6];
      return 0x00;  // [F-3]
    }
    case K::ReadSr: advance(t_s); return status();
    case K::ReadFsr: advance(t_s); return flag_status();
    case K::ReadNvcr: {  // [F-8] LSB first, then MSB, repeated
      const uint32_t i = out_ptr_++;
      return static_cast<uint8_t>((i & 1) ? (nvcr_ >> 8) : nvcr_);
    }
    case K::ReadVcr: return vcr_;
    case K::ReadEvcr: return evcr_;
    case K::ReadEar: return ear_;
    case K::ReadOtp: {
      const uint8_t b = otp_[out_ptr_];
      out_ptr_ = (out_ptr_ + 1) % (kOtpBytes + 1);
      return b;
    }
    case K::ReadVLock: return vlock_[out_ptr_];
    case K::ReadNvLock: return nvlock_[out_ptr_] ? 0x00 : 0xFF;  // [F-13]
    default: return 0xFF;
  }
}

void Core::shift(uint8_t* data, unsigned bits, unsigned lanes, bool dtr, double sclk_hz, double t_s) {
  auto getbit = [data](unsigned pos) { return (data[pos / 8] >> (7 - pos % 8)) & 1u; };
  auto setbit = [data](unsigned pos, unsigned v) {
    const unsigned s = 7 - pos % 8;
    data[pos / 8] = static_cast<uint8_t>((data[pos / 8] & ~(1u << s)) | ((v & 1u) << s));
  };
  if (!selected_ || (lanes != 1 && lanes != 2 && lanes != 4)) {
    if (!selected_) emit(t_s, "not_selected", {{"bits", std::to_string(bits)}}, Level::Warn);
    else emit(t_s, "bad_lane_count", {{"lanes", std::to_string(lanes)}}, Level::Error), ph_ = Ph::Ignore;
    if (lanes == 1) for (unsigned i = 0; i < bits; ++i) setbit(i, 1);
    return;
  }
  sclk_hz_ = sclk_hz;
  advance(t_s);
  if (cfg_.check_clock && sclk_hz > 0.0 && sclk_hz > (dtr ? 90e6 : 133e6))
    emit(t_s, "sclk_too_fast", {{"sclk_mhz", std::to_string(sclk_hz / 1e6)},
                                {"max_mhz", dtr ? "90" : "133"}}, Level::Warn);
  const unsigned w = lanes * (dtr ? 2 : 1);
  const unsigned clocks = bits / w;
  if (bits % w)
    emit(t_s, "partial_clock", {{"bits", std::to_string(bits)}, {"lanes", std::to_string(lanes)}},
         Level::Warn);

  for (unsigned c = 0; c < clocks; ++c) {
    const double tc = sclk_hz > 0.0 ? t_s + c / sclk_hz : t_s;
    const unsigned base = c * w;
    bool drove = false;
    if (ph_ == Ph::Dummy) {
      // [DS XIP] DQ0 of the first dummy clock is the XIP confirmation bit (0 = stay in XIP).
      if (dummy_left_ == dummy_total_) xip_confirm_ = getbit(base + lanes - 1) != 0;
      if (--dummy_left_ == 0) enter_data_phase();
    } else if (ph_ == Ph::Cmd || ph_ == Ph::Addr || ph_ == Ph::DataIn || ph_ == Ph::DataOut) {
      const unsigned want_l = (ph_ == Ph::Cmd && !cmd_) ? (protocol() == Protocol::Quad ? 4
                                                           : protocol() == Protocol::Dual ? 2 : 1)
                                                        : lanes_for(ph_);
      const bool want_dtr = (ph_ == Ph::Cmd && !cmd_) ? dtr_protocol() : dtr_for(ph_);
      if (lanes != want_l || dtr != want_dtr) {
        emit(tc, "io_width_mismatch", {{"phase", ph_ == Ph::Cmd ? "command" : ph_ == Ph::Addr ? "address" : "data"},
                                       {"expected_lanes", std::to_string(want_l)},
                                       {"expected_dtr", want_dtr ? "1" : "0"},
                                       {"lanes", std::to_string(lanes)}, {"dtr", dtr ? "1" : "0"}},
             Level::Warn);
        ph_ = Ph::Ignore;
      } else {
        for (unsigned k = 0; k < w; ++k) {
          const unsigned pos = base + k;
          switch (ph_) {
            case Ph::Cmd:
              shreg_ = (shreg_ << 1) | getbit(pos);
              if (++ph_bits_ == 8) start_command(tc);
              break;
            case Ph::Addr:
              shreg_ = (shreg_ << 1) | getbit(pos);
              if (++ph_bits_ == addr_bytes_ * 8) {
                addr_ = shreg_;
                shreg_ = 0;
                ph_bits_ = 0;
                after_address(tc);
              }
              break;
            case Ph::DataIn:
              in_byte_ = static_cast<uint8_t>((in_byte_ << 1) | getbit(pos));
              if (++in_bits_ == 8) {
                din_.push_back(in_byte_);
                in_bits_ = 0;
                ++out_count_;  // counts every byte received
                // [F-12] PAGE PROGRAM keeps the last 256 bytes
                if (cmd_->kind == K::Program && din_.size() >= 2 * kPageBytes)
                  din_.erase(din_.begin(), din_.end() - kPageBytes);
              }
              break;
            case Ph::DataOut:
              if (out_bits_ == 0) {
                out_byte_ = next_out_byte(tc);
                out_bits_ = 8;
              }
              setbit(pos, (out_byte_ >> --out_bits_) & 1u);
              drove = true;
              break;
            default:
              break;  // a phase ended inside this clock (only at a clock boundary)
          }
        }
      }
    }
    if (!drove && lanes == 1)
      for (unsigned k = 0; k < w; ++k) setbit(base + k, 1);  // MISO not driven (SP4)
  }
}

void Core::deselect(double t_s) {
  if (!selected_) return;
  advance(t_s);
  selected_ = false;
  bool complete = false;
  switch (ph_) {
    case Ph::Done: complete = true; break;
    case Ph::DataOut: complete = true; break;
    case Ph::Dummy: complete = is_read(cmd_->kind); break;  // read stopped before any data
    case Ph::DataIn:
      complete = in_bits_ == 0 && din_.size() >= data_bytes_needed(cmd_->kind);
      break;
    case Ph::Cmd:
      if (ph_bits_ == 0) return;  // S# toggled without clocks (SP6 end marker)
      break;
    case Ph::Addr:
      if (from_xip_ && ph_bits_ == 0) return;  // XIP armed, no clocks
      break;
    default: break;
  }
  if (!complete) {
    if (ph_ != Ph::Ignore)
      emit(t_s, "incomplete_command", {{"opcode", cmd_ ? hex(cmd_->op) : std::string("-")},
                                       {"phase", ph_ == Ph::Cmd ? "command" : ph_ == Ph::Addr ? "address"
                                                 : ph_ == Ph::Dummy ? "dummy" : "data"}},
           Level::Warn);
    if (cmd_ && cmd_->kind != K::ResetEnable) reset_enabled_ = false;
    ph_ = Ph::Done;
    return;
  }
  execute(t_s);
  if (cmd_->kind != K::ResetEnable) reset_enabled_ = false;
  ph_ = Ph::Done;
}

void Core::execute(double t_s) {
  const Cmd& c = *cmd_;
  if (needs_wel(c.kind) && !wel_) {
    emit(t_s, "write_enable_missing", {{"opcode", hex(c.op)}, {"command", c.name}}, Level::Warn);
    return;
  }
  auto protection_error = [&](uint8_t which, uint32_t a) {
    fsr_err_ |= which | fsr::kProtection;  // [DS] WEL stays set
    emit(t_s, "protection_error", {{"command", c.name}, {"address", hex(a, 7)}}, Level::Warn);
  };
  switch (c.kind) {
    case K::ReadArray: {
      emit(t_s, "read", {{"command", c.name}, {"address", hex(effective_address(), 7)},
                         {"bytes", std::to_string(out_count_)}}, Level::Debug);
      if (c.vcr_dummy && dummy_total_ > 0) {
        const uint8_t before = xip_cmd_;
        xip_cmd_ = (!(vcr_ & 0x08) && !xip_confirm_) ? c.op : 0;
        if (xip_cmd_ != before)
          emit(t_s, "xip", {{"active", xip_cmd_ ? "1" : "0"}, {"command", c.name}});
      } else if (from_xip_) {
        xip_cmd_ = 0;
      }
      break;
    }
    case K::WriteEnable: wel_ = true; break;
    case K::WriteDisable: wel_ = false; break;
    case K::ClearFsr: fsr_err_ = 0; break;
    case K::Enter4b:
    case K::Exit4b:
      four_byte_ = c.kind == K::Enter4b;
      emit(t_s, "address_mode", {{"bytes", four_byte_ ? "4" : "3"}});
      break;
    case K::EnterQuad:
    case K::ExitQuad:
      // [F-7] 35h clears EVCR bit 7, F5h sets bits 7 and 6 (back to extended SPI).
      evcr_ = c.kind == K::EnterQuad ? (evcr_ & 0x7F) : (evcr_ | 0xC0);
      emit(t_s, "protocol", {{"protocol", protocol_name(protocol())}});
      break;
    case K::EnterDpd:
      dpd_at_ = t_s + dur_.enter_dpd;
      advance(t_s);
      break;
    case K::ReleaseDpd:
      if (dpd_ || dpd_at_ >= 0.0) {
        dpd_ = false;
        dpd_at_ = -1.0;
        wake_at_ = t_s + dur_.release_dpd;
        advance(t_s);
      }
      break;
    case K::ResetEnable: reset_enabled_ = true; break;
    case K::ResetMemory:
      if (reset_enabled_) do_reset(t_s, "software");
      else emit(t_s, "command_ignored", {{"opcode", hex(c.op)}, {"command", c.name},
                                         {"reason", "reset_not_enabled"}}, Level::Warn);
      break;
    case K::WriteSr: {
      if ((sr_nv_ & sr::kSrwd) && !wp_n_ && protocol() == Protocol::Extended) {
        // [DS] SRWD = 1 and W# low: WRITE STATUS REGISTER is not executed [F-9]
        emit(t_s, "status_write_protected", {{"value", hex(din_[0])}}, Level::Warn);
        break;
      }
      Op op = make_op(K::WriteSr);
      op.value = din_[0];
      start_op(std::move(op), dur_.write_status, t_s);
      break;
    }
    case K::WriteNvcr: {
      Op op = make_op(K::WriteNvcr);
      op.value = static_cast<uint16_t>(din_[0] | (din_[1] << 8));  // [F-8] LSB first
      start_op(std::move(op), dur_.write_nvcr, t_s);
      break;
    }
    case K::WriteVcr:
      vcr_ = din_[0] & 0xFB;  // bit 2 reserved 0
      wel_ = false;
      emit(t_s, "register_write", {{"register", "vcr"}, {"value", hex(vcr_)}}, Level::Debug);
      if (vcr_ & 0x08) xip_cmd_ = 0;
      break;
    case K::WriteEvcr: {
      const Protocol before = protocol();
      evcr_ = din_[0] | 0x08;  // bit 3 reserved 1
      wel_ = false;
      emit(t_s, "register_write", {{"register", "evcr"}, {"value", hex(evcr_)}}, Level::Debug);
      if (protocol() != before) emit(t_s, "protocol", {{"protocol", protocol_name(protocol())}});
      break;
    }
    case K::WriteEar:
      ear_ = din_[0] & 0x01;  // A[31:25] reserved [DS Table 12]
      wel_ = false;
      emit(t_s, "register_write", {{"register", "ear"}, {"value", hex(ear_)}}, Level::Debug);
      break;
    case K::Program: {
      const uint32_t a = effective_address();
      const uint32_t page = a & ~(kPageBytes - 1);
      if (range_protected(page, kPageBytes)) { protection_error(fsr::kProgram, a); break; }
      if (range_in_suspended_erase(page, kPageBytes)) { protection_error(fsr::kProgram, a); break; }  // [F-18]
      Op op = make_op(K::Program);
      op.addr = a;
      op.data.assign(din_.end() - std::min<size_t>(din_.size(), kPageBytes), din_.end());
      op.len = static_cast<uint32_t>(op.data.size());
      if (out_count_ > kPageBytes)
        emit(t_s, "program_page_overflow", {{"address", hex(a, 7)}, {"bytes", std::to_string(out_count_)}},
             Level::Warn);
      start_op(std::move(op), dur_.page_program, t_s);
      break;
    }
    case K::ProgramOtp: {
      const uint32_t a = effective_address() % (kOtpBytes + 1);
      if (!(otp_[kOtpBytes] & 1)) { protection_error(fsr::kProgram, a); break; }  // [F-15]
      Op op = make_op(K::ProgramOtp);
      op.addr = a;
      op.data.assign(din_.begin(), din_.begin() + std::min<size_t>(din_.size(), kOtpBytes + 1));
      start_op(std::move(op), dur_.page_program, t_s);
      break;
    }
    case K::Erase4k:
    case K::Erase32k:
    case K::Erase64k: {
      const uint32_t size = c.kind == K::Erase4k ? kSub4Bytes : c.kind == K::Erase32k ? kSub32Bytes : kSectorBytes;
      const uint32_t a = effective_address() & ~(size - 1);
      if (range_protected(a, size)) { protection_error(fsr::kErase, a); break; }
      Op op = make_op(c.kind);
      op.addr = a;
      op.len = size;
      start_op(std::move(op), c.kind == K::Erase4k ? dur_.erase_4k
                              : c.kind == K::Erase32k ? dur_.erase_32k : dur_.erase_64k, t_s);
      break;
    }
    case K::BulkErase: {
      // [DS] executes only when no sector is protected (BP bits 0) [F-13: lock bits too]
      if (range_protected(0, kSizeBytes)) { protection_error(fsr::kErase, 0); break; }
      Op op = make_op(K::BulkErase);
      op.addr = 0;
      op.len = kSizeBytes;
      start_op(std::move(op), dur_.bulk_erase, t_s);
      break;
    }
    case K::Suspend:
      if (active_ && is_program_or_erase(active_->kind) && !suspend_pending()) {
        suspend_at_ = t_s + dur_.suspend_latency;
        advance(t_s);
      }
      break;
    case K::Resume: {
      std::optional<Op>& s = susp_prog_ ? susp_prog_ : susp_erase_;
      if (s && !active_) {
        Op op = std::move(*s);
        s.reset();
        op.end_s = t_s + op.remaining_s;
        emit(t_s, "resumed", {{"operation", is_erase(op.kind) ? "erase" : "program"}});
        active_ = std::move(op);
        advance(t_s);
      }
      break;
    }
    case K::WriteVLock: {
      const uint32_t s = effective_address() / kSectorBytes;
      if (vlock_[s] & 2) {  // lock down: unchanged until power-up [F-13]
        fsr_err_ |= fsr::kProtection;
        emit(t_s, "protection_error", {{"command", c.name}, {"sector", std::to_string(s)}}, Level::Warn);
        break;
      }
      vlock_[s] = din_[0] & 0x03;
      wel_ = false;
      emit(t_s, "volatile_lock", {{"sector", std::to_string(s)}, {"value", hex(vlock_[s])}}, Level::Debug);
      break;
    }
    case K::WriteNvLock: {
      Op op = make_op(K::WriteNvLock);
      op.addr = effective_address() & ~(kSectorBytes - 1);
      start_op(std::move(op), dur_.page_program, t_s);
      break;
    }
    case K::EraseNvLock: start_op(make_op(K::EraseNvLock), dur_.erase_64k, t_s); break;
    default: break;  // other reads: nothing to do at S# high
  }
}

// ============================================================================ pins =====
void Core::set_reset_n(bool level, double t_s) {
  if (!level && !reset_low_) {
    reset_low_ = true;
    if (selected_) ph_ = Ph::Ignore;
    do_reset(t_s, "reset_pin");
    xip_cmd_ = 0;  // re-armed from the NVCR when RESET# rises
  } else if (level && reset_low_) {
    reset_low_ = false;
    apply_nvcr_defaults();
  }
}

void Core::set_hold_n(bool level, double t_s) {
  if (level == hold_n_) return;
  hold_n_ = level;
  // [F-20] HOLD# is only reported: frame-level transfers cannot be paused mid-way.
  if (protocol() == Protocol::Extended && (evcr_ & 0x10))
    emit(t_s, "hold", {{"active", level ? "0" : "1"}}, Level::Warn);
}

// ============================================================================ back door ==
std::vector<uint8_t> Core::transfer(const std::vector<uint8_t>& mosi, double t_s, double sclk_hz) {
  std::vector<uint8_t> buf = mosi;
  select(t_s);
  shift(buf.data(), static_cast<unsigned>(buf.size() * 8), 1, false, sclk_hz, t_s);
  deselect(sclk_hz > 0.0 ? t_s + buf.size() * 8 / sclk_hz : t_s);
  return buf;
}

void Core::poke(uint32_t addr, const uint8_t* src, size_t n) {
  for (size_t i = 0; i < n; ++i) mem_[(addr + i) % kSizeBytes] = src[i];
}

void Core::fill(uint8_t value) { std::fill(mem_.begin(), mem_.end(), value); }

void Core::load_image(const std::string& path, uint32_t offset) {
  std::ifstream f(path, std::ios::binary);
  if (!f) throw std::runtime_error("mt25ql256: cannot open image '" + path + "'");
  std::vector<uint8_t> buf((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
  if (offset >= kSizeBytes || buf.size() > kSizeBytes - offset)
    throw std::runtime_error("mt25ql256: image '" + path + "' does not fit at offset " + hex(offset, 7));
  std::copy(buf.begin(), buf.end(), mem_.begin() + offset);
}

void Core::save_state(const std::string& path) const {
  std::ofstream f(path, std::ios::binary);
  if (!f) throw std::runtime_error("mt25ql256: cannot write '" + path + "'");
  f.write(reinterpret_cast<const char*>(mem_.data()), static_cast<std::streamsize>(mem_.size()));
  std::ofstream nv(path + ".nv");
  nv << "status_nv " << static_cast<unsigned>(sr_nv_) << "\n";
  nv << "nvcr " << nvcr_ << "\n";
  nv << "otp";
  for (uint8_t b : otp_) nv << ' ' << static_cast<unsigned>(b);
  nv << "\nnvlock";
  for (uint32_t s = 0; s < kSectors; ++s)
    if (nvlock_[s]) nv << ' ' << s;
  nv << "\n";
}

bool Core::load_state(const std::string& path) {
  std::ifstream f(path, std::ios::binary);
  if (!f) return false;
  std::vector<uint8_t> buf((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
  if (buf.size() != kSizeBytes)
    throw std::runtime_error("mt25ql256: state file '" + path + "' is not 32 MiB");
  mem_ = std::move(buf);
  std::ifstream nv(path + ".nv");
  std::string line;
  while (std::getline(nv, line)) {
    std::istringstream is(line);
    std::string key;
    is >> key;
    unsigned v;
    if (key == "status_nv" && is >> v) sr_nv_ = static_cast<uint8_t>(v) & sr::kNvMask;
    else if (key == "nvcr" && is >> v) nvcr_ = static_cast<uint16_t>(v);
    else if (key == "otp") { for (unsigned i = 0; i <= kOtpBytes && is >> v; ++i) otp_[i] = static_cast<uint8_t>(v); }
    else if (key == "nvlock") { while (is >> v) if (v < kSectors) nvlock_[v] = true; }
  }
  apply_nvcr_defaults();
  return true;
}

}  // namespace dt::memory::mt25ql256
