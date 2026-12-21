// SPDX-License-Identifier: Apache-2.0
// F2838x IPC channel and the C28x view of the CPU1<->CPU2 block (see ipc.hpp).
#include "dt/soc/f28388d/ipc.hpp"

namespace dt::soc::f28388d {

void IpcChannel::reset() {
  flg_[0] = flg_[1] = 0;
  for (unsigned s = 0; s < 2; ++s) com[s] = addr[s] = data[s] = reply[s] = 0;
  bootmode = bootsts = 0;
  pump = 0;
  counter_ = 0;
  frac_ = 0.0;
}

void IpcChannel::set_flags(unsigned side, uint32_t m) {
  side &= 1;
  const uint32_t rising = m & ~flg_[side];
  flg_[side] |= m;
  if (rising && on_flags) on_flags();
  auto& to = to_side[side ^ 1];
  if (!to) return;
  for (unsigned n = 0; n < 32; ++n)
    if (rising >> n & 1) to(n);
}

void IpcChannel::clear_flags(unsigned side, uint32_t m) {
  side &= 1;
  const uint32_t was = flg_[side];
  flg_[side] &= ~m;
  if (was != flg_[side] && on_flags) on_flags();
}

void IpcChannel::ack_flags(unsigned side, uint32_t m) { clear_flags(side ^ 1, m); }

void IpcChannel::advance(uint64_t ps, double hz) {
  frac_ += double(ps) * hz / double(dt::soc::c2000::kPsPerS);
  const uint64_t n = uint64_t(frac_);
  frac_ -= double(n);
  counter_ += n;
}

// ---------------------------------------------------------------- C28x view
// COM/ADDR/DATA/REPLY/BOOT words: which channel field, and which side may write it.
uint32_t* Ipc28View::data_reg(uint32_t off, unsigned& writer, const char*& name) {
  switch (off & ~1u) {
    case 0x10: writer = 0; name = "CPU1TOCPU2IPCSENDCOM"; return &ch_.com[0];
    case 0x12: writer = 0; name = "CPU1TOCPU2IPCSENDADDR"; return &ch_.addr[0];
    case 0x14: writer = 0; name = "CPU1TOCPU2IPCSENDDATA"; return &ch_.data[0];
    case 0x16: writer = 1; name = "CPU2TOCPU1IPCREPLY"; return &ch_.reply[1];
    case 0x18: writer = 1; name = "CPU2TOCPU1IPCSENDCOM"; return &ch_.com[1];
    case 0x1A: writer = 1; name = "CPU2TOCPU1IPCSENDADDR"; return &ch_.addr[1];
    case 0x1C: writer = 1; name = "CPU2TOCPU1IPCSENDDATA"; return &ch_.data[1];
    case 0x1E: writer = 0; name = "CPU1TOCPU2IPCREPLY"; return &ch_.reply[0];
    case 0x20: writer = 1; name = "CPU2TOCPU1IPCBOOTSTS"; return &ch_.bootsts;
    case 0x22: writer = 0; name = "CPU1TOCPU2IPCBOOTMODE"; return &ch_.bootmode;
    default: return nullptr;
  }
}

uint16_t Ipc28View::read(uint32_t off, const dt::soc::c2000::BusCtx& c) {
  const bool hi = off & 1;
  auto half = [hi](uint32_t v) { return uint16_t(hi ? v >> 16 : v); };
  switch (off & ~1u) {
    case 0x02: return half(ch_.flags(side_ ^ 1));   // STS: remote -> local
    case 0x08: return half(ch_.flags(side_));       // FLG: local -> remote
    case 0x0C:
      if (!hi && !c.debug) latched_ = ch_.counter();   // reading COUNTERL latches COUNTERH
      return half(uint32_t(c.debug ? ch_.counter() : latched_));
    case 0x0E: return half(uint32_t((c.debug ? ch_.counter() : latched_) >> 32));
    case 0x24: return (hi || !has_pump) ? 0 : ch_.pump;
    default: break;
  }
  unsigned w = 0;
  const char* n = nullptr;
  if (uint32_t* r = data_reg(off, w, n)) return half(*r);
  return 0;   // ACK/SET/CLR read 0, reserved words 0
}

void Ipc28View::write(uint32_t off, uint16_t v, const dt::soc::c2000::BusCtx& c) {
  const bool hi = off & 1;
  const uint32_t m = hi ? uint32_t(v) << 16 : v;
  switch (off & ~1u) {
    case 0x00: ch_.ack_flags(side_, m); return;     // ACK: clear remote -> local flags
    case 0x04: ch_.set_flags(side_, m); return;     // SET
    case 0x06: ch_.clear_flags(side_, m); return;   // CLR
    case 0x24:                                      // PUMPREQUEST: KEY 0x5A5A in 31:16
      if (!has_pump) return;
      if (!hi) { pump_lo_ = v; return; }
      if (v == 0x5A5A) ch_.pump = pump_lo_ & 3;
      return;
    default: break;
  }
  unsigned w = 0;
  const char* n = nullptr;
  uint32_t* r = data_reg(off, w, n);
  if (!r) return;
  if (w != side_ && !c.debug) {
    if (on_denied_write) on_denied_write(n);
    return;
  }
  *r = hi ? (*r & 0xFFFFu) | (uint32_t(v) << 16) : (*r & 0xFFFF0000u) | v;
}

// ---------------------------------------------------------------- CM view (side 1)
uint32_t IpcCmView::read(uint32_t off, bool debug) {
  switch (off & ~3u) {
    case 0x04: return ch_.flags(0);              // STS: CPU1 -> CM
    case 0x10: return ch_.flags(1);              // FLG: CM -> CPU1
    case 0x18:
      if (!debug) latched_ = ch_.counter();      // reading COUNTERL latches COUNTERH [A-IPC4]
      return uint32_t(debug ? ch_.counter() : latched_);
    case 0x1C: return uint32_t((debug ? ch_.counter() : latched_) >> 32);
    case 0x20: return ch_.com[0];
    case 0x24: return ch_.addr[0];
    case 0x28: return ch_.data[0];
    case 0x2C: return ch_.reply[1];
    case 0x30: return ch_.com[1];
    case 0x34: return ch_.addr[1];
    case 0x38: return ch_.data[1];
    case 0x3C: return ch_.reply[0];
    case 0x40: return ch_.bootsts;
    case 0x44: return ch_.bootmode;
    case 0x48: return pump ? *pump : 0;
    default: return 0;                           // ACK/SET/CLR read 0, reserved 0
  }
}

void IpcCmView::write(uint32_t off, uint32_t v, bool debug) {
  uint32_t* r = nullptr;
  const char* name = nullptr;
  switch (off & ~3u) {
    case 0x00: ch_.ack_flags(1, v); return;      // ACK: clear CPU1 -> CM flags
    case 0x08: ch_.set_flags(1, v); return;      // SET: CM -> CPU1
    case 0x0C: ch_.clear_flags(1, v); return;    // CLR
    case 0x48:                                   // PUMPREQUEST: KEY 0x5A5A in 31:16 [A-CMI3]
      if (pump && (v >> 16) == 0x5A5A) *pump = uint16_t(v & 3);
      return;
    case 0x2C: r = &ch_.reply[1]; break;
    case 0x30: r = &ch_.com[1]; break;
    case 0x34: r = &ch_.addr[1]; break;
    case 0x38: r = &ch_.data[1]; break;
    case 0x40: r = &ch_.bootsts; break;
    case 0x20: name = "CPU1TOCMIPCRECVCOM"; break;
    case 0x24: name = "CPU1TOCMIPCRECVADDR"; break;
    case 0x28: name = "CPU1TOCMIPCRECVDATA"; break;
    case 0x3C: name = "CPU1TOCMIPCREPLY"; break;
    case 0x44: name = "CPU1TOCMIPCBOOTMODE"; break;
    default: return;                             // STS/FLG/counter: read only
  }
  if (r) { *r = v; return; }
  if (debug) {                                   // a debugger may write CPU1's registers
    switch (off & ~3u) {
      case 0x20: ch_.com[0] = v; break;
      case 0x24: ch_.addr[0] = v; break;
      case 0x28: ch_.data[0] = v; break;
      case 0x3C: ch_.reply[0] = v; break;
      case 0x44: ch_.bootmode = v; break;
      default: break;
    }
    return;
  }
  if (on_denied_write) on_denied_write(name);
}

}  // namespace dt::soc::f28388d
