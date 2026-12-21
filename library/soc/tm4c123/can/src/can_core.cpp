// SPDX-License-Identifier: Apache-2.0
#include "dt/soc/tm4c123/can/can_core.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace dt::soc::tm4c123::can {

namespace {
std::string hex(uint32_t v, int digits = 4) {
  char b[16];
  std::snprintf(b, sizeof b, "0x%0*X", digits, v);
  return b;
}
}  // namespace

Core::Core(const Config& cfg) : cfg_(cfg), sysclk_hz_(cfg.sysclk_hz), pub_("can" + std::to_string(cfg.index)) {}

void Core::emit(Ps t, const std::string& type, std::map<std::string, std::string> d, dt::obs::Level l) {
  if (pub_.enabled(l)) pub_.emit(to_s(t), type, std::move(d), l);
}

void Core::reset(Ps now) {
  ctl_ = RESET_CTL; sts_ = 0; bit_ = RESET_BIT; tst_ = 0; brpe_ = 0;
  tec_ = rec_ = 0;
  if_[0] = IfRegs{}; if_[1] = IfRegs{};
  status_int_ = false;
  // Message RAM is not cleared by a reset [C-1]; TivaWare CANInit clears it.
  tx_obj_ = 0; participating_ = flagged_ = false;
  recover_at_ = lb_end_ = kNever; lb_obj_ = 0;
  emit(now, "reset", {});
  update_candidate(now);
  update_irq(now);
}

void Core::set_sysclk_hz(double hz, Ps now) {
  if (hz == sysclk_hz_) return;
  sysclk_hz_ = hz;
  emit(now, "clock_change", {{"sysclk_hz", std::to_string(hz)}, {"bitrate", std::to_string(bitrate())}});
  update_candidate(now);  // frame bit time changes
}

double Core::sample_point() const {
  const unsigned tq = tq_per_bit();
  return tq ? (2.0 + ((bit_ & BIT_TSEG1_M) >> BIT_TSEG1_S)) / tq : 0.0;
}

// ---------------------------------------------------------------------------------
bool Core::has_register(uint32_t off) const {
  if (off <= BRPE) return (off & 3) == 0;
  for (uint32_t b : {IF1CRQ, IF2CRQ})
    if (off >= b && off <= b + IF_DB2) return (off & 3) == 0;
  switch (off) {
    case TXRQ1: case TXRQ2: case NWDA1: case NWDA2: case MSG1INT: case MSG2INT: case MSG1VAL: case MSG2VAL:
      return true;
    default: return false;
  }
}

uint32_t Core::int_id() const {
  if (status_int_) return INT_STATUS;
  for (unsigned i = 0; i < kObjects; ++i)
    if (obj_[i].mctl & MCTL_INTPND) return i + 1;
  return 0;
}

uint32_t Core::peek(uint32_t off) const {
  auto bits16 = [this](unsigned first, auto pred) {
    uint32_t v = 0;
    for (unsigned i = 0; i < 16; ++i) if (pred(obj_[first + i])) v |= 1u << i;
    return v;
  };
  switch (off) {
    case CTL: return ctl_;
    case STS: return sts_;
    case ERR: return (tec_ > 255 ? 255 : tec_) | (std::min(rec_, 127u) << ERR_REC_S) | (rec_ >= 128 ? uint32_t(ERR_RP) : 0u);
    case BIT: return bit_;
    case INT: return int_id();
    case TST: return (ctl_ & CTL_TEST) ? (tst_ | TST_RX) : 0;  // CANnRX idle = recessive [C-9]
    case BRPE: return brpe_;
    case TXRQ1: return bits16(0, [](const MsgObject& o) { return o.has(MCTL_TXRQST); });
    case TXRQ2: return bits16(16, [](const MsgObject& o) { return o.has(MCTL_TXRQST); });
    case NWDA1: return bits16(0, [](const MsgObject& o) { return o.has(MCTL_NEWDAT); });
    case NWDA2: return bits16(16, [](const MsgObject& o) { return o.has(MCTL_NEWDAT); });
    case MSG1INT: return bits16(0, [](const MsgObject& o) { return o.has(MCTL_INTPND); });
    case MSG2INT: return bits16(16, [](const MsgObject& o) { return o.has(MCTL_INTPND); });
    case MSG1VAL: return bits16(0, [](const MsgObject& o) { return o.msgval(); });
    case MSG2VAL: return bits16(16, [](const MsgObject& o) { return o.msgval(); });
    default: break;
  }
  for (unsigned n = 0; n < 2; ++n) {
    const uint32_t b = n ? IF2CRQ : IF1CRQ;
    if (off < b || off > b + IF_DB2) continue;
    const IfRegs& r = if_[n];
    switch (off - b) {
      case IF_CRQ: return r.crq;  // BUSY never set: transfers complete at once [C-2]
      case IF_CMSK: return r.cmsk;
      case IF_MSK1: return r.msk1;
      case IF_MSK2: return r.msk2;
      case IF_ARB1: return r.arb1;
      case IF_ARB2: return r.arb2;
      case IF_MCTL: return r.mctl;
      case IF_DA1: return r.d[0];
      case IF_DA2: return r.d[1];
      case IF_DB1: return r.d[2];
      case IF_DB2: return r.d[3];
      default: return 0;
    }
  }
  return 0;
}

uint32_t Core::read(uint32_t off, Ps now) {
  const uint32_t v = peek(off);
  if (off == STS && status_int_) {
    status_int_ = false;  // reading CANSTS clears the status interrupt (MEM)
    update_irq(now);
  }
  return v;
}

void Core::write(uint32_t off, uint32_t v, Ps now) {
  emit(now, "register_write", {{"offset", hex(off, 3)}, {"value", hex(v)}}, dt::obs::Level::Debug);
  switch (off) {
    case CTL: write_ctl(v, now); return;
    case STS: sts_ = (sts_ & ~STS_SW_MASK) | (v & STS_SW_MASK); return;
    case BIT:
    case BRPE:
      if ((ctl_ & (CTL_INIT | CTL_CCE)) != (CTL_INIT | CTL_CCE)) {
        emit(now, "config_ignored", {{"register", off == BIT ? "CANBIT" : "CANBRPE"},
                                     {"reason", "INIT and CCE must both be set"}}, dt::obs::Level::Warn);
        return;
      }
      if (off == BIT) bit_ = v & BIT_MASK; else brpe_ = v & 0xF;
      return;
    case TST:
      if (!(ctl_ & CTL_TEST)) { emit(now, "config_ignored", {{"register", "CANTST"}, {"reason", "CTL.TEST = 0"}}, dt::obs::Level::Warn); return; }
      tst_ = v & TST_MASK;
      if (tst_ & TST_BASIC) emit(now, "unsupported_feature", {{"feature", "basic mode"}}, dt::obs::Level::Warn);
      if (tst_ & TST_TX_M) emit(now, "unsupported_feature", {{"feature", "CANnTX pin control (TST.TX)"}}, dt::obs::Level::Warn);
      update_candidate(now);
      return;
    case ERR: case INT: case TXRQ1: case TXRQ2: case NWDA1: case NWDA2:
    case MSG1INT: case MSG2INT: case MSG1VAL: case MSG2VAL:
      return;  // read only
    default: break;
  }
  for (unsigned n = 0; n < 2; ++n) {
    const uint32_t b = n ? IF2CRQ : IF1CRQ;
    if (off < b || off > b + IF_DB2) continue;
    IfRegs& r = if_[n];
    switch (off - b) {
      case IF_CRQ: r.crq = v & CRQ_MNUM_M; transfer(n, r.crq, now); return;
      case IF_CMSK: r.cmsk = v & 0xFF; return;
      case IF_MSK1: r.msk1 = v & 0xFFFF; return;
      case IF_MSK2: r.msk2 = v & MSK2_WMASK; return;
      case IF_ARB1: r.arb1 = v & 0xFFFF; return;
      case IF_ARB2: r.arb2 = v & 0xFFFF; return;
      case IF_MCTL: r.mctl = v & MCTL_WMASK; return;
      case IF_DA1: r.d[0] = v & 0xFFFF; return;
      case IF_DA2: r.d[1] = v & 0xFFFF; return;
      case IF_DB1: r.d[2] = v & 0xFFFF; return;
      case IF_DB2: r.d[3] = v & 0xFFFF; return;
      default: return;
    }
  }
}

void Core::write_ctl(uint32_t v, Ps now) {
  const uint32_t old = ctl_;
  ctl_ = v & CTL_MASK;
  if ((old & CTL_TEST) && !(ctl_ & CTL_TEST)) tst_ = 0;  // leaving test mode clears CANTST (MEM)
  if (!(old & CTL_INIT) && (ctl_ & CTL_INIT)) {
    emit(now, "init", {{"state", "enter"}});
    lb_end_ = kNever; lb_obj_ = 0;
  }
  if ((old & CTL_INIT) && !(ctl_ & CTL_INIT)) {
    const double tb = bit_time_s();
    if (bus_off()) {
      // Recovery: 128 occurrences of 11 recessive bits (bus assumed idle) [C-6].
      recover_at_ = now + to_ps(128 * 11 * tb);
      emit(now, "bus_off_recovery_start", {{"until_s", std::to_string(to_s(recover_at_))}});
    } else {
      sync_at_ = now + to_ps(11 * tb);  // bus integration [C-5]
    }
    char sp[16];
    std::snprintf(sp, sizeof sp, "%.1f", 100.0 * sample_point());
    emit(now, "bit_timing", {{"bitrate", std::to_string(bitrate())}, {"prescaler", std::to_string(prescaler())},
                             {"tq_per_bit", std::to_string(tq_per_bit())}, {"sample_point_pct", sp},
                             {"sysclk_hz", std::to_string(sysclk_hz_)}});
    if (tb <= 0) emit(now, "invalid_bit_timing", {{"reason", "system clock is 0"}}, dt::obs::Level::Warn);
  }
  update_candidate(now);
  update_irq(now);
}

// ---------------------------------------------------------------------------------
void Core::transfer(unsigned ifn, uint32_t mnum, Ps now) {
  unsigned n = mnum & 0x1F;  // 0 -> 32, 0x21..0x3F -> 1..31 (MEM)
  if (n == 0) n = 32;
  if ((mnum & CRQ_MNUM_M) > 32 || (mnum & CRQ_MNUM_M) == 0)
    emit(now, "invalid_message_number", {{"mnum", std::to_string(mnum)}, {"used", std::to_string(n)}}, dt::obs::Level::Warn);
  IfRegs& r = if_[ifn];
  MsgObject& o = obj_[n - 1];
  const uint32_t c = r.cmsk;
  if (c & CMSK_WRNRD) {
    if (c & CMSK_MASK) { o.msk1 = static_cast<uint16_t>(r.msk1); o.msk2 = static_cast<uint16_t>(r.msk2); }
    if (c & CMSK_ARB) { o.arb1 = static_cast<uint16_t>(r.arb1); o.arb2 = static_cast<uint16_t>(r.arb2); }
    if (c & CMSK_CONTROL) o.mctl = static_cast<uint16_t>(r.mctl);
    if (c & CMSK_TXRQST) o.mctl |= MCTL_TXRQST;  // overrides MCTL.TXRQST (MEM)
    if (c & CMSK_DATAA) for (int i = 0; i < 2; ++i) { o.data[2 * i] = r.d[i] & 0xFF; o.data[2 * i + 1] = (r.d[i] >> 8) & 0xFF; }
    if (c & CMSK_DATAB) for (int i = 2; i < 4; ++i) { o.data[2 * i] = r.d[i] & 0xFF; o.data[2 * i + 1] = (r.d[i] >> 8) & 0xFF; }
  } else {
    if (c & CMSK_MASK) { r.msk1 = o.msk1; r.msk2 = o.msk2; }
    if (c & CMSK_ARB) { r.arb1 = o.arb1; r.arb2 = o.arb2; }
    if (c & CMSK_CONTROL) r.mctl = o.mctl;  // shows NEWDAT/INTPND before they are cleared (MEM)
    if (c & CMSK_DATAA) for (int i = 0; i < 2; ++i) r.d[i] = o.data[2 * i] | (o.data[2 * i + 1] << 8);
    if (c & CMSK_DATAB) for (int i = 2; i < 4; ++i) r.d[i] = o.data[2 * i] | (o.data[2 * i + 1] << 8);
    if (c & CMSK_CLRINTPND) o.mctl &= ~MCTL_INTPND;
    if (c & CMSK_NEWDAT) o.mctl &= ~MCTL_NEWDAT;
  }
  if (pub_.enabled(dt::obs::Level::Trace))
    emit(now, "if_transfer", {{"if", std::to_string(ifn + 1)}, {"object", std::to_string(n)},
                              {"dir", (c & CMSK_WRNRD) ? "write" : "read"}, {"cmsk", hex(c, 2)}},
         dt::obs::Level::Trace);
  update_candidate(now);
  update_irq(now);
}

// ---------------------------------------------------------------------------------
bool Core::active(Ps now) const {
  return !(ctl_ & CTL_INIT) && !bus_off() && now >= sync_at_ && bit_time_s() > 0;
}

bool Core::can_send() const {
  return !(ctl_ & CTL_INIT) && !bus_off() && bit_time_s() > 0 && (loopback() || !silent());
}

unsigned Core::best_tx_object() const {
  for (unsigned i = 0; i < kObjects; ++i)
    if (obj_[i].msgval() && obj_[i].has(MCTL_TXRQST)) return i + 1;
  return 0;
}

CanFrame Core::frame_from(unsigned n) const {
  const MsgObject& o = obj_[n - 1];
  CanFrame f;
  f.ide = o.xtd();
  f.id = o.id() & (f.ide ? 0x1FFFFFFFu : 0x7FFu);
  f.rtr = !o.dir_tx();  // receive object with TXRQST sends a remote frame
  f.dlc = o.dlc();
  std::copy(o.data.begin(), o.data.end(), f.data.begin());
  f.bit_time_s = bit_time_s();
  return f;
}

void Core::update_candidate(Ps now) {
  const unsigned best = can_send() ? best_tx_object() : 0;
  if (loopback()) {
    if (offered_obj_) {
      offered_obj_ = 0;
      if (on_offer) on_offer(false, offered_frame_, false, now);
    }
    if (best && lb_end_ == kNever) {
      lb_obj_ = best;
      lb_frame_ = frame_from(best);
      lb_end_ = std::max(now, sync_at_) + to_ps(lb_frame_.bits_ok() * lb_frame_.bit_time_s);
    }
    return;
  }
  if (!best) {
    if (offered_obj_) {
      offered_obj_ = 0;
      if (on_offer) on_offer(false, offered_frame_, false, now);
    }
    return;
  }
  const CanFrame f = frame_from(best);
  const bool passive = error_passive();
  if (best == offered_obj_ && f == offered_frame_ && f.bit_time_s == offered_frame_.bit_time_s &&
      passive == offered_passive_)
    return;
  offered_obj_ = best;
  offered_frame_ = f;
  offered_passive_ = passive;
  if (on_offer) on_offer(true, f, passive, std::max(now, sync_at_));
}

// ---------------------------------------------------------------------------------
NodeReply Core::query(const CanFrame& f, Ps start) {
  participating_ = flagged_ = false;
  flag_err_ = FrameError::None;
  NodeReply r;
  if (!active(start) || loopback()) return r;  // loopback: CANnRX disconnected (MEM)
  participating_ = true;
  if (f.fdf) {  // CAN 2.0 controller: the FDF bit (r0 recessive) is a form error (K9)
    flagged_ = true;
    flag_err_ = FrameError::Form;
    r.error = true;
    r.error_active = !error_passive();
    r.err = FrameError::Form;
    emit(start, "fd_frame_seen", {{"frame", f.to_string()}}, dt::obs::Level::Warn);
    return r;
  }
  const double mine = bit_time_s();
  if (f.bit_time_s <= 0 || std::fabs(mine - f.bit_time_s) > cfg_.bitrate_tolerance * f.bit_time_s) {
    flagged_ = true;
    flag_err_ = FrameError::Stuff;
    r.error = true;
    r.error_active = !error_passive();
    r.err = FrameError::Stuff;
    emit(start, "bitrate_mismatch", {{"own_bitrate", std::to_string(bitrate())},
                                     {"frame_bitrate", std::to_string(f.bit_time_s > 0 ? 1.0 / f.bit_time_s : 0.0)}},
         dt::obs::Level::Warn);
    return r;
  }
  r.ack = !silent();
  return r;
}

void Core::frame_start(const CanFrame& f, bool own, bool lost, Ps start) {
  if (own) { tx_obj_ = offered_obj_; return; }
  if (lost && offered_obj_) {
    emit(start, "arbitration_lost", {{"object", std::to_string(offered_obj_)}, {"to", f.to_string()}},
         dt::obs::Level::Debug);
    if (ctl_ & CTL_DAR) {  // no retransmission after lost arbitration [C-7]
      obj_[offered_obj_ - 1].mctl &= ~MCTL_TXRQST;
      offered_obj_ = 0;
      if (on_offer) on_offer(false, offered_frame_, false, start);
    }
  }
}

void Core::frame_end(const CanFrame& f, const FrameOutcome& o, bool own, Ps now) {
  if (own) {
    offered_obj_ = 0;  // the bus removed our offer (K order)
    own_done(o.ok, o.tx_error, now);
  } else if (participating_) {
    participating_ = false;
    if (flagged_) rx_done(f, false, flag_err_, now);
    else rx_done(f, o.ok, o.rx_error, now);
  }
  update_candidate(now);
  update_irq(now);
}

void Core::own_done(bool ok, FrameError err, Ps now) {
  const unsigned n = tx_obj_;
  tx_obj_ = 0;
  if (ok) {
    if (tec_ > 0) --tec_;
    sts_ |= STS_TXOK;
    set_lec(FrameError::None);
    ++n_tx_;
    if (n) {
      MsgObject& o = obj_[n - 1];
      o.mctl &= ~MCTL_TXRQST;
      if (o.dir_tx()) o.mctl &= ~MCTL_NEWDAT;
      if (o.has(MCTL_TXIE)) o.mctl |= MCTL_INTPND;
    }
    emit(now, "tx_frame", {{"object", std::to_string(n)}, {"frame", n ? frame_from(n).to_string() : "?"}});
  } else {
    // Exception: an error-passive transmitter does not count an ACK error (CAN 2.0).
    if (!(err == FrameError::Ack && error_passive())) tec_ += 8;
    set_lec(err);
    if ((ctl_ & CTL_DAR) && n) obj_[n - 1].mctl &= ~MCTL_TXRQST;  // single shot
    emit(now, "tx_error", {{"object", std::to_string(n)}, {"lec", dt::can::error_name(err)},
                           {"tec", std::to_string(tec_)}}, dt::obs::Level::Warn);
  }
  if (ctl_ & CTL_SIE) status_int_ = true;
  update_error_state(now);
}

void Core::rx_done(const CanFrame& f, bool ok, FrameError err, Ps now) {
  if (ok) {
    if (rec_ > 127) rec_ = 120; else if (rec_ > 0) --rec_;
    sts_ |= STS_RXOK;
    set_lec(FrameError::None);
    ++n_rx_;
    receive(f, now);
  } else {
    if (rec_ < 255) ++rec_;
    set_lec(err);
    emit(now, "rx_error", {{"lec", dt::can::error_name(err)}, {"rec", std::to_string(rec_)}}, dt::obs::Level::Warn);
  }
  if (ctl_ & CTL_SIE) status_int_ = true;
  update_error_state(now);
}

void Core::update_error_state(Ps now) {
  const uint32_t old = sts_;
  const bool ewarn = tec_ >= 96 || rec_ >= 96;
  const bool epass = tec_ >= 128 || rec_ >= 128;
  const bool boff = tec_ > 255;
  sts_ = (sts_ & ~(STS_EWARN | STS_EPASS)) | (ewarn ? uint32_t(STS_EWARN) : 0u) | (epass ? uint32_t(STS_EPASS) : 0u);
  if (boff && !(old & STS_BOFF)) {
    sts_ |= STS_BOFF;
    ctl_ |= CTL_INIT;  // bus-off sets INIT (MEM)
    lb_end_ = kNever;
    emit(now, "bus_off", {{"tec", std::to_string(tec_)}}, dt::obs::Level::Error);
  }
  if ((old ^ sts_) & STS_EPASS) emit(now, epass ? "error_passive" : "error_active", {{"tec", std::to_string(tec_)}, {"rec", std::to_string(rec_)}}, dt::obs::Level::Warn);
  if ((old ^ sts_) & STS_EWARN) emit(now, "error_warning", {{"state", ewarn ? "set" : "clear"}}, dt::obs::Level::Warn);
  if (((old ^ sts_) & (STS_EWARN | STS_BOFF)) && (ctl_ & CTL_EIE)) status_int_ = true;
}

// ---------------------------------------------------------------------------------
bool Core::matches(const MsgObject& o, const CanFrame& f) const {
  // Frame identifier in ARB register image: 29-bit field ID28..ID0, standard IDs in ID28..ID18.
  const uint32_t fid = f.ide ? (f.id & 0x1FFFFFFFu) : ((f.id & 0x7FFu) << 18);
  const uint32_t oid = (uint32_t(o.arb2 & ARB2_ID_M) << 16) | o.arb1;
  uint32_t mask = 0x1FFFFFFFu;
  bool check_xtd = true;
  if (o.has(MCTL_UMASK)) {
    mask = (uint32_t(o.msk2 & MSK2_IDMSK_M) << 16) | o.msk1;
    check_xtd = o.msk2 & MSK2_MXTD;
  }
  if (!f.ide) mask &= 0x1FFC0000u;  // ID17..0 are not compared for standard frames (MEM)
  if (check_xtd && f.ide != o.xtd()) return false;
  return ((fid ^ oid) & mask) == 0;
}

bool Core::receive(const CanFrame& f, Ps now) {
  // Data frames go to receive objects (DIR=0), remote frames to transmit objects (DIR=1) [C-4].
  for (unsigned i = 0; i < kObjects; ++i) {
    MsgObject& o = obj_[i];
    if (!o.msgval() || o.dir_tx() != f.rtr || !matches(o, f)) continue;
    if (!f.rtr) {
      if (o.has(MCTL_NEWDAT) && !o.has(MCTL_EOB)) continue;  // FIFO: next buffer
      if (o.has(MCTL_NEWDAT)) {
        o.mctl |= MCTL_MSGLST;
        emit(now, "msg_lost", {{"object", std::to_string(i + 1)}}, dt::obs::Level::Warn);
      }
      // Store identifier, IDE, DLC and data (MEM).
      if (f.ide) { o.arb2 = static_cast<uint16_t>((o.arb2 & ~ARB2_ID_M) | ((f.id >> 16) & ARB2_ID_M) | ARB2_XTD); o.arb1 = f.id & 0xFFFF; }
      else { o.arb2 = static_cast<uint16_t>((o.arb2 & ~(ARB2_ID_M | ARB2_XTD)) | ((f.id << 2) & ARB2_ID_M)); o.arb1 = 0; }
      o.mctl = static_cast<uint16_t>((o.mctl & ~(MCTL_DLC_M | MCTL_TXRQST)) | f.dlc | MCTL_NEWDAT);
      for (unsigned k = 0; k < f.data_bytes(); ++k) o.data[k] = f.data[k];
      if (o.has(MCTL_RXIE)) o.mctl |= MCTL_INTPND;
      emit(now, "rx_frame", {{"object", std::to_string(i + 1)}, {"frame", f.to_string()}});
      return true;
    }
    // Remote frame on a transmit object.
    if (o.has(MCTL_RMTEN)) {
      o.mctl |= MCTL_TXRQST;
      emit(now, "remote_request", {{"object", std::to_string(i + 1)}, {"action", "auto_reply"}});
      return true;
    }
    if (o.has(MCTL_UMASK)) {
      if (f.ide) { o.arb2 = static_cast<uint16_t>((o.arb2 & ~ARB2_ID_M) | ((f.id >> 16) & ARB2_ID_M) | ARB2_XTD); o.arb1 = f.id & 0xFFFF; }
      else { o.arb2 = static_cast<uint16_t>((o.arb2 & ~(ARB2_ID_M | ARB2_XTD)) | ((f.id << 2) & ARB2_ID_M)); o.arb1 = 0; }
      if (o.has(MCTL_NEWDAT)) o.mctl |= MCTL_MSGLST;
      o.mctl = static_cast<uint16_t>((o.mctl & ~(MCTL_DLC_M | MCTL_TXRQST)) | f.dlc | MCTL_NEWDAT);
      if (o.has(MCTL_RXIE)) o.mctl |= MCTL_INTPND;
      emit(now, "remote_request", {{"object", std::to_string(i + 1)}, {"action", "stored"}});
      return true;
    }
    // DIR=1, RMTEN=0, UMASK=0: remote frame ignored by this object.
  }
  emit(now, "rx_filtered", {{"frame", f.to_string()}}, dt::obs::Level::Debug);
  return false;
}

// ---------------------------------------------------------------------------------
Ps Core::next_deadline() const { return std::min(recover_at_, lb_end_); }

void Core::advance(Ps now) {
  if (recover_at_ != kNever && now >= recover_at_) {
    recover_at_ = kNever;
    tec_ = rec_ = 0;
    sts_ &= ~STS_BOFF;
    set_lec(FrameError::Bit0);  // recovery sequences are reported as Bit0 errors (MEM)
    emit(now, "bus_off_recovered", {});
    update_error_state(now);
    if (ctl_ & CTL_EIE) status_int_ = true;
    sync_at_ = now;
  }
  if (lb_end_ != kNever && now >= lb_end_) {
    const CanFrame f = lb_frame_;
    tx_obj_ = lb_obj_;
    lb_end_ = kNever; lb_obj_ = 0;
    own_done(true, FrameError::None, now);
    rx_done(f, true, FrameError::None, now);  // own frame received through the internal loop
  }
  update_candidate(now);
  update_irq(now);
}

void Core::update_irq(Ps now) {
  const bool lvl = (ctl_ & CTL_IE) && int_id() != 0;
  if (lvl == irq_) return;
  irq_ = lvl;
  emit(now, "irq_change", {{"level", lvl ? "1" : "0"}, {"intid", hex(int_id())}}, dt::obs::Level::Debug);
  if (on_irq) on_irq(lvl);
}

int Core::attach(dt::can::BusCore& bus, const std::string& name) {
  dt::can::NodeHooks h;
  h.name = name;
  h.query = [this](const CanFrame& f, Ps s) { return query(f, s); };
  h.frame_start = [this](const CanFrame& f, bool own, bool lost, Ps s) { frame_start(f, own, lost, s); };
  h.frame_end = [this](const CanFrame& f, const FrameOutcome& o, bool own) { frame_end(f, o, own, o.end); };
  const int id = bus.attach(h);
  dt::can::BusCore* b = &bus;
  on_offer = [b, id](bool has, const CanFrame& f, bool passive, Ps at) {
    if (has) b->offer(id, f, at, passive); else b->withdraw(id);
  };
  return id;
}

}  // namespace dt::soc::tm4c123::can
