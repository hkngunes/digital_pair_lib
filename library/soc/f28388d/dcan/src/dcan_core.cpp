// SPDX-License-Identifier: Apache-2.0
#include "dt/soc/f28388d/dcan/dcan_core.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace dt::soc::f28388d::dcan {

namespace {
std::string hex(uint32_t v, int digits = 8) {
  char b[16];
  std::snprintf(b, sizeof b, "0x%0*X", digits, v);
  return b;
}
uint32_t size_mask(unsigned size) { return size >= 4 ? 0xFFFFFFFFu : ((1u << (8 * size)) - 1u); }
}  // namespace

Core::Core(const Config& cfg) : cfg_(cfg), clock_hz_(cfg.clock_hz), pub_(cfg.name) {}

void Core::emit(Ps t, const std::string& type, std::map<std::string, std::string> d, dt::obs::Level l) {
  if (pub_.enabled(l)) pub_.emit(to_s(t), type, std::move(d), l);
}

void Core::reset(Ps now) {
  soft_reset(now);
  ram_init_ = 0;
  emit(now, "reset", {});
}

// Registers back to reset values; the message RAM keeps its content [DC-5].
void Core::soft_reset(Ps now) {
  ctl_ = RESET_CTL; es_ = RESET_ES; btr_ = RESET_BTR; test_ = 0;
  glb_en_ = glb_flg_ = 0; abotr_ = 0; ip_mux_ = 0; if3_upd_ = 0;
  tec_ = rec_ = 0;
  for (auto& r : if_) r = IfRegs{};
  if_[2].cmd = 0;  // IF3OBS
  status_int_ = false;
  tx_obj_ = 0; participating_ = flagged_ = false;
  recover_at_ = abo_at_ = lb_end_ = kNever; lb_obj_ = 0;
  update_candidate(now);
  update_irq(now);
}

void Core::set_clock_hz(double hz, Ps now) {
  if (hz == clock_hz_) return;
  clock_hz_ = hz;
  emit(now, "clock_change", {{"clock_hz", std::to_string(hz)}, {"bitrate", std::to_string(bitrate())}});
  update_candidate(now);
}

double Core::sample_point() const {
  const unsigned tq = tq_per_bit();
  return tq ? (2.0 + ((btr_ & BTR_TSEG1_M) >> BTR_TSEG1_S)) / tq : 0.0;
}

// ---------------------------------------------------------------------------------
uint32_t Core::int0_id() const {
  if (status_int_) return INT_STATUS;
  for (unsigned i = 0; i < kObjects; ++i)
    if ((obj_[i].mctl & MCTL_INTPND) && !((ip_mux_ >> i) & 1u)) return i + 1;
  return 0;
}

uint32_t Core::int1_id() const {
  for (unsigned i = 0; i < kObjects; ++i)
    if ((obj_[i].mctl & MCTL_INTPND) && ((ip_mux_ >> i) & 1u)) return i + 1;
  return 0;
}

uint32_t Core::reg_peek(uint32_t off) const {
  auto bits32 = [this](auto pred) {
    uint32_t v = 0;
    for (unsigned i = 0; i < kObjects; ++i) if (pred(obj_[i])) v |= 1u << i;
    return v;
  };
  auto groups = [](uint32_t b) {  // one bit per 8 objects [DC-8]
    uint32_t g = 0;
    for (unsigned k = 0; k < 4; ++k) if ((b >> (8 * k)) & 0xFFu) g |= 1u << k;
    return g;
  };
  auto txrq = [](const MsgObject& o) { return o.has(MCTL_TXRQST); };
  auto ndat = [](const MsgObject& o) { return o.has(MCTL_NEWDAT); };
  auto ipen = [](const MsgObject& o) { return o.has(MCTL_INTPND); };
  auto mval = [](const MsgObject& o) { return o.msgval(); };
  switch (off) {
    case CTL: return ctl_;
    case ES: return es_;
    case ERRC: return std::min(tec_, 255u) | (std::min(rec_, 127u) << ERRC_REC_S) | (rec_ >= 128 ? uint32_t(ERRC_RP) : 0u);
    case BTR: return btr_;
    case INT: return int0_id() | (int1_id() << INT_INT1ID_S);
    case TEST: return (ctl_ & CTL_TEST) ? (test_ | TEST_RX) : 0;  // CANRX idle = recessive
    case PERR: return 0;                                          // no parity errors [DC-9]
    case RAM_INIT: return ram_init_;
    case GLB_INT_EN: return glb_en_;
    case GLB_INT_FLG: return glb_flg_;
    case GLB_INT_CLR: return 0;
    case ABOTR: return abotr_;
    case TXRQ_X: return groups(bits32(txrq));
    case TXRQ_21: return bits32(txrq);
    case NDAT_X: return groups(bits32(ndat));
    case NDAT_21: return bits32(ndat);
    case IPEN_X: return groups(bits32(ipen));
    case IPEN_21: return bits32(ipen);
    case MVAL_X: return groups(bits32(mval));
    case MVAL_21: return bits32(mval);
    case IP_MUX21: return ip_mux_;
    case IF3UPD: return if3_upd_;
    default: break;
  }
  if (off >= IF1CMD && off < IF3OBS + 0x18) {
    const unsigned n = (off - IF1CMD) / 0x20;
    const IfRegs& r = if_[n];
    auto data32 = [&r](unsigned b) { return uint32_t(r.d[b]) | uint32_t(r.d[b + 1]) << 8 | uint32_t(r.d[b + 2]) << 16 | uint32_t(r.d[b + 3]) << 24; };
    switch ((off - IF1CMD) % 0x20) {
      case IF_CMD: return r.cmd;  // IF1/IF2: BUSY never set, transfers complete at once [DC-4]; IF3: OBS
      case IF_MSK: return r.msk;
      case IF_ARB: return r.arb;
      case IF_MCTL: return r.mctl;
      case IF_DATA: return data32(0);
      case IF_DATB: return data32(4);
      default: return 0;
    }
  }
  return 0;
}

uint32_t Core::peek(uint32_t off, unsigned size) const {
  if (size == 0 || size > 4 || (off & 3) + size > 4 || off >= kFrameBytes) return 0;
  return (reg_peek(off & ~3u) >> (8 * (off & 3))) & size_mask(size);
}

uint32_t Core::read(uint32_t off, unsigned size, Ps now) {
  const uint32_t v = peek(off, size);
  const uint32_t reg = off & ~3u;
  const bool byte0 = (off & 3) == 0;
  if (reg == ES && byte0) {
    // Reading ES clears TXOK, RXOK, PER, sets LEC to 7 and clears the status interrupt [DC-2].
    es_ = (es_ & ~(ES_TXOK | ES_RXOK | ES_PER | ES_LEC_M)) | LEC_NOEVENT;
    if (status_int_) { status_int_ = false; update_irq(now); }
  } else if (reg == IF3OBS + IF_DATB && (off & 3) + size == 4 && (if_[2].cmd & OBS_IF3UPD)) {
    if_[2].cmd &= ~OBS_IF3UPD;  // last part read [DC-10]
  }
  return v;
}

void Core::write(uint32_t off, uint32_t value, unsigned size, Ps now) {
  if (size == 0 || size > 4 || (off & 3) + size > 4 || off >= kFrameBytes) {
    emit(now, "bad_access", {{"offset", hex(off, 4)}, {"size", std::to_string(size)}}, dt::obs::Level::Warn);
    return;
  }
  const unsigned sh = 8 * (off & 3);
  const uint32_t bmask = size_mask(size) << sh;
  emit(now, "register_write", {{"offset", hex(off, 3)}, {"value", hex(value)}, {"size", std::to_string(size)}},
       dt::obs::Level::Debug);
  reg_write(off & ~3u, (value << sh) & bmask, bmask, now);
}

void Core::reg_write(uint32_t off, uint32_t v, uint32_t bm, Ps now) {
  auto merge = [bm, v](uint32_t cur, uint32_t wmask) { return (cur & ~(bm & wmask)) | (v & bm & wmask); };
  switch (off) {
    case CTL: {
      const uint32_t nv = merge(ctl_, CTL_WMASK | CTL_SWR);
      if ((nv & CTL_SWR) && ((ctl_ | nv) & CTL_INIT)) {  // SWR only while INIT = 1 [C2KW can.c]
        emit(now, "software_reset", {});
        soft_reset(now);
        return;
      }
      write_ctl(nv & CTL_WMASK, now);
      return;
    }
    case BTR:
      if ((ctl_ & (CTL_INIT | CTL_CCE)) != (CTL_INIT | CTL_CCE)) {
        emit(now, "config_ignored", {{"register", "BTR"}, {"reason", "INIT and CCE must both be set"}}, dt::obs::Level::Warn);
        return;
      }
      btr_ = merge(btr_, BTR_WMASK);
      return;
    case TEST:
      if (!(ctl_ & CTL_TEST)) { emit(now, "config_ignored", {{"register", "TEST"}, {"reason", "CTL.TEST = 0"}}, dt::obs::Level::Warn); return; }
      test_ = merge(test_, TEST_WMASK);
      if (test_ & TEST_RDA) emit(now, "unsupported_feature", {{"feature", "RAM direct access (TEST.RDA)"}}, dt::obs::Level::Warn);
      if (test_ & TEST_TX_M) emit(now, "unsupported_feature", {{"feature", "CANTX pin control (TEST.TX)"}}, dt::obs::Level::Warn);
      update_candidate(now);
      return;
    case RAM_INIT: {
      const uint32_t nv = merge(ram_init_, RAM_INIT_KEY_M | RAM_INIT_START);
      if ((nv & RAM_INIT_START) && (nv & RAM_INIT_KEY_M) == RAM_INIT_KEY) {
        for (auto& o : obj_) o = MsgObject{0, 0, 0, {}};
        // Done at once; driverlib polls for DONE | KEY2 | KEY0 [DC-3].
        ram_init_ = RAM_INIT_DONE | 0x5;
        emit(now, "ram_init", {});
        update_candidate(now);
        update_irq(now);
      } else {
        ram_init_ = nv & RAM_INIT_KEY_M;
      }
      return;
    }
    case GLB_INT_EN: glb_en_ = merge(glb_en_, GLB_INT0 | GLB_INT1); update_irq(now); return;
    case GLB_INT_CLR:
      glb_flg_ &= ~(v & bm & (GLB_INT0 | GLB_INT1));
      update_irq(now);  // a line still high sets its flag again [DC-6]
      return;
    case ABOTR: abotr_ = merge(abotr_, 0xFFFFFFFFu); return;
    case IP_MUX21: ip_mux_ = merge(ip_mux_, 0xFFFFFFFFu); update_irq(now); return;
    case IF3UPD: if3_upd_ = merge(if3_upd_, 0xFFFFFFFFu); return;
    case ES: case ERRC: case INT: case PERR: case GLB_INT_FLG: case TXRQ_X: case TXRQ_21: case NDAT_X:
    case NDAT_21: case IPEN_X: case IPEN_21: case MVAL_X: case MVAL_21:
      return;  // read only
    default: break;
  }
  if (off >= IF1CMD && off < IF3OBS + 0x18) {
    const unsigned n = (off - IF1CMD) / 0x20;
    IfRegs& r = if_[n];
    const uint32_t f = (off - IF1CMD) % 0x20;
    if (n == 2) {  // IF3 is read only except IF3OBS
      if (f == IF_CMD) r.cmd = merge(r.cmd, OBS_WMASK);
      return;
    }
    switch (f) {
      case IF_CMD:
        r.cmd = merge(r.cmd, CMD_WMASK);
        if (bm & 0xFFu) transfer(n, now);  // writing the message number starts the transfer
        return;
      case IF_MSK: r.msk = merge(r.msk, MSK_WMASK); return;
      case IF_ARB: r.arb = merge(r.arb, 0xFFFFFFFFu); return;
      case IF_MCTL: r.mctl = merge(r.mctl, MCTL_WMASK); return;
      case IF_DATA: case IF_DATB: {
        const unsigned b0 = f == IF_DATA ? 0 : 4;
        for (unsigned k = 0; k < 4; ++k)
          if ((bm >> (8 * k)) & 0xFFu) r.d[b0 + k] = uint8_t(v >> (8 * k));
        return;
      }
      default: return;
    }
  }
}

void Core::write_ctl(uint32_t v, Ps now) {
  const uint32_t old = ctl_;
  ctl_ = v;
  if ((old & CTL_TEST) && !(ctl_ & CTL_TEST)) test_ = 0;  // leaving test mode clears TEST [DC-1]
  if ((ctl_ & (CTL_DE1 | CTL_DE2 | CTL_DE3)) & ~old)
    emit(now, "unsupported_feature", {{"feature", "DMA request lines (CTL.DE1..DE3)"}}, dt::obs::Level::Warn);
  if (!(old & CTL_INIT) && (ctl_ & CTL_INIT)) {
    emit(now, "init", {{"state", "enter"}});
    lb_end_ = kNever; lb_obj_ = 0;
  }
  if ((old & CTL_INIT) && !(ctl_ & CTL_INIT)) {
    const double tb = bit_time_s();
    if (bus_off()) {
      recover_at_ = now + to_ps(128 * 11 * tb);  // 128 x 11 recessive bits, bus assumed idle
      abo_at_ = kNever;
      emit(now, "bus_off_recovery_start", {{"until_s", std::to_string(to_s(recover_at_))}});
    } else {
      sync_at_ = now + to_ps(11 * tb);  // bus integration
    }
    char sp[16];
    std::snprintf(sp, sizeof sp, "%.1f", 100.0 * sample_point());
    emit(now, "bit_timing", {{"bitrate", std::to_string(bitrate())}, {"prescaler", std::to_string(prescaler())},
                             {"tq_per_bit", std::to_string(tq_per_bit())}, {"sample_point_pct", sp},
                             {"clock_hz", std::to_string(clock_hz_)}});
    if (tb <= 0) emit(now, "invalid_bit_timing", {{"reason", "CAN clock is 0"}}, dt::obs::Level::Warn);
  }
  update_candidate(now);
  update_irq(now);
}

// ---------------------------------------------------------------------------------
void Core::transfer(unsigned ifn, Ps now) {
  IfRegs& r = if_[ifn];
  const unsigned n = r.cmd & CMD_MSG_NUM_M;
  if (n == 0 || n > kObjects) {
    emit(now, "invalid_message_number", {{"if", std::to_string(ifn + 1)}, {"mnum", std::to_string(n)}},
         dt::obs::Level::Warn);
    return;  // [DC-4]
  }
  if (r.cmd & CMD_DMAACTIVE) emit(now, "unsupported_feature", {{"feature", "IF DMA (DMAACTIVE)"}}, dt::obs::Level::Warn);
  MsgObject& o = obj_[n - 1];
  const uint32_t c = r.cmd;
  if (c & CMD_DIR) {  // IF -> message RAM
    if (c & CMD_MASK) o.msk = r.msk;
    if (c & CMD_ARB) o.arb = r.arb;
    if (c & CMD_CONTROL) o.mctl = r.mctl & MCTL_WMASK;
    if (c & CMD_TXRQST) o.mctl |= MCTL_TXRQST;
    if (c & CMD_DATA_A) for (int i = 0; i < 4; ++i) o.data[i] = r.d[i];
    if (c & CMD_DATA_B) for (int i = 4; i < 8; ++i) o.data[i] = r.d[i];
  } else {            // message RAM -> IF
    if (c & CMD_MASK) r.msk = o.msk;
    if (c & CMD_ARB) r.arb = o.arb;
    if (c & CMD_CONTROL) r.mctl = o.mctl;  // NEWDAT/INTPND as before they are cleared
    if (c & CMD_DATA_A) for (int i = 0; i < 4; ++i) r.d[i] = o.data[i];
    if (c & CMD_DATA_B) for (int i = 4; i < 8; ++i) r.d[i] = o.data[i];
    if (c & CMD_CLRINTPND) o.mctl &= ~MCTL_INTPND;
    if (c & CMD_TXRQST) o.mctl &= ~MCTL_NEWDAT;  // TxRqst/NewDat bit clears NEWDAT on a read
  }
  if (pub_.enabled(dt::obs::Level::Trace))
    emit(now, "if_transfer", {{"if", std::to_string(ifn + 1)}, {"object", std::to_string(n)},
                              {"dir", (c & CMD_DIR) ? "write" : "read"}, {"cmd", hex(c, 6)}},
         dt::obs::Level::Trace);
  update_candidate(now);
  update_irq(now);
}

// IF3 automatic update with a received object (IF3UPD bit set) [DC-10].
void Core::if3_update(unsigned n, Ps now) {
  IfRegs& r = if_[2];
  const MsgObject& o = obj_[n - 1];
  const uint32_t obs = r.cmd;
  if (obs & OBS_MASK) r.msk = o.msk;
  if (obs & OBS_ARB) r.arb = o.arb;
  if (obs & OBS_CTRL) r.mctl = o.mctl;
  if (obs & OBS_DATA_A) for (int i = 0; i < 4; ++i) r.d[i] = o.data[i];
  if (obs & OBS_DATA_B) for (int i = 4; i < 8; ++i) r.d[i] = o.data[i];
  r.cmd |= OBS_IF3UPD;
  emit(now, "if3_update", {{"object", std::to_string(n)}}, dt::obs::Level::Debug);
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
  if (loopback()) {  // internal loopback: nothing reaches the bus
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
  if (!active(start) || loopback()) return r;  // internal loopback: CANRX disconnected
  participating_ = true;
  auto flag = [&](FrameError e) {
    flagged_ = true;
    flag_err_ = e;
    r.error = true;
    r.error_active = !error_passive();
    r.err = e;
  };
  if (f.fdf) {  // D_CAN is a CAN 2.0 controller (K9)
    flag(FrameError::Form);
    emit(start, "fd_frame_seen", {{"frame", f.to_string()}}, dt::obs::Level::Warn);
    return r;
  }
  const double mine = bit_time_s();
  if (f.bit_time_s <= 0 || std::fabs(mine - f.bit_time_s) > cfg_.bitrate_tolerance * f.bit_time_s) {
    flag(FrameError::Stuff);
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
    if (ctl_ & CTL_DAR) {  // no retransmission after lost arbitration
      obj_[offered_obj_ - 1].mctl &= ~MCTL_TXRQST;
      offered_obj_ = 0;
      if (on_offer) on_offer(false, offered_frame_, false, start);
    }
  }
}

void Core::frame_end(const CanFrame& f, const FrameOutcome& o, bool own, Ps now) {
  if (own) {
    offered_obj_ = 0;
    bool ok = o.ok;
    FrameError err = o.tx_error;
    if (ext_loopback() && !ok && err == FrameError::Ack) { ok = true; err = FrameError::None; }  // [DC-7]
    own_done(ok, err, now);
    if (ok && ext_loopback()) rx_done(f, true, FrameError::None, now);  // own frame received too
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
    es_ |= ES_TXOK;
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
    if (!(err == FrameError::Ack && error_passive())) tec_ += 8;  // CAN 2.0 exception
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
    es_ |= ES_RXOK;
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
  const uint32_t old = es_;
  const bool ewarn = tec_ >= 96 || rec_ >= 96;
  const bool epass = tec_ >= 128 || rec_ >= 128;
  const bool boff = tec_ > 255;
  es_ = (es_ & ~(ES_EWARN | ES_EPASS)) | (ewarn ? uint32_t(ES_EWARN) : 0u) | (epass ? uint32_t(ES_EPASS) : 0u);
  if (boff && !(old & ES_BOFF)) {
    es_ |= ES_BOFF;
    ctl_ |= CTL_INIT;  // bus-off sets INIT
    lb_end_ = kNever;
    emit(now, "bus_off", {{"tec", std::to_string(tec_)}}, dt::obs::Level::Error);
    if (ctl_ & CTL_ABO) {  // auto bus-on after ABOTR clock cycles [DC-11]
      abo_at_ = now + to_ps(clock_hz_ > 0 ? double(abotr_) / clock_hz_ : 0.0);
      emit(now, "auto_bus_on_scheduled", {{"at_s", std::to_string(to_s(abo_at_))}});
    }
  }
  if ((old ^ es_) & ES_EPASS) emit(now, epass ? "error_passive" : "error_active", {{"tec", std::to_string(tec_)}, {"rec", std::to_string(rec_)}}, dt::obs::Level::Warn);
  if ((old ^ es_) & ES_EWARN) emit(now, "error_warning", {{"state", ewarn ? "set" : "clear"}}, dt::obs::Level::Warn);
  if (((old ^ es_) & (ES_EWARN | ES_BOFF)) && (ctl_ & CTL_EIE)) status_int_ = true;
}

// ---------------------------------------------------------------------------------
bool Core::matches(const MsgObject& o, const CanFrame& f) const {
  // Identifier in ARB layout: 29-bit field, standard IDs in bits 28..18.
  const uint32_t fid = f.ide ? (f.id & 0x1FFFFFFFu) : ((f.id & 0x7FFu) << ARB_STD_ID_S);
  const uint32_t oid = o.arb & ARB_ID_M;
  uint32_t mask = 0x1FFFFFFFu;
  bool check_xtd = true;
  if (o.has(MCTL_UMASK)) {
    mask = o.msk & MSK_MSK_M;
    check_xtd = o.msk & MSK_MXTD;
  }
  if (!f.ide) mask &= 0x1FFC0000u;  // ID17..0 are not compared for standard frames
  if (check_xtd && f.ide != o.xtd()) return false;
  return ((fid ^ oid) & mask) == 0;
}

void Core::store_frame(MsgObject& o, const CanFrame& f) {
  if (f.ide) o.arb = (o.arb & ~ARB_ID_M) | (f.id & 0x1FFFFFFFu) | ARB_XTD;
  else o.arb = (o.arb & ~(ARB_ID_M | ARB_XTD)) | ((f.id & 0x7FFu) << ARB_STD_ID_S);
  o.mctl = (o.mctl & ~(MCTL_DLC_M | MCTL_TXRQST)) | f.dlc | MCTL_NEWDAT;
}

bool Core::receive(const CanFrame& f, Ps now) {
  for (unsigned i = 0; i < kObjects; ++i) {
    MsgObject& o = obj_[i];
    if (!o.msgval() || o.dir_tx() != f.rtr || !matches(o, f)) continue;
    if (!f.rtr) {
      if (o.has(MCTL_NEWDAT) && !o.has(MCTL_EOB)) continue;  // FIFO: next buffer
      if (o.has(MCTL_NEWDAT)) {
        o.mctl |= MCTL_MSGLST;
        emit(now, "msg_lost", {{"object", std::to_string(i + 1)}}, dt::obs::Level::Warn);
      }
      store_frame(o, f);
      for (unsigned k = 0; k < f.data_bytes() && k < 8; ++k) o.data[k] = f.data[k];
      if (o.has(MCTL_RXIE)) o.mctl |= MCTL_INTPND;
      emit(now, "rx_frame", {{"object", std::to_string(i + 1)}, {"frame", f.to_string()}});
      if ((if3_upd_ >> i) & 1u) if3_update(i + 1, now);
      return true;
    }
    if (o.has(MCTL_RMTEN)) {
      o.mctl |= MCTL_TXRQST;
      emit(now, "remote_request", {{"object", std::to_string(i + 1)}, {"action", "auto_reply"}});
      return true;
    }
    if (o.has(MCTL_UMASK)) {
      if (o.has(MCTL_NEWDAT)) o.mctl |= MCTL_MSGLST;
      store_frame(o, f);
      if (o.has(MCTL_RXIE)) o.mctl |= MCTL_INTPND;
      emit(now, "remote_request", {{"object", std::to_string(i + 1)}, {"action", "stored"}});
      return true;
    }
  }
  emit(now, "rx_filtered", {{"frame", f.to_string()}}, dt::obs::Level::Debug);
  return false;
}

// ---------------------------------------------------------------------------------
Ps Core::next_deadline() const { return std::min({recover_at_, lb_end_, abo_at_}); }

void Core::advance(Ps now) {
  if (abo_at_ != kNever && now >= abo_at_) {
    abo_at_ = kNever;
    emit(now, "auto_bus_on", {});
    write_ctl(ctl_ & ~CTL_INIT, now);  // as if the CPU cleared INIT: recovery starts
  }
  if (recover_at_ != kNever && now >= recover_at_) {
    recover_at_ = kNever;
    tec_ = rec_ = 0;
    es_ &= ~ES_BOFF;
    set_lec(FrameError::Bit0);  // recovery sequences are reported as Bit0 errors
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
    rx_done(f, true, FrameError::None, now);  // own frame through the internal loop
  }
  update_candidate(now);
  update_irq(now);
}

void Core::update_irq(Ps now) {
  const bool lv[2] = {(ctl_ & CTL_IE0) && int0_id() != 0, (ctl_ & CTL_IE1) && int1_id() != 0};
  for (unsigned l = 0; l < 2; ++l) {
    if (lv[l] != line_[l]) {
      line_[l] = lv[l];
      emit(now, "irq_change", {{"line", std::to_string(l)}, {"level", lv[l] ? "1" : "0"},
                               {"intid", hex(l ? int1_id() : int0_id(), 4)}}, dt::obs::Level::Debug);
      if (on_line) on_line(l, lv[l]);
    }
    const uint32_t bit = l ? GLB_INT1 : GLB_INT0;
    if (line_[l] && (glb_en_ & bit) && !(glb_flg_ & bit)) {
      glb_flg_ |= bit;
      emit(now, "pie_request", {{"line", std::to_string(l)}}, dt::obs::Level::Debug);
      if (on_pie) on_pie(l);
    }
  }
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

}  // namespace dt::soc::f28388d::dcan
