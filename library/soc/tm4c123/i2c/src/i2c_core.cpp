// SPDX-License-Identifier: Apache-2.0
#include "dt/soc/tm4c123/i2c/i2c_core.hpp"

#include <cstdio>

namespace dt::soc::tm4c123::i2c {

using dt::obs::Level;

Core::Core(const Config& cfg) : cfg_(cfg), sysclk_hz_(cfg.sysclk_hz) {
  pub_.set_source("i2c" + std::to_string(cfg.index));
}

std::string Core::hex(uint32_t v, int digits) {
  char b[16];
  std::snprintf(b, sizeof b, "0x%0*X", digits, v);
  return b;
}

void Core::emit(Ps t, const std::string& type, std::map<std::string, std::string> d, Level l) const {
  if (pub_.enabled(l)) pub_.emit(to_s(t), type, std::move(d), l);
}

void Core::reset(Ps now) {
  msa_ = mdr_ = mimr_ = mris_ = mcr_ = mclkocnt_ = mcr2_ = 0;
  mtpr_ = RESET_MTPR;
  status_err_ = 0;
  busy_ = false;
  mstate_ = MState::Idle;
  hs_mode_ = false;
  ops_.clear();
  op_idx_ = 0;
  soar_ = soar2_ = simr_ = sris_ = sackctl_ = pc_ = scsr_da_ = 0;
  rreq_ = treq_ = fbr_ = oar2sel_ = first_ = false;
  sdr_rx_ = sdr_tx_ = 0;
  sstate_ = SState::Idle;
  emit(now, "reset", {});
  if (on_slave_service) on_slave_service();
  update_irq(now);
}

void Core::set_sysclk_hz(double hz, Ps now) {
  if (hz == sysclk_hz_) return;
  sysclk_hz_ = hz;
  report_scl(now);
}

double Core::scl_hz(bool hs) const {
  const unsigned tpr = mtpr_ & MTPR_TPR_MASK;
  const unsigned lphp = hs ? (kSclLpHs + kSclHpHs) : (kSclLp + kSclHp);
  if (sysclk_hz_ <= 0) return 0;
  return sysclk_hz_ / (2.0 * (1 + tpr) * lphp);
}

double Core::clock_timeout_s() const {
  const unsigned cnt = mclkocnt_ & 0xFF;
  const double f = scl_hz(false);
  return (cnt == 0 || f <= 0) ? 0.0 : cnt * 16.0 / f;  // [I-6]
}

void Core::report_scl(Ps now) {
  const double f = scl_hz(false);
  const char* cls = f <= 100e3 * 1.0001 ? "standard" : f <= 400e3 * 1.0001 ? "fast" : f <= 1e6 * 1.0001 ? "fast_plus" : "out_of_spec";
  emit(now, "scl_config", {{"scl_hz", std::to_string(f)}, {"class", cls}, {"tpr", std::to_string(mtpr_ & MTPR_TPR_MASK)},
                           {"hs_scl_hz", std::to_string(scl_hz(true))}});
  if (f > 1e6 * 1.0001) emit(now, "scl_out_of_spec", {{"scl_hz", std::to_string(f)}}, Level::Warn);
}

// ------------------------------------------------------------------ registers
bool Core::has_register(uint32_t off) const {
  if ((off & 3) != 0) return false;
  if (off <= I2CMCLKOCNT || off == I2CMBMON || off == I2CMCR2) return true;
  if (off >= I2CSOAR && off <= I2CSACKCTL) return true;
  return off == I2CPP || off == I2CPC;
}

uint32_t Core::peek(uint32_t off) const {
  switch (off) {
    case I2CMSA: return msa_;
    case I2CMCS: {
      uint32_t v = status_err_;
      if (busy_) v |= MCS_BUSY;
      if (!busy_ && mstate_ == MState::Idle) v |= MCS_IDLE;
      if (bus_busy_other_ || busy_ || mstate_ != MState::Idle) v |= MCS_BUSBSY;
      return v;
    }
    case I2CMDR: return mdr_;
    case I2CMTPR: return mtpr_;
    case I2CMIMR: return mimr_;
    case I2CMRIS: return mris_;
    case I2CMMIS: return mris_ & mimr_;
    case I2CMICR: return 0;
    case I2CMCR: return mcr_;
    case I2CMCLKOCNT: return mclkocnt_;
    case I2CMBMON: {  // [I-9] SCL held low by us between phases of a held bus
      const bool held = mstate_ != MState::Idle && !busy_;
      return (held ? 0 : MBMON_SCL) | MBMON_SDA;
    }
    case I2CMCR2: return mcr2_;
    case I2CSOAR: return soar_;
    case I2CSCSR:
      return (rreq_ ? SCSR_RREQ : 0) | (treq_ ? SCSR_TREQ : 0) | (fbr_ ? SCSR_FBR : 0) | (oar2sel_ ? SCSR_OAR2SEL : 0);
    case I2CSDR: return sdr_rx_;
    case I2CSIMR: return simr_;
    case I2CSRIS: return sris_;
    case I2CSMIS: return sris_ & simr_;
    case I2CSICR: return 0;
    case I2CSOAR2: return soar2_;
    case I2CSACKCTL: return sackctl_;
    case I2CPP: return RESET_PP;
    case I2CPC: return pc_;
    default: return 0;
  }
}

uint32_t Core::read(uint32_t off, Ps now) {
  const uint32_t v = peek(off);
  if (off == I2CSDR && rreq_) {
    rreq_ = false;
    fbr_ = false;
    emit(now, "slave_rx_read", {{"value", hex(v)}}, Level::Debug);
    if (on_slave_service) on_slave_service();
  }
  return v;
}

void Core::write(uint32_t off, uint32_t v, Ps now) {
  emit(now, "register_write", {{"offset", hex(off, 3)}, {"value", hex(v, 8)}}, Level::Trace);
  switch (off) {
    case I2CMSA: msa_ = v & 0xFF; break;
    case I2CMCS: start_command(v & 0x1F, now); break;
    case I2CMDR: mdr_ = v & 0xFF; break;
    case I2CMTPR:
      mtpr_ = v & 0xFF;
      if ((v & MTPR_TPR_MASK) == 0) emit(now, "reserved_value", {{"register", "I2CMTPR.TPR"}, {"value", "0"}}, Level::Warn);
      report_scl(now);
      break;
    case I2CMIMR: mimr_ = v & (MINT_IM | MINT_CLK); break;
    case I2CMICR: mris_ &= ~(v & (MINT_IM | MINT_CLK)); break;
    case I2CMCR: {
      const uint32_t old = mcr_;
      mcr_ = v & (MCR_LPBK | MCR_MFE | MCR_SFE | MCR_GFE);
      if ((old ^ mcr_) & (MCR_MFE | MCR_SFE | MCR_LPBK))
        emit(now, "enable", {{"master", (mcr_ & MCR_MFE) ? "1" : "0"}, {"slave", (mcr_ & MCR_SFE) ? "1" : "0"},
                             {"loopback", (mcr_ & MCR_LPBK) ? "1" : "0"}});
      if ((old & MCR_SFE) && !(mcr_ & MCR_SFE)) slave_abort("slave_disabled", now);
      break;
    }
    case I2CMCLKOCNT: mclkocnt_ = v & 0xFF; break;
    case I2CMCR2: mcr2_ = v & 0x70; break;
    case I2CSOAR: soar_ = v & 0x7F; break;
    case I2CSCSR: {
      const uint32_t old = scsr_da_;
      scsr_da_ = v & SCSR_DA;
      if (old && !scsr_da_) slave_abort("slave_disabled", now);
      break;
    }
    case I2CSDR:
      sdr_tx_ = static_cast<uint8_t>(v);
      if (treq_) {
        treq_ = false;
        emit(now, "slave_tx_written", {{"value", hex(v & 0xFF)}}, Level::Debug);
        if (on_slave_service) on_slave_service();
      }
      break;
    case I2CSIMR: simr_ = v & (SINT_DATA | SINT_START | SINT_STOP); break;
    case I2CSICR: sris_ &= ~(v & (SINT_DATA | SINT_START | SINT_STOP)); break;
    case I2CSOAR2: soar2_ = v & 0xFF; break;
    case I2CSACKCTL: sackctl_ = v & (SACK_OEN | SACK_OVAL); break;
    case I2CPC: pc_ = v & PC_HS; break;
    default: break;
  }
  update_irq(now);
}

// --------------------------------------------------------------------- master
void Core::start_command(uint32_t cmd, Ps now) {
  if (!master_enabled()) {
    emit(now, "master_disabled", {{"command", hex(cmd)}}, Level::Warn);
    return;
  }
  if (busy_) {
    emit(now, "command_while_busy", {{"command", hex(cmd)}}, Level::Warn);
    return;
  }
  const bool run = cmd & MCS_RUN, start = cmd & MCS_START, stop = cmd & MCS_STOP, ack = cmd & MCS_ACK;
  const bool hs_cmd = cmd & MCS_HS;
  if (hs_cmd && !((pc_ & PC_HS) && (mtpr_ & MTPR_HS))) {
    emit(now, "unsupported_feature", {{"feature", "high-speed needs I2CPC.HS and I2CMTPR.HS"}}, Level::Warn);
    return;
  }
  const uint8_t addr = static_cast<uint8_t>((msa_ >> MSA_SA_SHIFT) & 0x7F);
  const bool rs = msa_ & MSA_RS;
  std::vector<BusOp> ops;
  const double f = scl_hz(false);
  if (f <= 0) {
    emit(now, "invalid_clock", {}, Level::Warn);
    return;
  }
  const bool holding = mstate_ != MState::Idle;
  // High-speed: HS|START|RUN sends the master code at F/S speed (no slave may ACK
  // it); later commands run at Hs speed with repeated STARTs until STOP [I-4].
  const bool hs = hs_mode_ && !hs_cmd;
  auto add = [&](BusOp op) {
    op.high_speed = hs;
    op.scl_hz = hs ? scl_hz(true) : f;
    double clocks = 9;
    if (op.kind == OpKind::Start) clocks = op.repeated ? 10 : 9.5;
    if (op.kind == OpKind::Stop) clocks = 1;
    op.duration = to_ps(clocks / op.scl_hz);
    ops.push_back(op);
  };
  if (hs_cmd) {
    if (!(run && start) || holding) {
      emit(now, "ignored_command", {{"command", hex(cmd)}, {"reason", "HS needs START and RUN from idle"}}, Level::Warn);
      return;
    }
    BusOp s;
    s.kind = OpKind::Start;
    s.addr = addr;
    s.master_code = true;
    add(s);
  } else if (run) {
    if (!holding && !start) {
      emit(now, "ignored_command", {{"command", hex(cmd)}, {"reason", "RUN without START while idle"}}, Level::Warn);
      return;
    }
    if (start) {
      BusOp s;
      s.kind = OpKind::Start;
      s.addr = addr;
      s.read = rs;
      s.repeated = holding;
      add(s);
      BusOp d;
      d.kind = rs ? OpKind::Read : OpKind::Write;
      d.data = static_cast<uint8_t>(mdr_);
      d.ack = ack;
      add(d);
    } else if (mstate_ == MState::Err) {
      if (!stop) {
        emit(now, "ignored_command", {{"command", hex(cmd)}, {"reason", "data after error; send STOP"}}, Level::Warn);
        return;
      }
    } else {
      BusOp d;
      d.kind = mstate_ == MState::Rx ? OpKind::Read : OpKind::Write;  // direction of the held transfer
      d.data = static_cast<uint8_t>(mdr_);
      d.ack = ack;
      add(d);
    }
    if (stop) { BusOp p; p.kind = OpKind::Stop; add(p); }
  } else if (stop && holding) {
    BusOp p;
    p.kind = OpKind::Stop;
    add(p);
  } else {
    emit(now, "ignored_command", {{"command", hex(cmd)}}, Level::Debug);
    return;
  }
  ops_ = std::move(ops);
  op_idx_ = 0;
  status_err_ = 0;
  busy_ = true;
  job_stop_ = stop;
  job_skip_data_ = false;
  emit(now, "master_command", {{"command", hex(cmd)}, {"address", hex(addr)}, {"rw", rs ? "r" : "w"}, {"phases", std::to_string(ops_.size())}},
       Level::Debug);
  if (on_master_job) on_master_job();
}

std::optional<BusOp> Core::master_next_op() {
  while (op_idx_ < ops_.size()) {
    const BusOp& op = ops_[op_idx_];
    if (job_skip_data_ && (op.kind == OpKind::Write || op.kind == OpKind::Read)) { ++op_idx_; continue; }
    return op;
  }
  return std::nullopt;
}

void Core::master_op_done(const BusResult& r_in, Ps now) {
  if (!busy_ || op_idx_ >= ops_.size()) return;
  BusResult r = r_in;
  const BusOp op = ops_[op_idx_++];
  if (op.kind == OpKind::Start && !pins_ok_) {
    r = BusResult{};
    emit(now, "pins_not_routed", {}, Level::Warn);
  }
  if (r.timed_out) {
    status_err_ |= MCS_CLKTO | MCS_ERROR;
    mris_ |= MINT_CLK;
    emit(now, "clock_timeout", {{"phase", op.kind == OpKind::Start ? "start" : "data"}}, Level::Warn);
    ops_.clear();
    mstate_ = MState::Idle;  // [I-6] bus considered released
    hs_mode_ = false;
    finish_job(now);
    return;
  }
  switch (op.kind) {
    case OpKind::Start:
      if (r.arb_lost) {
        status_err_ |= MCS_ARBLST | MCS_ERROR;
        emit(now, "arbitration_lost", {{"address", hex(op.addr)}}, Level::Warn);
        ops_.clear();
        mstate_ = MState::Idle;
        hs_mode_ = false;
        finish_job(now);
        return;
      }
      if (op.master_code) {  // NACK is normal; the bus stays held for Hs mode [I-4]
        hs_mode_ = true;
        mstate_ = MState::Tx;
        emit(now, "hs_master_code", {{"code", hex(op.addr)}});
        break;
      }
      emit(now, "start", {{"address", hex(op.addr)}, {"rw", op.read ? "r" : "w"}, {"ack", r.ack ? "1" : "0"},
                          {"repeated", op.repeated ? "1" : "0"}}, Level::Debug);
      if (!r.ack) {
        status_err_ |= MCS_ADRACK | MCS_DATACK | MCS_ERROR;  // the board sets DATACK as well [I-13]
        job_skip_data_ = true;
        mstate_ = MState::Err;
        emit(now, "address_nack", {{"address", hex(op.addr)}}, Level::Info);
      } else {
        mstate_ = op.read ? MState::Rx : MState::Tx;
      }
      break;
    case OpKind::Write:
      emit(now, "tx_byte", {{"value", hex(op.data)}, {"ack", r.ack ? "1" : "0"}}, Level::Debug);
      if (!r.ack) {
        status_err_ |= MCS_DATACK | MCS_ERROR;
        mstate_ = MState::Err;
        emit(now, "data_nack", {{"value", hex(op.data)}}, Level::Info);
      }
      break;
    case OpKind::Read:
      mdr_ = r.data;
      emit(now, "rx_byte", {{"value", hex(r.data)}, {"master_ack", op.ack ? "1" : "0"}}, Level::Debug);
      break;
    case OpKind::Stop:
      mstate_ = MState::Idle;
      hs_mode_ = false;
      emit(now, "stop", {}, Level::Debug);
      break;
  }
  if (!master_next_op()) finish_job(now);
}

void Core::finish_job(Ps now) {
  busy_ = false;
  ops_.clear();
  op_idx_ = 0;
  mris_ |= MINT_IM;  // every finished command raises the master interrupt
  update_irq(now);
}

void Core::set_bus_busy(bool b, Ps now) {
  if (b == bus_busy_other_) return;
  bus_busy_other_ = b;
  emit(now, "bus_busy", {{"busy", b ? "1" : "0"}}, Level::Debug);
}

// ---------------------------------------------------------------------- slave
bool Core::slave_start(uint8_t addr, bool read, Ps now) {
  // Any START ends a transfer this slave was part of.
  if (sstate_ != SState::Idle && (rreq_ || treq_)) slave_abort("repeated_start", now);
  sstate_ = SState::Idle;
  if (!slave_enabled()) return false;
  const bool m1 = addr == (soar_ & 0x7F);
  const bool m2 = (soar2_ & SOAR2_EN) && addr == (soar2_ & 0x7F);
  if (!m1 && !m2) return false;
  oar2sel_ = !m1 && m2;
  sris_ |= SINT_START;  // only when addressed [I-7]
  emit(now, "slave_addressed", {{"address", hex(addr)}, {"rw", read ? "r" : "w"}, {"oar2", oar2sel_ ? "1" : "0"}});
  if (read) {
    sstate_ = SState::Read;
    slave_read_request(now);
  } else {
    sstate_ = SState::Write;
    first_ = true;
  }
  update_irq(now);
  return true;
}

void Core::slave_write_byte(uint8_t d, Ps now) {
  if (sstate_ != SState::Write) return;
  sdr_rx_ = d;
  rreq_ = true;
  fbr_ = first_;
  first_ = false;
  sris_ |= SINT_DATA;
  emit(now, "slave_rx_byte", {{"value", hex(d)}, {"first", fbr_ ? "1" : "0"}}, Level::Debug);
  update_irq(now);
}

bool Core::slave_rx_ack() const {
  if (!slave_enabled()) return false;
  if (sackctl_ & SACK_OEN) return !(sackctl_ & SACK_OVAL);  // [I-8]
  return true;
}

void Core::slave_read_request(Ps now) {
  treq_ = true;
  sris_ |= SINT_DATA;
  emit(now, "slave_tx_request", {}, Level::Debug);
  update_irq(now);
}

void Core::slave_master_ack(bool ack, Ps now) {
  if (sstate_ != SState::Read) return;
  emit(now, "slave_tx_byte", {{"value", hex(sdr_tx_)}, {"master_ack", ack ? "1" : "0"}}, Level::Debug);
  if (ack) slave_read_request(now);
}

void Core::slave_stop(Ps now) {
  if (sstate_ == SState::Idle) return;
  sstate_ = SState::Idle;
  treq_ = false;  // a pending TREQ ends with the transfer [I-10]
  sris_ |= SINT_STOP;
  emit(now, "slave_stop", {}, Level::Debug);
  update_irq(now);
}

void Core::slave_abort(const char* why, Ps now) {
  if (rreq_ || treq_ || sstate_ != SState::Idle) emit(now, "slave_abort", {{"reason", why}}, Level::Warn);
  rreq_ = treq_ = false;
  sstate_ = SState::Idle;
  if (on_slave_service) on_slave_service();
  update_irq(now);
}

void Core::update_irq(Ps now) {
  const bool v = ((mris_ & mimr_) | (sris_ & simr_)) != 0;
  if (v != irq_) {
    irq_ = v;
    emit(now, "irq_change", {{"level", v ? "1" : "0"}}, Level::Debug);
    if (on_irq) on_irq(v);
  }
}

}  // namespace dt::soc::tm4c123::i2c
