// SPDX-License-Identifier: Apache-2.0
#include "dt/soc/tm4c123/usb/usb_core.hpp"

#include <cstdio>

namespace dt::soc::tm4c123::usb {

using dt::usb::BusEvent;
using dt::usb::Handshake;
using dt::usb::Pid;
using dt::usb::UsbTxn;

namespace {
std::string hex(uint32_t v, int digits = 2) {
  char b[16];
  std::snprintf(b, sizeof b, "0x%0*X", digits, v);
  return b;
}
}  // namespace

Core::Core(const Config& cfg) : cfg_(cfg), vbus_(cfg.vbus) {
  auto mark = [this](uint32_t from, uint32_t n) { for (uint32_t i = 0; i < n; ++i) valid_[from + i] = true; };
  mark(0x00, 0x10);                 // FADDR .. TEST
  mark(FIFO0, 4 * kEndpoints);      // FIFO0..7
  mark(DEVCTL, 1); mark(TXFIFOSZ, 6);
  mark(CONTIM, 2); mark(FSEOF, 2);
  mark(TXFUNCADDR0, 0x40);          // host-mode address registers (storage)
  mark(CSRL0, 2); mark(COUNT0, 1); mark(TYPE0, 2);
  for (uint32_t n = 1; n < kEndpoints; ++n) { mark(EP_BASE + EP_STRIDE * n, 9); mark(EP_BASE + EP_STRIDE * n + 0xA, 4); }
  for (uint32_t n = 1; n < kEndpoints; ++n) mark(RQPKTCOUNT1 + 4 * (n - 1), 2);
  mark(RXDPKTBUFDIS, 4);
  mark(EPC, 4); mark(EPCRIS, 4); mark(EPCIM, 4); mark(EPCISC, 4); mark(DRRIS, 4); mark(DRIM, 4); mark(DRISC, 4);
  mark(GPCS, 4); mark(VDC, 4); mark(VDCRIS, 4); mark(VDCIM, 4); mark(VDCISC, 4);
  mark(IDVRIS, 4); mark(IDVIM, 4); mark(IDVISC, 4); mark(DMASEL, 4); mark(PP, 4);
  store_[CONTIM] = RESET_CONTIM; store_[VPLEN] = RESET_VPLEN; store_[FSEOF] = RESET_FSEOF; store_[LSEOF] = RESET_LSEOF;
}

void Core::emit(Ps t, const std::string& type, std::map<std::string, std::string> d, dt::obs::Level l) {
  if (pub_.enabled(l)) pub_.emit(to_s(t), type, std::move(d), l);
}

void Core::reset(Ps now) {
  const bool v = vbus_, c = clock_ok_;
  const std::string src = pub_.source();
  const auto on_i = on_irq, on_a = on_attach, on_w = on_remote_wakeup;
  const bool was_attached = attached_, was_irq = irq_;
  *this = Core(cfg_);
  vbus_ = v; clock_ok_ = c; pub_.set_source(src);
  on_irq = on_i; on_attach = on_a; on_remote_wakeup = on_w;
  attached_ = was_attached; irq_ = was_irq;
  emit(now, "reset", {});
  update_attach(now);
  update_irq(now);
}

void Core::set_vbus(bool present, Ps now) {
  if (present == vbus_) return;
  vbus_ = present;
  emit(now, "vbus", {{"present", present ? "1" : "0"}});
  update_attach(now);
}

void Core::set_clock_ok(bool ok, Ps now) {
  if (ok == clock_ok_) return;
  clock_ok_ = ok;
  emit(now, "clock_change", {{"running", ok ? "1" : "0"}}, ok ? dt::obs::Level::Info : dt::obs::Level::Warn);
  update_attach(now);
}

// ---------------------------------------------------------------------------------------
bool Core::has_register(uint32_t off) const { return off < kWindowSize && valid_[off]; }

uint8_t Core::csrl0() const {
  return (rxrdy0_ ? CSRL0_RXRDY : 0) | (txrdy0_ ? CSRL0_TXRDY : 0) | (stalled0_ ? CSRL0_STALLED : 0) |
         (dataend0_ ? CSRL0_DATAEND : 0) | (setend0_ ? CSRL0_SETEND : 0) | (stall0_ ? CSRL0_STALL : 0);
}
uint8_t Core::txcsrl(unsigned n) const {
  const Ep& e = ep_[n];
  return (e.tx_q.size() >= e.tx_cap() ? TXCSRL_TXRDY : 0) | (!e.tx_q.empty() ? TXCSRL_FIFONE : 0) |
         (e.tx_undrn ? TXCSRL_UNDRN : 0) | (e.tx_stall ? TXCSRL_STALL : 0) | (e.tx_stalled ? TXCSRL_STALLED : 0);
}
uint8_t Core::rxcsrl(unsigned n) const {
  const Ep& e = ep_[n];
  return (!e.rx_q.empty() ? RXCSRL_RXRDY : 0) | (e.rx_q.size() >= e.rx_cap() ? RXCSRL_FULL : 0) |
         (e.rx_over ? RXCSRL_OVER : 0) | (e.rx_dataerr ? RXCSRL_DATAERR : 0) | (e.rx_stall ? RXCSRL_STALL : 0) |
         (e.rx_stalled ? RXCSRL_STALLED : 0);
}

uint8_t Core::peek8(uint32_t off) const {
  if (!has_register(off)) return 0;
  auto lo = [](uint32_t v) { return static_cast<uint8_t>(v); };
  auto hi = [](uint32_t v) { return static_cast<uint8_t>(v >> 8); };
  const Ep& x = ep_[epidx_ & 7];
  switch (off) {
    case FADDR: return faddr_;
    case POWER: return static_cast<uint8_t>((power_ & ~(POWER_SUSPEND | POWER_RESET)) | (suspended_ ? POWER_SUSPEND : 0) |
                                            (in_reset_ ? POWER_RESET : 0));
    case TXIS: return lo(txis_); case TXIS + 1: return hi(txis_);
    case RXIS: return lo(rxis_); case RXIS + 1: return hi(rxis_);
    case TXIE: return lo(txie_); case TXIE + 1: return hi(txie_);
    case RXIE: return lo(rxie_); case RXIE + 1: return hi(rxie_);
    case IS: return is_;
    case IE: return ie_;
    case FRAME: return lo(frame_); case FRAME + 1: return hi(frame_);
    case EPIDX: return epidx_;
    case DEVCTL: return vbus_ ? (DEVCTL_DEV | DEVCTL_VBUS_VALID | DEVCTL_SESSION) : DEVCTL_DEV;
    case TXFIFOSZ: return x.txfifosz;
    case RXFIFOSZ: return x.rxfifosz;
    case TXFIFOADD: return lo(x.txfifoadd); case TXFIFOADD + 1: return hi(x.txfifoadd);
    case RXFIFOADD: return lo(x.rxfifoadd); case RXFIFOADD + 1: return hi(x.rxfifoadd);
    case CSRL0: return csrl0();
    case CSRH0: return 0;
    case COUNT0: return static_cast<uint8_t>(rxrdy0_ ? ep0_rx_.size() - ep0_rd_ : 0);
    case EPCRIS: return epcris_; case DRRIS: return drris_; case VDCRIS: return vdcris_; case IDVRIS: return idvris_;
    case EPCISC: return epcris_ & store_[EPCIM]; case DRISC: return drris_ & store_[DRIM];
    case VDCISC: return vdcris_ & store_[VDCIM]; case IDVISC: return idvris_ & store_[IDVIM];
    case GPCS: return gpcs_;
    case PP: case PP + 1: case PP + 2: case PP + 3: return static_cast<uint8_t>(RESET_PP >> (8 * (off - PP)));
    default: break;
  }
  if (is_fifo(off)) {  // peek: next byte without popping
    const unsigned n = (off - FIFO0) / 4;
    if (n == 0) return rxrdy0_ && ep0_rd_ < ep0_rx_.size() ? ep0_rx_[ep0_rd_] : 0;
    const Ep& e = ep_[n];
    return !e.rx_q.empty() && e.rx_rd < e.rx_q.front().size() ? e.rx_q.front()[e.rx_rd] : 0;
  }
  if (off >= EP_BASE + EP_STRIDE && off < EP_BASE + EP_STRIDE * kEndpoints) {
    const unsigned n = (off - EP_BASE) / EP_STRIDE;
    const Ep& e = ep_[n];
    switch ((off - EP_BASE) % EP_STRIDE) {
      case EP_TXMAXP: return lo(e.txmaxp); case EP_TXMAXP + 1: return hi(e.txmaxp);
      case EP_TXCSRL: return txcsrl(n);
      case EP_TXCSRH: return e.txcsrh;
      case EP_RXMAXP: return lo(e.rxmaxp); case EP_RXMAXP + 1: return hi(e.rxmaxp);
      case EP_RXCSRL: return rxcsrl(n);
      case EP_RXCSRH: return e.rxcsrh;
      case EP_RXCOUNT: case EP_RXCOUNT + 1: {
        const uint32_t c = e.rx_q.empty() ? 0 : static_cast<uint32_t>(e.rx_q.front().size() - e.rx_rd);
        return (off - EP_BASE) % EP_STRIDE == EP_RXCOUNT ? lo(c) : hi(c);
      }
      default: break;
    }
  }
  return store_[off];
}

uint32_t Core::peek(uint32_t off, unsigned len) const {
  uint32_t v = 0;
  for (unsigned i = 0; i < len; ++i) v |= uint32_t(peek8(off + i)) << (8 * i);
  return v;
}

uint32_t Core::read(uint32_t off, unsigned len, Ps now) {
  uint32_t v = 0;
  if (is_fifo(off)) {
    const unsigned n = (off - FIFO0) / 4;
    for (unsigned i = 0; i < len; ++i) v |= uint32_t(fifo_pop(n, now)) << (8 * i);
    return v;
  }
  bool changed = false;
  for (unsigned i = 0; i < len; ++i) {
    const uint32_t o = off + i;
    v |= uint32_t(peek8(o)) << (8 * i);
    switch (o) {  // read-to-clear interrupt status
      case TXIS: changed |= (txis_ & 0xFF) != 0; txis_ &= 0xFF00; break;
      case TXIS + 1: changed |= (txis_ & 0xFF00) != 0; txis_ &= 0x00FF; break;
      case RXIS: changed |= (rxis_ & 0xFF) != 0; rxis_ &= 0xFF00; break;
      case RXIS + 1: changed |= (rxis_ & 0xFF00) != 0; rxis_ &= 0x00FF; break;
      case IS: changed |= is_ != 0; is_ = 0; break;
      default: break;
    }
  }
  if (changed) update_irq(now);
  return v;
}

void Core::write(uint32_t off, unsigned len, uint32_t value, Ps now) {
  if (is_fifo(off)) {
    const unsigned n = (off - FIFO0) / 4;
    for (unsigned i = 0; i < len; ++i) fifo_push(n, static_cast<uint8_t>(value >> (8 * i)), now);
    return;
  }
  for (unsigned i = 0; i < len; ++i) write8(off + i, static_cast<uint8_t>(value >> (8 * i)), now);
}

void Core::write8(uint32_t off, uint8_t b, Ps now) {
  if (!has_register(off)) return;
  Ep& x = ep_[epidx_ & 7];
  switch (off) {
    case FADDR:
      faddr_ = b & 0x7F;
      emit(now, "address_set", {{"address", std::to_string(faddr_)}});
      return;
    case POWER: write_power(b, now); return;
    case TXIS: case TXIS + 1: case RXIS: case RXIS + 1: case IS: case FRAME: case FRAME + 1: case DEVCTL:
    case COUNT0: case PP: case PP + 1: case PP + 2: case PP + 3:
    case EPCRIS: case DRRIS: case VDCRIS: case IDVRIS:
      return;  // read only
    case TXIE: txie_ = (txie_ & 0xFF00) | b; update_irq(now); return;
    case TXIE + 1: txie_ = static_cast<uint16_t>((txie_ & 0x00FF) | (b << 8)); update_irq(now); return;
    case RXIE: rxie_ = (rxie_ & 0xFF00) | (b & 0xFE); update_irq(now); return;
    case RXIE + 1: rxie_ = static_cast<uint16_t>((rxie_ & 0x00FF) | (b << 8)); update_irq(now); return;
    case IE: ie_ = b; update_irq(now); return;
    case EPIDX: epidx_ = b & 0x0F; return;
    case TEST:
      store_[TEST] = b;
      if (b) emit(now, "unsupported_feature", {{"feature", "USBTEST test modes"}, {"value", hex(b)}}, dt::obs::Level::Warn);
      return;
    case TXFIFOSZ: x.txfifosz = b & 0x1F; return;
    case RXFIFOSZ: x.rxfifosz = b & 0x1F; return;
    case TXFIFOADD: x.txfifoadd = static_cast<uint16_t>((x.txfifoadd & 0xFF00) | b); return;
    case TXFIFOADD + 1: x.txfifoadd = static_cast<uint16_t>((x.txfifoadd & 0x00FF) | ((b & 0x01) << 8)); return;
    case RXFIFOADD: x.rxfifoadd = static_cast<uint16_t>((x.rxfifoadd & 0xFF00) | b); return;
    case RXFIFOADD + 1: x.rxfifoadd = static_cast<uint16_t>((x.rxfifoadd & 0x00FF) | ((b & 0x01) << 8)); return;
    case CSRL0: write_csrl0(b, now); return;
    case CSRH0:
      if (b & CSRH0_FLUSH) { ep0_load_.clear(); ep0_tx_.clear(); txrdy0_ = false; rxrdy0_ = false; ep0_rx_.clear(); ep0_rd_ = 0; }
      return;
    case EPCISC: epcris_ &= static_cast<uint8_t>(~b); update_irq(now); return;
    case DRISC: drris_ &= static_cast<uint8_t>(~b); update_irq(now); return;
    case VDCISC: vdcris_ &= static_cast<uint8_t>(~b); update_irq(now); return;
    case IDVISC: idvris_ &= static_cast<uint8_t>(~b); update_irq(now); return;
    case EPCIM: case DRIM: case VDCIM: case IDVIM: store_[off] = b; update_irq(now); return;
    case GPCS:
      gpcs_ = b & 0x03;
      if ((gpcs_ & GPCS_DEVMODOTG) && !(gpcs_ & GPCS_DEVMOD))
        emit(now, "unsupported_feature", {{"feature", "host mode (GPCS)"}}, dt::obs::Level::Warn);
      update_attach(now);
      return;
    default: break;
  }
  if (off >= EP_BASE + EP_STRIDE && off < EP_BASE + EP_STRIDE * kEndpoints) {
    const unsigned n = (off - EP_BASE) / EP_STRIDE;
    Ep& e = ep_[n];
    switch ((off - EP_BASE) % EP_STRIDE) {
      case EP_TXMAXP: e.txmaxp = static_cast<uint16_t>((e.txmaxp & 0xFF00) | b); return;
      case EP_TXMAXP + 1: e.txmaxp = static_cast<uint16_t>((e.txmaxp & 0x00FF) | ((b & 0x07) << 8)); return;
      case EP_TXCSRL: write_txcsrl(n, b, now); return;
      case EP_TXCSRH:
        e.txcsrh = b;
        if (b & (TXCSRH_DMAEN | TXCSRH_ISO))
          emit(now, "unsupported_feature", {{"feature", (b & TXCSRH_DMAEN) ? "uDMA on IN endpoint" : "isochronous IN"},
                                            {"endpoint", std::to_string(n)}}, dt::obs::Level::Warn);
        return;
      case EP_RXMAXP: e.rxmaxp = static_cast<uint16_t>((e.rxmaxp & 0xFF00) | b); return;
      case EP_RXMAXP + 1: e.rxmaxp = static_cast<uint16_t>((e.rxmaxp & 0x00FF) | ((b & 0x07) << 8)); return;
      case EP_RXCSRL: write_rxcsrl(n, b, now); return;
      case EP_RXCSRH:
        e.rxcsrh = b;
        if (b & (RXCSRH_DMAEN | RXCSRH_ISO))
          emit(now, "unsupported_feature", {{"feature", (b & RXCSRH_DMAEN) ? "uDMA on OUT endpoint" : "isochronous OUT"},
                                            {"endpoint", std::to_string(n)}}, dt::obs::Level::Warn);
        return;
      case EP_RXCOUNT: case EP_RXCOUNT + 1: return;  // read only
      default: break;
    }
  }
  store_[off] = b;
}

void Core::write_power(uint8_t b, Ps now) {
  const uint8_t old = power_;
  power_ = static_cast<uint8_t>(b & ~(POWER_SUSPEND | POWER_RESET));
  if ((old ^ power_) & POWER_RESUME) {
    if ((power_ & POWER_RESUME) && !suspended_)
      emit(now, "resume_while_not_suspended", {}, dt::obs::Level::Warn);
    emit(now, "remote_wakeup", {{"state", (power_ & POWER_RESUME) ? "start" : "end"}});
    if (on_remote_wakeup) on_remote_wakeup((power_ & POWER_RESUME) != 0);
  }
  update_attach(now);
}

void Core::update_attach(Ps now) {
  const bool a = (power_ & POWER_SOFTCONN) && !(power_ & POWER_PWRDNPHY) && vbus_ && clock_ok_ && (gpcs_ & GPCS_DEVMOD);
  if (a == attached_) return;
  attached_ = a;
  emit(now, a ? "connect" : "disconnect", {});
  if (on_attach) on_attach(a);
}

void Core::update_irq(Ps now) {
  const bool lvl = (txis_ & txie_) || (rxis_ & rxie_) || (is_ & ie_) || (epcris_ & store_[EPCIM]) ||
                   (drris_ & store_[DRIM]) || (vdcris_ & store_[VDCIM]) || (idvris_ & store_[IDVIM]);
  if (lvl == irq_) return;
  irq_ = lvl;
  emit(now, "irq_change", {{"level", lvl ? "1" : "0"}}, dt::obs::Level::Debug);
  if (on_irq) on_irq(lvl);
}

// ---------------------------------------------------------------------------------------
uint8_t Core::fifo_pop(unsigned n, Ps now) {
  if (n == 0) {
    if (!rxrdy0_ || ep0_rd_ >= ep0_rx_.size()) { emit(now, "fifo_underflow", {{"endpoint", "0"}}, dt::obs::Level::Warn); return 0; }
    return ep0_rx_[ep0_rd_++];
  }
  Ep& e = ep_[n];
  if (e.rx_q.empty() || e.rx_rd >= e.rx_q.front().size()) {
    emit(now, "fifo_underflow", {{"endpoint", std::to_string(n)}}, dt::obs::Level::Warn);
    return 0;
  }
  const uint8_t b = e.rx_q.front()[e.rx_rd++];
  if ((e.rxcsrh & RXCSRH_AUTOCL) && e.rx_rd == e.rx_q.front().size() && e.rx_q.front().size() == e.rxmaxp)
    rx_unload(n, now);  // AUTOCL: full-size packet read completely
  return b;
}

void Core::fifo_push(unsigned n, uint8_t b, Ps now) {
  if (n == 0) {
    if (ep0_load_.size() >= 64) { emit(now, "fifo_overflow", {{"endpoint", "0"}}, dt::obs::Level::Warn); return; }
    ep0_load_.push_back(b);
    return;
  }
  Ep& e = ep_[n];
  if (e.tx_load.size() >= e.tx_fifo_bytes()) {
    emit(now, "fifo_overflow", {{"endpoint", std::to_string(n)}, {"fifo_bytes", std::to_string(e.tx_fifo_bytes())}},
         dt::obs::Level::Warn);
    return;
  }
  e.tx_load.push_back(b);
  if ((e.txcsrh & TXCSRH_AUTOSET) && e.txmaxp && e.tx_load.size() >= e.txmaxp) commit_tx(n, now);
}

void Core::write_csrl0(uint8_t b, Ps now) {
  if (b & CSRL0_SETENDC) setend0_ = false;
  stall0_ = b & CSRL0_STALL;
  if (!(b & CSRL0_STALLED)) stalled0_ = false;
  if (b & CSRL0_RXRDYC) {
    if (rxrdy0_) { rxrdy0_ = false; ep0_rx_.clear(); ep0_rd_ = 0; }
    if (b & CSRL0_DATAEND) {
      dataend0_ = true;
      if (stage_ == Stage::DataOut) stage_ = Stage::StatusIn;
    }
  } else if ((b & CSRL0_DATAEND) && !(b & CSRL0_TXRDY)) {
    dataend0_ = true;
  }
  if ((b & CSRL0_TXRDY) && !txrdy0_) {
    txrdy0_ = true;
    tx_last0_ = b & CSRL0_DATAEND;
    if (tx_last0_) dataend0_ = true;
    ep0_tx_ = std::move(ep0_load_);
    ep0_load_.clear();
  }
  update_irq(now);
}

void Core::commit_tx(unsigned n, Ps now) {
  Ep& e = ep_[n];
  if (e.tx_q.size() >= e.tx_cap()) {
    emit(now, "tx_commit_ignored", {{"endpoint", std::to_string(n)}, {"reason", "FIFO full"}}, dt::obs::Level::Warn);
    return;
  }
  if (e.txmaxp && e.tx_load.size() > e.txmaxp)
    emit(now, "packet_too_long", {{"endpoint", std::to_string(n)}, {"bytes", std::to_string(e.tx_load.size())},
                                  {"maxp", std::to_string(e.txmaxp)}}, dt::obs::Level::Warn);
  e.tx_q.push_back(std::move(e.tx_load));
  e.tx_load.clear();
  if (e.tx_q.size() < e.tx_cap()) { txis_ |= static_cast<uint16_t>(1u << n); update_irq(now); }  // DPB: room for the next one
}

void Core::write_txcsrl(unsigned n, uint8_t b, Ps now) {
  Ep& e = ep_[n];
  if (b & TXCSRL_CLRDT) e.tx_toggle = false;
  if (b & TXCSRL_FLUSH) {
    if (!e.tx_q.empty()) e.tx_q.pop_front();
    e.tx_load.clear();
  }
  e.tx_stall = b & TXCSRL_STALL;
  if (!(b & TXCSRL_STALLED)) e.tx_stalled = false;
  if (!(b & TXCSRL_UNDRN)) e.tx_undrn = false;
  if ((b & TXCSRL_TXRDY) && e.tx_q.size() < e.tx_cap()) commit_tx(n, now);
}

void Core::rx_unload(unsigned n, Ps now) {
  Ep& e = ep_[n];
  if (e.rx_q.empty()) return;
  e.rx_q.pop_front();
  e.rx_rd = 0;
  if (!e.rx_q.empty()) { rxis_ |= static_cast<uint16_t>(1u << n); update_irq(now); }  // next buffered packet
}

void Core::write_rxcsrl(unsigned n, uint8_t b, Ps now) {
  Ep& e = ep_[n];
  if (b & RXCSRL_CLRDT) e.rx_toggle = false;
  if (b & RXCSRL_FLUSH) { if (!e.rx_q.empty()) e.rx_q.pop_front(); e.rx_rd = 0; }
  e.rx_stall = b & RXCSRL_STALL;
  if (!(b & RXCSRL_STALLED)) e.rx_stalled = false;
  if (!(b & RXCSRL_OVER)) e.rx_over = false;
  if (!(b & RXCSRL_DATAERR)) e.rx_dataerr = false;
  if (!(b & RXCSRL_RXRDY) && !e.rx_q.empty()) rx_unload(n, now);
}

// ---------------------------------------------------------------------------------------
void Core::bus_reset_state(Ps now) {
  faddr_ = 0;
  ep0_rx_.clear(); ep0_rd_ = 0; ep0_load_.clear(); ep0_tx_.clear();
  rxrdy0_ = txrdy0_ = tx_last0_ = dataend0_ = stall0_ = stalled0_ = setend0_ = false;
  stage_ = Stage::Idle;
  for (unsigned n = 1; n < kEndpoints; ++n) {
    Ep& e = ep_[n];
    e.tx_load.clear(); e.tx_q.clear(); e.rx_q.clear(); e.rx_rd = 0;
    e.tx_stall = e.tx_stalled = e.tx_undrn = e.tx_toggle = false;
    e.rx_stall = e.rx_stalled = e.rx_over = e.rx_dataerr = e.rx_toggle = false;
    e.txcsrh = e.rxcsrh = 0;
  }
  txis_ = rxis_ = 0;
  txie_ = RESET_TXIE; rxie_ = RESET_RXIE;  // MUSB re-enables endpoint interrupts on bus reset [B-6]
  suspended_ = false;
  (void)now;
}

void Core::bus_event(BusEvent ev, uint16_t frame, Ps now) {
  if (!attached_ || !clock_ok_) return;
  switch (ev) {
    case BusEvent::ResetStart:
      in_reset_ = true;
      bus_reset_state(now);
      is_ |= IS_RESET;
      emit(now, "bus_reset", {});
      break;
    case BusEvent::ResetEnd: in_reset_ = false; break;
    case BusEvent::Sof:
      frame_ = frame & 0x7FF;
      is_ |= IS_SOF;
      break;
    case BusEvent::Suspend:
      if (!suspended_) { suspended_ = true; is_ |= IS_SUSPEND; emit(now, "suspend", {}); }
      break;
    case BusEvent::Resume:
      if (suspended_) { suspended_ = false; is_ |= IS_RESUME; emit(now, "resume", {}); }
      break;
  }
  update_irq(now);
}

void Core::transaction(UsbTxn& t, Ps now) {
  t.result = Handshake::Timeout;
  if (!attached_ || !clock_ok_ || in_reset_ || t.addr != faddr_) {
    if (attached_ && t.addr != faddr_)
      emit(now, "address_mismatch", {{"token_addr", std::to_string(t.addr)}, {"faddr", std::to_string(faddr_)}},
           dt::obs::Level::Debug);
    if (t.pid == Pid::In) t.data.clear();
    return;
  }
  if (suspended_) { suspended_ = false; is_ |= IS_RESUME; }  // bus activity resumes the device
  if (t.ep == 0) { ep0_txn(t, now); update_irq(now); return; }
  if (t.ep >= kEndpoints || t.pid == Pid::Setup) {
    emit(now, "bad_token", {{"endpoint", std::to_string(t.ep)}}, dt::obs::Level::Warn);
    if (t.pid == Pid::In) t.data.clear();
    return;  // no response
  }
  Ep& e = ep_[t.ep];
  const uint16_t bit = static_cast<uint16_t>(1u << t.ep);
  if (t.pid == Pid::In) {
    t.data.clear();
    if (e.tx_stall) { t.result = Handshake::Stall; e.tx_stalled = true; txis_ |= bit; }
    else if (e.tx_q.empty()) {
      t.result = Handshake::Nak;
      if (e.txcsrh & TXCSRH_ISO) e.tx_undrn = true;
    } else {
      t.data = std::move(e.tx_q.front());
      e.tx_q.pop_front();
      t.data1 = e.tx_toggle;
      e.tx_toggle = !e.tx_toggle;
      t.result = Handshake::Ack;
      txis_ |= bit;
      emit(now, "in_packet", {{"endpoint", std::to_string(t.ep)}, {"bytes", std::to_string(t.data.size())}},
           dt::obs::Level::Debug);
    }
  } else {  // OUT
    if (e.rx_stall) { t.result = Handshake::Stall; e.rx_stalled = true; rxis_ |= bit; }
    else if (e.rx_q.size() >= e.rx_cap()) t.result = Handshake::Nak;
    else if (t.data1 != e.rx_toggle) {
      t.result = Handshake::Ack;  // repeated packet: ACK and drop (W2)
      emit(now, "out_duplicate_dropped", {{"endpoint", std::to_string(t.ep)}}, dt::obs::Level::Debug);
    } else {
      if (e.rxmaxp && t.data.size() > e.rxmaxp)
        emit(now, "packet_too_long", {{"endpoint", std::to_string(t.ep)}, {"bytes", std::to_string(t.data.size())},
                                      {"maxp", std::to_string(e.rxmaxp)}}, dt::obs::Level::Warn);
      if (t.data.size() > e.rx_fifo_bytes()) t.data.resize(e.rx_fifo_bytes());
      e.rx_toggle = !e.rx_toggle;
      e.rx_q.push_back(t.data);
      rxis_ |= bit;
      t.result = Handshake::Ack;
      emit(now, "out_packet", {{"endpoint", std::to_string(t.ep)}, {"bytes", std::to_string(t.data.size())}},
           dt::obs::Level::Debug);
    }
  }
  update_irq(now);
}

void Core::ep0_txn(UsbTxn& t, Ps now) {
  if (t.pid == Pid::Setup) {
    if (t.data.size() != 8) { emit(now, "bad_setup", {{"bytes", std::to_string(t.data.size())}}, dt::obs::Level::Warn); return; }
    if (stage_ != Stage::Idle) { setend0_ = true; emit(now, "setup_end", {}, dt::obs::Level::Debug); }
    ep0_rx_ = t.data; ep0_rd_ = 0;
    rxrdy0_ = true;
    txrdy0_ = tx_last0_ = dataend0_ = false;
    ep0_tx_.clear(); ep0_load_.clear();
    const auto s = dt::usb::SetupPacket::from(t.data.data());
    stage_ = s.wLength == 0 ? Stage::StatusIn : (s.device_to_host() ? Stage::DataIn : Stage::DataOut);
    in_toggle0_ = true; out_toggle0_ = true;
    t.result = Handshake::Ack;
    txis_ |= 1;
    emit(now, "setup", {{"bmRequestType", hex(s.bmRequestType)}, {"bRequest", hex(s.bRequest)},
                        {"wValue", hex(s.wValue, 4)}, {"wIndex", hex(s.wIndex, 4)}, {"wLength", std::to_string(s.wLength)}});
    return;
  }
  if (stall0_) {  // SendStall: one STALL handshake, then the bit clears itself (MUSB)
    stall0_ = false;
    stalled0_ = true;
    stage_ = Stage::Idle;
    t.result = Handshake::Stall;
    if (t.pid == Pid::In) t.data.clear();
    txis_ |= 1;
    return;
  }
  if (t.pid == Pid::In) {
    t.data.clear();
    t.result = Handshake::Nak;
    if (stage_ == Stage::DataIn && txrdy0_) {
      t.data = std::move(ep0_tx_);
      ep0_tx_.clear();
      t.data1 = in_toggle0_;
      in_toggle0_ = !in_toggle0_;
      txrdy0_ = false;
      if (tx_last0_) stage_ = Stage::StatusOut;
      t.result = Handshake::Ack;
      txis_ |= 1;
    } else if (stage_ == Stage::StatusIn && dataend0_ && !rxrdy0_) {
      t.data1 = true;  // zero-length status packet
      dataend0_ = false;
      stage_ = Stage::Idle;
      t.result = Handshake::Ack;
      txis_ |= 1;      // status stage complete
    }
    return;
  }
  // OUT on EP0
  t.result = Handshake::Nak;
  if (stage_ == Stage::DataOut) {
    if (rxrdy0_) return;
    if (t.data1 != out_toggle0_) { t.result = Handshake::Ack; return; }
    out_toggle0_ = !out_toggle0_;
    ep0_rx_ = t.data; ep0_rd_ = 0;
    rxrdy0_ = true;
    t.result = Handshake::Ack;
    txis_ |= 1;
  } else if (stage_ == Stage::StatusOut) {
    dataend0_ = false;
    stage_ = Stage::Idle;
    t.result = Handshake::Ack;
    txis_ |= 1;        // status stage complete
  } else if (stage_ == Stage::DataIn) {
    setend0_ = true;   // host ended the data stage early
    stage_ = Stage::Idle;
    txrdy0_ = false;
    t.result = Handshake::Ack;
    txis_ |= 1;
  }
}

}  // namespace dt::soc::tm4c123::usb
