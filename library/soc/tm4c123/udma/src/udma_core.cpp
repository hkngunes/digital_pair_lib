// SPDX-License-Identifier: Apache-2.0
#include "dt/soc/tm4c123/udma/udma_core.hpp"

#include <algorithm>
#include <cstdio>
#include <cstring>

namespace dt::soc::tm4c123::udma {

// ---- tables -----------------------------------------------------------------------------
namespace {
constexpr const char* kSourceNames[kNumSources] = {
    "usb0_ep1_rx", "usb0_ep1_tx", "usb0_ep2_rx", "usb0_ep2_tx", "usb0_ep3_rx", "usb0_ep3_tx",
    "uart0_rx", "uart0_tx", "uart1_rx", "uart1_tx", "uart2_rx", "uart2_tx", "uart3_rx", "uart3_tx",
    "uart4_rx", "uart4_tx", "uart5_rx", "uart5_tx", "uart6_rx", "uart6_tx", "uart7_rx", "uart7_tx",
    "ssi0_rx", "ssi0_tx", "ssi1_rx", "ssi1_tx", "ssi2_rx", "ssi2_tx", "ssi3_rx", "ssi3_tx",
    "adc0_ss0", "adc0_ss1", "adc0_ss2", "adc0_ss3", "adc1_ss0", "adc1_ss1", "adc1_ss2", "adc1_ss3",
    "timer0a", "timer0b", "timer1a", "timer1b", "timer2a", "timer2b", "timer3a", "timer3b",
    "timer4a", "timer4b", "timer5a", "timer5b",
    "wtimer0a", "wtimer0b", "wtimer1a", "wtimer1b", "wtimer2a", "wtimer2b", "wtimer3a", "wtimer3b",
    "wtimer4a", "wtimer4b", "wtimer5a", "wtimer5b",
    "gpioa", "gpiob", "gpioc", "gpiod", "gpioe", "gpiof"};
constexpr int SW = kSoftware;
}  // namespace

// [TW udma.h UDMA_CHn_*], TM4C129-only entries removed, encoding 4 = software only [D-1].
const int kChannelMap[kNumChannels][kNumEncodings] = {
    /* 0*/ {USB0_EP1_RX, UART2_RX, SW, TIMER4A, SW},
    /* 1*/ {USB0_EP1_TX, UART2_TX, SW, TIMER4B, SW},
    /* 2*/ {USB0_EP2_RX, TIMER3A, SW, SW, SW},
    /* 3*/ {USB0_EP2_TX, TIMER3B, SW, SW, SW},
    /* 4*/ {USB0_EP3_RX, TIMER2A, SW, GPIOA, SW},
    /* 5*/ {USB0_EP3_TX, TIMER2B, SW, GPIOB, SW},
    /* 6*/ {SW, TIMER2A, UART5_RX, GPIOC, SW},
    /* 7*/ {SW, TIMER2B, UART5_TX, GPIOD, SW},
    /* 8*/ {UART0_RX, UART1_RX, SW, TIMER5A, SW},
    /* 9*/ {UART0_TX, UART1_TX, SW, TIMER5B, SW},
    /*10*/ {SSI0_RX, SSI1_RX, UART6_RX, WTIMER0A, SW},
    /*11*/ {SSI0_TX, SSI1_TX, UART6_TX, WTIMER0B, SW},
    /*12*/ {SW, UART2_RX, SSI2_RX, WTIMER1A, SW},
    /*13*/ {SW, UART2_TX, SSI2_TX, WTIMER1B, SW},
    /*14*/ {ADC0_SS0, TIMER2A, SSI3_RX, GPIOE, SW},
    /*15*/ {ADC0_SS1, TIMER2B, SSI3_TX, GPIOF, SW},
    /*16*/ {ADC0_SS2, SW, UART3_RX, WTIMER2A, SW},
    /*17*/ {ADC0_SS3, SW, UART3_TX, WTIMER2B, SW},
    /*18*/ {TIMER0A, TIMER1A, UART4_RX, SW, SW},
    /*19*/ {TIMER0B, TIMER1B, UART4_TX, SW, SW},
    /*20*/ {TIMER1A, SW, UART7_RX, SW, SW},
    /*21*/ {TIMER1B, SW, UART7_TX, SW, SW},
    /*22*/ {UART1_RX, SW, SW, SW, SW},
    /*23*/ {UART1_TX, SW, SW, SW, SW},
    /*24*/ {SSI1_RX, ADC1_SS0, SW, WTIMER3A, SW},
    /*25*/ {SSI1_TX, ADC1_SS1, SW, WTIMER3B, SW},
    /*26*/ {SW, ADC1_SS2, SW, WTIMER4A, SW},
    /*27*/ {SW, ADC1_SS3, SW, WTIMER4B, SW},
    /*28*/ {SW, SW, SW, WTIMER5A, SW},
    /*29*/ {SW, SW, SW, WTIMER5B, SW},
    /*30*/ {SW, SW, SW, SW, SW},  // dedicated software channel
    /*31*/ {SW, SW, SW, SW, SW},  // reserved [D-1]
};

const char* source_name(int src) {
  return (src >= 0 && src < kNumSources) ? kSourceNames[src] : "software";
}
int source_by_name(const char* name) {
  for (int i = 0; i < kNumSources; ++i)
    if (std::strcmp(kSourceNames[i], name) == 0) return i;
  return -1;
}
const char* to_string(Mode m) {
  static const char* n[] = {"stop", "basic", "auto", "ping_pong", "mem_sg", "mem_sg_alt", "per_sg", "per_sg_alt"};
  return n[static_cast<unsigned>(m) & 7];
}

// ---- core ---------------------------------------------------------------------------------
namespace {
std::string hex(uint32_t v) { char b[16]; std::snprintf(b, sizeof b, "0x%08X", v); return b; }
// PL230 peripheral / PrimeCell identification [D-8]
uint32_t id_reg(uint32_t off) {
  switch (off) {
    case reg::PERIPHID4: return 0x04;
    case 0xFE0: return 0x30; case 0xFE4: return 0xB2; case 0xFE8: return 0x0B; case 0xFEC: return 0x00;
    case 0xFF0: return 0x0D; case 0xFF4: return 0xF0; case 0xFF8: return 0x05; case 0xFFC: return 0xB1;
  }
  return 0;
}
bool is_id(uint32_t off) { return off == reg::PERIPHID4 || (off >= 0xFE0 && off <= 0xFFC); }
}  // namespace

Core::Core(const Config& cfg) : cfg_(cfg), clk_hz_(cfg.clk_hz), pub_("udma") { reset(); }

void Core::reset() {
  masten_ = err_ = false;
  ctlbase_ = useburst_ = reqmask_ = ena_ = alt_ = prio_ = chis_ = swreq_ = running_ = sg_go_ = 0;
  std::memset(map_, 0, sizeof map_);
  breq_pend_.fill(false);
  sreq_pend_.fill(false);
  // request levels are inputs: keep them (the wrapper re-applies them after reset anyway)
}

Ps Core::cycles(uint64_t n) const {
  if (clk_hz_ <= 0) return 0;
  return static_cast<Ps>(static_cast<double>(n) * 1e12 / clk_hz_ + 0.5);
}

int Core::source_of(unsigned ch) const {
  const unsigned enc = encoding_of(ch);
  return enc < kNumEncodings ? kChannelMap[ch][enc] : kSoftware;
}

bool Core::has_register(uint32_t off) const {
  switch (off) {
    case reg::STAT: case reg::CFG: case reg::CTLBASE: case reg::ALTBASE: case reg::WAITSTAT:
    case reg::SWREQ: case reg::USEBURSTSET: case reg::USEBURSTCLR: case reg::REQMASKSET:
    case reg::REQMASKCLR: case reg::ENASET: case reg::ENACLR: case reg::ALTSET: case reg::ALTCLR:
    case reg::PRIOSET: case reg::PRIOCLR: case reg::ERRCLR: case reg::CHASGN: case reg::CHIS:
    case reg::CHMAP0: case reg::CHMAP1: case reg::CHMAP2: case reg::CHMAP3:
      return true;
  }
  return is_id(off);
}

uint32_t Core::peek(uint32_t off) const {
  switch (off) {
    case reg::STAT: return STAT_DMACHANS | (masten_ ? STAT_MASTEN : 0);  // STATE = idle [D-6]
    case reg::CTLBASE: return ctlbase_;
    case reg::ALTBASE: return ctlbase_ + ALT_OFFSET;
    case reg::WAITSTAT: return cfg_.waitstat_reset;
    case reg::USEBURSTSET: return useburst_;
    case reg::REQMASKSET: return reqmask_;
    case reg::ENASET: return ena_;
    case reg::ALTSET: return alt_;
    case reg::PRIOSET: return prio_;
    case reg::ERRCLR: return err_ ? ERRCLR_ERR : 0;
    case reg::CHASGN: {
      uint32_t v = 0;
      for (unsigned ch = 0; ch < kNumChannels; ++ch) if (encoding_of(ch) == 1) v |= 1u << ch;  // [D-3]
      return v;
    }
    case reg::CHIS: return chis_;
    case reg::CHMAP0: case reg::CHMAP1: case reg::CHMAP2: case reg::CHMAP3: return map_[(off - reg::CHMAP0) / 4];
    default: return is_id(off) ? id_reg(off) : 0;  // CFG, SWREQ and the *CLR registers are write-only
  }
}

uint32_t Core::read(uint32_t off, Ps) { return peek(off); }

void Core::write(uint32_t off, uint32_t v, Ps now) {
  if (pub_.enabled(dt::obs::Level::Trace))
    pub_.emit(to_s(now), "register_write", {{"offset", hex(off)}, {"value", hex(v)}}, dt::obs::Level::Trace);
  switch (off) {
    case reg::CFG:
      if (masten_ != ((v & CFG_MASTEN) != 0))
        pub_.emit(to_s(now), "master_enable", {{"on", (v & CFG_MASTEN) ? "1" : "0"}});
      masten_ = (v & CFG_MASTEN) != 0;
      break;
    case reg::CTLBASE: ctlbase_ = v & CTLBASE_MASK; break;
    case reg::SWREQ: {
      const uint32_t ignored = v & ~ena_;
      swreq_ |= v & ena_;  // a request for a disabled channel is dropped [D-4]
      if (ignored) pub_.emit(to_s(now), "swreq_disabled_channel", {{"mask", hex(ignored)}}, dt::obs::Level::Warn);
      break;
    }
    case reg::USEBURSTSET: useburst_ |= v; break;
    case reg::USEBURSTCLR: useburst_ &= ~v; break;
    case reg::REQMASKSET: reqmask_ |= v; break;
    case reg::REQMASKCLR: reqmask_ &= ~v; break;
    case reg::ENASET: ena_ |= v; break;
    case reg::ENACLR:
      ena_ &= ~v; running_ &= ~v; sg_go_ &= ~v; swreq_ &= ~v;
      break;
    case reg::ALTSET: alt_ |= v; break;
    case reg::ALTCLR: alt_ &= ~v; break;
    case reg::PRIOSET: prio_ |= v; break;
    case reg::PRIOCLR: prio_ &= ~v; break;
    case reg::ERRCLR:
      if ((v & ERRCLR_ERR) && err_) {
        err_ = false;
        if (on_error_irq) on_error_irq(false, now);
      }
      break;
    case reg::CHASGN:  // legacy: 0 = primary (encoding 0), 1 = secondary (encoding 1) [D-3]
      for (unsigned ch = 0; ch < kNumChannels; ++ch) {
        uint32_t& m = map_[ch / 8];
        const unsigned sh = (ch % 8) * 4;
        m = (m & ~(0xFu << sh)) | (((v >> ch) & 1u) << sh);
      }
      break;
    case reg::CHIS: chis_ &= ~v; break;
    case reg::CHMAP0: case reg::CHMAP1: case reg::CHMAP2: case reg::CHMAP3:
      map_[(off - reg::CHMAP0) / 4] = v;
      break;
    default:
      pub_.emit(to_s(now), "write_read_only", {{"offset", hex(off)}}, dt::obs::Level::Warn);
      break;
  }
}

void Core::set_burst_request(unsigned src, bool level) {
  if (src >= kNumSources) return;
  if (level && !breq_lvl_[src]) breq_pend_[src] = true;
  breq_lvl_[src] = level;
}
void Core::set_single_request(unsigned src, bool level) {
  if (src >= kNumSources) return;
  if (level && !sreq_lvl_[src]) sreq_pend_[src] = true;
  sreq_lvl_[src] = level;
}

Core::Kind Core::request_of(unsigned ch) const {
  const uint32_t b = 1u << ch;
  if (!(ena_ & b)) return Kind::None;
  if ((running_ | sg_go_) & b) return Kind::Continue;
  if (swreq_ & b) return Kind::Software;
  const int src = source_of(ch);
  if (src < 0 || (reqmask_ & b)) return Kind::None;
  if (breq_lvl_[src] || breq_pend_[src]) return Kind::Burst;
  if ((sreq_lvl_[src] || sreq_pend_[src]) && !(useburst_ & b)) return Kind::Single;
  return Kind::None;
}

int Core::pick(Kind& kind) const {
  for (int pass = 0; pass < 2; ++pass)
    for (unsigned ch = 0; ch < kNumChannels; ++ch) {
      const bool high = (prio_ >> ch) & 1u;
      if ((pass == 0) != high) continue;
      kind = request_of(ch);
      if (kind != Kind::None) return static_cast<int>(ch);
    }
  kind = Kind::None;
  return -1;
}

bool Core::has_work() const {
  if (!masten_ || clk_hz_ <= 0) return false;
  Kind k;
  return pick(k) >= 0;
}

void Core::complete(unsigned ch, Ps at) {
  const uint32_t b = 1u << ch;
  chis_ |= b;
  const int src = source_of(ch);
  pub_.emit(to_s(at), "dma_done", {{"channel", std::to_string(ch)}, {"source", source_name(src)}});
  if (src >= 0 && ch != kSoftwareChannel) {
    if (on_done) on_done(static_cast<unsigned>(src), at);
  } else if (on_sw_done) {
    on_sw_done(ch, at);
  }
}

void Core::bus_error(unsigned ch, uint32_t addr, Ps at) {
  const uint32_t b = 1u << ch;
  ena_ &= ~b; running_ &= ~b; sg_go_ &= ~b; swreq_ &= ~b;
  pub_.emit(to_s(at), "dma_error", {{"channel", std::to_string(ch)}, {"addr", hex(addr)}}, dt::obs::Level::Error);
  if (!err_) {
    err_ = true;
    if (on_error_irq) on_error_irq(true, at);
  }
}

StepResult Core::step(Ps now) {
  StepResult r;
  if (!masten_ || clk_hz_ <= 0 || !mem_read || !mem_write) return r;
  Kind kind;
  const int chi = pick(kind);
  if (chi < 0) return r;
  const unsigned ch = static_cast<unsigned>(chi);
  const uint32_t b = 1u << ch;
  r.did = true;
  r.channel = chi;
  Ps delay = 0;
  auto finish = [&](unsigned n) {
    r.transfers = n;
    delay += cycles(cfg_.arb_overhead_cycles + uint64_t(cfg_.element_cycles) * n);
    r.duration = std::max(delay, cycles(1));
    return r;
  };

  // Consume the request that won the arbitration.
  const int src = source_of(ch);
  if (kind == Kind::Software) swreq_ &= ~b;
  if (kind == Kind::Burst && src >= 0) breq_pend_[src] = false;
  if (kind == Kind::Single && src >= 0) sreq_pend_[src] = false;
  sg_go_ &= ~b;

  const bool use_alt = (alt_ & b) != 0;
  const uint32_t sa = struct_addr(ch, use_alt);
  uint32_t ctlw = 0, srcend = 0, dstend = 0;
  if (!mem_read(sa + ctl::CHCTL, 4, ctlw, delay)) { bus_error(ch, sa + ctl::CHCTL, now + delay); return finish(0); }
  const Mode mode = static_cast<Mode>(ctlw & ctl::XFERMODE_M);
  if (mode == Mode::Stop) {
    // Invalid structure: nothing to do, the cycle ends here [D-2].
    ena_ &= ~b; running_ &= ~b;
    complete(ch, now + delay);
    return finish(0);
  }
  if (!mem_read(sa + ctl::SRCENDP, 4, srcend, delay)) { bus_error(ch, sa, now + delay); return finish(0); }
  if (!mem_read(sa + ctl::DSTENDP, 4, dstend, delay)) { bus_error(ch, sa + 4, now + delay); return finish(0); }

  const unsigned n = ((ctlw & ctl::XFERSIZE_M) >> ctl::XFERSIZE_S) + 1;
  const unsigned arb = std::min(10u, (ctlw & ctl::ARBSIZE_M) >> ctl::ARBSIZE_S);
  const unsigned R = 1u << arb;
  const bool auto_like = mode == Mode::Auto || mode == Mode::MemSg || mode == Mode::MemSgAlt || mode == Mode::PerSg;
  const unsigned count = (kind == Kind::Single && !auto_like) ? 1u : std::min(R, n);
  const unsigned sinc = (ctlw >> ctl::SRCINC_S) & 3, dinc = (ctlw >> ctl::DSTINC_S) & 3;
  const unsigned ssz = 1u << std::min(2u, (ctlw >> ctl::SRCSIZE_S) & 3);
  const unsigned dsz = 1u << std::min(2u, (ctlw >> ctl::DSTSIZE_S) & 3);
  if (pub_.enabled(dt::obs::Level::Debug))
    pub_.emit(to_s(now), "dma_arbitration",
              {{"channel", std::to_string(ch)}, {"mode", to_string(mode)}, {"alt", use_alt ? "1" : "0"},
               {"remaining", std::to_string(n)}, {"count", std::to_string(count)}},
              dt::obs::Level::Debug);

  for (unsigned k = 0; k < count; ++k) {
    const unsigned m = n - k;  // items left including this one
    uint32_t s = sinc == ctl::INC_NONE ? srcend : srcend - ((m - 1) << sinc);
    // Scatter-gather primary: the destination is always the 4-word alternate structure, so
    // its index wraps every task (PL230 behaviour) [D-5].
    const unsigned di = (mode == Mode::MemSg || mode == Mode::PerSg) ? ((m - 1) & 3u) : (m - 1);
    uint32_t d = dinc == ctl::INC_NONE ? dstend : dstend - (di << dinc);
    s &= ~(ssz - 1);  // end pointers address the last byte: align to the element [D-10]
    d &= ~(dsz - 1);
    uint32_t v = 0;
    if (!mem_read(s, ssz, v, delay)) { bus_error(ch, s, now + delay); return finish(k); }
    if (!mem_write(d, dsz, v, delay)) { bus_error(ch, d, now + delay); return finish(k); }
    ++xfers_;
  }

  const unsigned left = n - count;
  uint32_t neww = left == 0 ? (ctlw & ~(ctl::XFERSIZE_M | ctl::XFERMODE_M))
                            : ((ctlw & ~ctl::XFERSIZE_M) | ((left - 1) << ctl::XFERSIZE_S));
  if (!mem_write(sa + ctl::CHCTL, 4, neww, delay)) { bus_error(ch, sa + ctl::CHCTL, now + delay); return finish(count); }
  finish(count);
  const Ps at = now + r.duration;

  if (mode == Mode::Auto || mode == Mode::MemSgAlt) running_ |= b;  // runs on without new requests
  if (mode == Mode::MemSg) running_ |= b;

  if (mode == Mode::MemSg || mode == Mode::PerSg) {
    // One task (4 words) copied into the alternate structure: run it next.
    alt_ |= b;
    if (mode == Mode::PerSg) sg_go_ |= b;  // [D-5]
    return r;
  }
  if (left > 0) {
    if ((useburst_ & b) && left < R && !auto_like) useburst_ &= ~b;  // [D-11]
    return r;
  }
  // The cycle of this structure is complete.
  switch (mode) {
    case Mode::PingPong: {
      complete(ch, at);  // interrupt for the finished half; the other structure goes on
      alt_ ^= b;
      uint32_t other = 0;
      Ps d2 = 0;
      if (!mem_read(struct_addr(ch, !use_alt) + ctl::CHCTL, 4, other, d2)) { bus_error(ch, struct_addr(ch, !use_alt), at); break; }
      if ((other & ctl::XFERMODE_M) == static_cast<uint32_t>(Mode::Stop)) {
        ena_ &= ~b;  // the other half was not refilled in time: channel stops [D-2]
        pub_.emit(to_s(at), "ping_pong_end", {{"channel", std::to_string(ch)}}, dt::obs::Level::Warn);
      }
      break;
    }
    case Mode::MemSgAlt:
    case Mode::PerSgAlt:
      alt_ &= ~b;  // back to the primary structure for the next task
      if (mode == Mode::PerSgAlt && (ctlw & ctl::NXTUSEBURST)) useburst_ |= b;  // [D-12]
      break;
    default:  // Basic, Auto, and a basic/auto task that ends a scatter-gather list
      ena_ &= ~b;
      running_ &= ~b;
      complete(ch, at);
      break;
  }
  return r;
}

}  // namespace dt::soc::tm4c123::udma
