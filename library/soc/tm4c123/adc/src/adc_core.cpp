// SPDX-License-Identifier: Apache-2.0
#include "dt/soc/tm4c123/adc/adc_core.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <stdexcept>

namespace dt::soc::tm4c123::adc {

using dt::obs::Level;

namespace {
constexpr double kEps = 1e-15;   // time comparisons (s)
std::string hex(uint32_t v) {
  char b[16];
  std::snprintf(b, sizeof b, "0x%X", v);
  return b;
}
uint32_t nibble_mask(unsigned steps) { return steps >= 8 ? 0xFFFFFFFFu : ((1u << (4 * steps)) - 1); }
}  // namespace

Config Config::tm4c123(unsigned instance) {
  Config c;
  c.instance = instance;
  if (instance == 0) {
    c.base = 0x40038000;
    c.irq[0] = 14; c.irq[1] = 15; c.irq[2] = 16; c.irq[3] = 17;
  } else if (instance == 1) {
    c.base = 0x40039000;
    c.irq[0] = 48; c.irq[1] = 49; c.irq[2] = 50; c.irq[3] = 51;
  } else {
    throw std::invalid_argument("TM4C123GH6PM has ADC0 and ADC1 only");
  }
  return c;
}

Core::Core(const Config& cfg, std::string source)
    : cfg_(cfg), pub_(std::move(source)), cs0_hz_(cfg.default_clk_hz), piosc_hz_(cfg.default_clk_hz),
      rng_(cfg.noise_seed) {
  reset(0.0);
}

void Core::reset(double t_s) {
  actss_ = ris_ = im_ = ostat_ = emux_ = ustat_ = tssel_ = 0;
  sspri_ = 0x3210; spc_ = sac_ = dcisc_ = ctl_ = tmlb_ = 0;
  for (unsigned i = 0; i < kNumSs; ++i) {
    ssmux_[i] = ssctl_[i] = ssop_[i] = ssdc_[i] = 0;
    fifo_[i] = Fifo{};
    pending_[i] = false;
    pend_t_[i] = 0.0;
  }
  for (unsigned i = 0; i < kNumDc; ++i) { dcctl_[i] = dccmp_[i] = 0; dc_int_[i] = DcSide{}; dc_trg_[i] = DcSide{}; }
  pc_ = 0x7; cc_ = 0;
  sync_latch_ = 0;
  run_ss_ = -1; step_ = 0; step_done_t_ = kNever;
  idle_t_ = now_ = std::max(t_s, 0.0);
  off_t_ = now_;
  stall_warned_ = vref_warned_ = false;
  emit(t_s, "reset", {}, Level::Info);
  changed();
}

// ---------------------------------------------------------------------------------
// clocks and analog inputs

double Core::adc_clock_hz() const {
  return (cc_ & 0xF) == 1 ? piosc_hz_ : cs0_hz_;   // other CS values reserved -> as 0 [V-6]
}

double Core::clock_scale() const {
  const double hz = adc_clock_hz();
  return hz > 0.0 ? 16e6 / hz : 0.0;   // rates in ADCPC assume a 16 MHz ADC clock [V-6]
}

double Core::conversion_time_s() const {
  unsigned sr = pc_ & 0xF;
  sr = std::min(sr, cfg_.pp_reset & 0xF);   // capped by ADCPP.MSR [V-8]
  const double rate = sr >= 7 ? 1e6 : sr >= 5 ? 500e3 : sr >= 3 ? 250e3 : 125e3;  // [K-1]
  return clock_scale() / rate;
}

void Core::clock_transition(bool was_running, double t_s) {
  const bool now_running = running();
  if (was_running && !now_running) {
    off_t_ = t_s;
  } else if (!was_running && now_running) {
    if (run_ss_ >= 0 && step_done_t_ < kNever) step_done_t_ += std::max(0.0, t_s - off_t_);  // [V-9]
    idle_t_ = std::max(idle_t_, t_s);
    stall_warned_ = false;
  }
  changed();
}

void Core::set_clock_enabled(bool on, double t_s) {
  if (on == clk_en_) return;
  advance(t_s);
  const bool was = running();
  clk_en_ = on;
  clock_transition(was, t_s);
}

void Core::set_clock_rates(double cs0_hz, double piosc_hz, double t_s) {
  if (cs0_hz == cs0_hz_ && piosc_hz == piosc_hz_) return;
  advance(t_s);
  const bool was = running();
  cs0_hz_ = cs0_hz;
  piosc_hz_ = piosc_hz;
  clock_transition(was, t_s);
}

void Core::set_ain(unsigned ch, double volts, double t_s) {
  if (ch >= kNumAin) return;
  advance(t_s);   // conversions finished before t_s used the old value
  if (ain_[ch] != volts) emit(t_s, "analog_in", {{"ch", std::to_string(ch)}, {"volts", std::to_string(volts)}}, Level::Debug);
  ain_[ch] = volts;
}

void Core::set_temperature(double degc, double t_s) {
  advance(t_s);
  if (temp_c_ != degc) emit(t_s, "analog_in", {{"ch", "temp"}, {"degc", std::to_string(degc)}}, Level::Debug);
  temp_c_ = degc;
}

double Core::temp_sensor_volts(double degc) { return 2.7 - (degc + 55.0) / 75.0; }
double Core::code_to_temp(uint32_t code, double vref) { return 147.5 - (75.0 * vref * code) / 4096.0; }

uint32_t Core::ideal_code(double volts) const {
  const double c = std::floor(volts / cfg_.vref * 4096.0);
  return static_cast<uint32_t>(std::clamp(c, 0.0, 4095.0));
}

// ---------------------------------------------------------------------------------
// conversion engine

void Core::pend(unsigned ss, double t_s, const char* why) {
  if (!(actss_ & (1u << ss))) {
    emit(t_s, "trigger_ignored", {{"ss", std::to_string(ss)}, {"source", why}, {"reason", "ss_disabled"}}, Level::Debug);
    return;
  }
  if (!pending_[ss]) { pending_[ss] = true; pend_t_[ss] = t_s; }
  emit(t_s, "trigger", {{"ss", std::to_string(ss)}, {"source", why}}, Level::Debug);
}

void Core::arm_always(double t_s) {
  for (unsigned ss = 0; ss < kNumSs; ++ss)
    if ((actss_ & (1u << ss)) && em(ss) == static_cast<unsigned>(Event::Always) && !pending_[ss] &&
        run_ss_ != static_cast<int>(ss))
      pend(ss, t_s, "always");
}

void Core::abort_disabled(double t_s) {
  for (unsigned ss = 0; ss < kNumSs; ++ss) {
    if (actss_ & (1u << ss)) continue;
    pending_[ss] = false;
    sync_latch_ &= ~(1u << ss);
    if (run_ss_ == static_cast<int>(ss)) {   // [V-18]
      emit(t_s, "sequence_aborted", {{"ss", std::to_string(ss)}, {"step", std::to_string(step_)}}, Level::Info);
      run_ss_ = -1; step_done_t_ = kNever; idle_t_ = std::max(idle_t_, t_s);
    }
  }
}

bool Core::start_next(double t_s) {
  double earliest = kNever;
  for (unsigned ss = 0; ss < kNumSs; ++ss)
    if (pending_[ss]) earliest = std::min(earliest, pend_t_[ss]);
  if (earliest == kNever) return false;
  if (!running()) {
    if (!stall_warned_) {
      emit(t_s, "clock_stalled", {{"clk_en", clk_en_ ? "1" : "0"}, {"adc_clk_hz", std::to_string(adc_clock_hz())}}, Level::Warn);
      stall_warned_ = true;
    }
    return false;
  }
  const double s = std::max(idle_t_, earliest);
  if (s > t_s + kEps) return false;
  int best = -1;
  unsigned best_pri = 99;
  for (unsigned ss = 0; ss < kNumSs; ++ss) {   // lowest SSPRI value wins, ties -> lower SS [V-19]
    if (!pending_[ss] || pend_t_[ss] > s + kEps) continue;
    const unsigned pri = (sspri_ >> (4 * ss)) & 3;
    if (pri < best_pri) { best_pri = pri; best = static_cast<int>(ss); }
  }
  run_ss_ = best;
  pending_[best] = false;
  step_ = 0;
  const double t_conv = conversion_time_s();
  const double phase = (spc_ & 0xF) / 16.0 * t_conv;   // 22.5 deg steps of one sample period [V-20]
  step_done_t_ = s + phase + navg() * t_conv;
  emit(s, "sequence_start", {{"ss", std::to_string(best)}}, Level::Debug);
  return true;
}

void Core::advance(double t_s) {
  if (t_s < now_) t_s = now_;
  for (;;) {
    if (run_ss_ < 0) {
      if (!start_next(t_s)) break;
      continue;
    }
    if (!running()) break;
    if (step_done_t_ <= t_s + kEps) { complete_step(); continue; }
    break;
  }
  now_ = t_s;
}

double Core::next_event_time() const {
  if (!running()) return kNever;
  if (run_ss_ >= 0) return step_done_t_;
  double earliest = kNever;
  for (unsigned ss = 0; ss < kNumSs; ++ss)
    if (pending_[ss]) earliest = std::min(earliest, pend_t_[ss]);
  return earliest == kNever ? kNever : std::max(idle_t_, earliest);
}

uint32_t Core::sample(unsigned ss, unsigned step, uint32_t ctl, double t_s) {
  const unsigned mux = (ssmux_[ss] >> (4 * step)) & 0xF;
  const unsigned n = navg();
  if ((ctl_ & 1) && !vref_warned_) {
    emit(t_s, "external_vref_unsupported", {}, Level::Warn);   // [V-17]
    vref_warned_ = true;
  }
  bool reserved = false;
  uint64_t sum = 0;
  for (unsigned k = 0; k < n; ++k) {
    double c;
    if (ctl & bits::CTL_TS) {
      c = temp_sensor_volts(temp_c_) / cfg_.vref * 4096.0;   // D ignored with TS [V-21]
    } else if (ctl & bits::CTL_D) {
      if (mux * 2 + 1 >= kNumAin) { reserved = true; c = 0.0; }
      else c = 2048.0 + (ain_[2 * mux] - ain_[2 * mux + 1]) / cfg_.vref * 2048.0;   // [V-22]
    } else {
      if (mux >= kNumAin) { reserved = true; c = 0.0; }
      else c = ain_[mux] / cfg_.vref * 4096.0;   // [V-11]
    }
    if (cfg_.noise_lsb > 0.0 && !reserved) c += gauss_(rng_) * cfg_.noise_lsb;
    sum += static_cast<uint32_t>(std::clamp(std::floor(c), 0.0, 4095.0));
  }
  if (reserved)
    emit(t_s, "reserved_channel", {{"ss", std::to_string(ss)}, {"step", std::to_string(step)}, {"mux", std::to_string(mux)},
                                   {"diff", (ctl & bits::CTL_D) ? "1" : "0"}}, Level::Warn);
  conv_cnt_ += n;
  const uint32_t code = static_cast<uint32_t>((sum + n / 2) / n);   // rounded mean [V-13]
  if (pub_.enabled(Level::Trace))
    emit(t_s, "conversion", {{"ss", std::to_string(ss)}, {"step", std::to_string(step)},
                             {"input", (ctl & bits::CTL_TS) ? "temp" : ((ctl & bits::CTL_D) ? "diff" : "ain") + std::to_string(mux)},
                             {"code", std::to_string(code)}}, Level::Trace);
  return code;
}

void Core::push_fifo(unsigned ss, uint32_t code, double t_s) {
  Fifo& f = fifo_[ss];
  const unsigned depth = kFifoDepth[ss];
  if (f.count == depth) {   // sample lost, FIFO unchanged [V-23]
    ostat_ |= 1u << ss;
    emit(t_s, "fifo_overflow", {{"ss", std::to_string(ss)}}, Level::Warn);
    return;
  }
  f.data[f.head] = static_cast<uint16_t>(code);
  f.head = (f.head + 1) % depth;
  ++f.count;
}

bool Core::dc_eval(DcSide& s, unsigned mode, unsigned cond, unsigned band) {
  const bool in = band == cond;   // cond 2 is reserved: never matches
  bool fire = false;
  switch (mode) {
    case 0: fire = in; break;                      // always
    case 1: fire = in && !s.prev_in; break;        // once
    default: {                                     // 2 hysteresis-always, 3 hysteresis-once [V-15]
      if (cond != 0 && cond != 3) break;           // only low/high band
      const unsigned opposite = cond == 0 ? 3 : 0;
      const bool was = s.hyst;
      if (in) s.hyst = true;
      else if (band == opposite) s.hyst = false;
      fire = mode == 2 ? s.hyst : (s.hyst && !was);
    }
  }
  s.prev_in = in;
  return fire;
}

void Core::dc_process(unsigned dc, uint32_t code, double t_s) {
  const uint32_t c0 = dccmp_[dc] & 0xFFF, c1 = (dccmp_[dc] >> 16) & 0xFFF;
  const unsigned band = code < c0 ? 0u : (code < c1 ? 1u : 3u);   // [V-14]
  const uint32_t ctl = dcctl_[dc];
  const bool fire_int = dc_eval(dc_int_[dc], ctl & 3, (ctl >> 2) & 3, band);
  const bool fire_trg = dc_eval(dc_trg_[dc], (ctl >> 8) & 3, (ctl >> 10) & 3, band);
  emit(t_s, "dc_sample", {{"dc", std::to_string(dc)}, {"code", std::to_string(code)}, {"band", std::to_string(band)}}, Level::Trace);
  if (fire_int && (ctl & 0x10)) {
    dcisc_ |= 1u << dc;
    ris_ |= bits::RIS_INRDC;
    emit(t_s, "dc_interrupt", {{"dc", std::to_string(dc)}, {"code", std::to_string(code)}}, Level::Debug);
  }
  if (fire_trg && (ctl & 0x1000)) {
    ++dctrig_cnt_[dc];
    emit(t_s, "dc_trigger", {{"dc", std::to_string(dc)}, {"code", std::to_string(code)}}, Level::Debug);
  }
}

void Core::complete_step() {
  const unsigned ss = static_cast<unsigned>(run_ss_);
  const double tc = step_done_t_;
  const uint32_t ctl = (ssctl_[ss] >> (4 * step_)) & 0xF;
  const uint32_t code = sample(ss, step_, ctl, tc);
  if ((ssop_[ss] >> (4 * step_)) & 1u) dc_process((ssdc_[ss] >> (4 * step_)) & 0x7, code, tc);
  else push_fifo(ss, code, tc);
  if (ctl & bits::CTL_IE) {
    ris_ |= 1u << ss;
    ++dma_cnt_[ss];   // [V-24]
  }
  const unsigned depth = kFifoDepth[ss];
  const bool last = (ctl & bits::CTL_END) || step_ + 1 >= depth;
  if (!(ctl & bits::CTL_END) && step_ + 1 >= depth)
    emit(tc, "missing_end", {{"ss", std::to_string(ss)}}, Level::Warn);   // [V-25]
  if (last) {
    run_ss_ = -1;
    step_done_t_ = kNever;
    idle_t_ = tc;
    emit(tc, "sequence_done", {{"ss", std::to_string(ss)}, {"steps", std::to_string(step_ + 1)}}, Level::Debug);
    if (em(ss) == static_cast<unsigned>(Event::Always)) pend(ss, tc, "always");
  } else {
    ++step_;
    step_done_t_ = tc + navg() * conversion_time_s();
  }
  changed();
}

// ---------------------------------------------------------------------------------
// triggers

void Core::trigger(Event src, double t_s, unsigned pwm_module) {
  advance(t_s);
  const unsigned code = static_cast<unsigned>(src);
  const bool pwm = code >= 6 && code <= 9;
  for (unsigned ss = 0; ss < kNumSs; ++ss) {
    if (em(ss) != code) continue;
    if (pwm && ((tssel_ >> (4 + 8 * ss)) & 3) != pwm_module) continue;
    static const char* names[16] = {"processor", "comp0", "comp1", "comp2", "external", "timer", "pwm0", "pwm1",
                                    "pwm2", "pwm3", "?", "?", "?", "?", "?", "always"};
    pend(ss, t_s, names[code]);
  }
  changed();
}

void Core::global_sync(double t_s) {
  advance(t_s);
  for (unsigned ss = 0; ss < kNumSs; ++ss)
    if (sync_latch_ & (1u << ss)) pend(ss, t_s, "gsync");
  sync_latch_ = 0;
  changed();
}

// ---------------------------------------------------------------------------------
// interrupts / outputs

uint32_t Core::isc_value() const {
  uint32_t v = ris_ & im_ & 0xF;
  if (ris_ & bits::RIS_INRDC) v |= im_ & 0xF0000;
  return v;
}

bool Core::irq(unsigned ss) const { return (isc_value() >> ss) & 1u || (isc_value() >> (16 + ss)) & 1u; }

void Core::changed() {
  for (unsigned ss = 0; ss < kNumSs; ++ss) {
    const bool l = irq(ss);
    if (l != irq_prev_[ss]) {
      irq_prev_[ss] = l;
      emit(now_, "irq_change", {{"ss", std::to_string(ss)}, {"irq", std::to_string(cfg_.irq[ss])}, {"level", l ? "1" : "0"}},
           Level::Info);
    }
  }
  if (on_change_) on_change_();
}

void Core::emit(double t_s, const char* type, std::map<std::string, std::string> d, Level l) const {
  if (pub_.enabled(l)) pub_.emit(t_s, type, std::move(d), l);
}

// ---------------------------------------------------------------------------------
// registers

uint32_t Core::read_reg(uint32_t o, bool& reserved) const {
  reserved = false;
  if (o >= reg::SS_BASE && o < reg::SS_BASE + kNumSs * reg::SS_STRIDE) {
    const unsigned ss = (o - reg::SS_BASE) / reg::SS_STRIDE;
    const Fifo& f = fifo_[ss];
    switch ((o - reg::SS_BASE) % reg::SS_STRIDE) {
      case reg::SSMUX: return ssmux_[ss];
      case reg::SSCTL: return ssctl_[ss];
      case reg::SSFIFO: return f.data[f.tail];
      case reg::SSFSTAT:
        return (f.count == 0 ? bits::SSFSTAT_EMPTY : 0) | (f.count == kFifoDepth[ss] ? bits::SSFSTAT_FULL : 0) |
               (f.head << 4) | f.tail;
      case reg::SSOP: return ssop_[ss];
      case reg::SSDC: return ssdc_[ss];
      default: reserved = true; return 0;
    }
  }
  if (o >= reg::DCCTL0 && o < reg::DCCTL0 + 4 * kNumDc) return dcctl_[(o - reg::DCCTL0) / 4];
  if (o >= reg::DCCMP0 && o < reg::DCCMP0 + 4 * kNumDc) return dccmp_[(o - reg::DCCMP0) / 4];
  switch (o) {
    case reg::ACTSS: return actss_ | (run_ss_ >= 0 ? bits::ACTSS_BUSY : 0);
    case reg::RIS: return ris_;
    case reg::IM: return im_;
    case reg::ISC: return isc_value();
    case reg::OSTAT: return ostat_;
    case reg::EMUX: return emux_;
    case reg::USTAT: return ustat_;
    case reg::TSSEL: return tssel_;
    case reg::SSPRI: return sspri_;
    case reg::SPC: return spc_;
    case reg::PSSI: return 0;   // write only
    case reg::SAC: return sac_;
    case reg::DCISC: return dcisc_;
    case reg::CTL: return ctl_;
    case reg::TMLB: return tmlb_;
    case reg::DCRIC: return 0;  // write only
    case reg::PP: return cfg_.pp_reset;
    case reg::PC: return pc_;
    case reg::CC: return cc_;
    default: reserved = true; return 0;
  }
}

uint32_t Core::peek(uint32_t offset) const {
  bool r;
  return read_reg(offset & ~3u, r);
}

BusResult Core::read(uint32_t offset, uint32_t& value, double t_s) {
  if (!clk_en_) {
    emit(t_s, "bus_error", {{"reason", "clock_gated"}, {"offset", hex(offset)}}, Level::Error);
    return BusResult::ClockGated;
  }
  advance(t_s);
  bool reserved = false;
  value = read_reg(offset, reserved);
  if (reserved) {
    emit(t_s, "reserved_access", {{"offset", hex(offset)}, {"access", "read"}}, Level::Warn);
    if (cfg_.reserved_access_faults) return BusResult::Reserved;
    value = 0;
    return BusResult::Ok;
  }
  if (offset >= reg::SS_BASE && offset < reg::SS_BASE + kNumSs * reg::SS_STRIDE &&
      (offset - reg::SS_BASE) % reg::SS_STRIDE == reg::SSFIFO) {
    const unsigned ss = (offset - reg::SS_BASE) / reg::SS_STRIDE;
    Fifo& f = fifo_[ss];
    if (f.count == 0) {   // stale value, underflow flag [V-23]
      ustat_ |= 1u << ss;
      emit(t_s, "fifo_underflow", {{"ss", std::to_string(ss)}}, Level::Warn);
    } else {
      f.tail = (f.tail + 1) % kFifoDepth[ss];
      --f.count;
    }
  }
  return BusResult::Ok;
}

BusResult Core::write(uint32_t offset, uint32_t value, uint32_t mask, double t_s) {
  if (!clk_en_) {
    emit(t_s, "bus_error", {{"reason", "clock_gated"}, {"offset", hex(offset)}}, Level::Error);
    return BusResult::ClockGated;
  }
  advance(t_s);
  bool reserved = false;
  write_reg(offset, value, mask, t_s, reserved);
  if (reserved) {
    emit(t_s, "reserved_access", {{"offset", hex(offset)}, {"access", "write"}}, Level::Warn);
    if (cfg_.reserved_access_faults) return BusResult::Reserved;
  } else {
    emit(t_s, "register_write", {{"offset", hex(offset)}, {"value", hex(value)}, {"mask", hex(mask)}}, Level::Trace);
  }
  changed();
  return BusResult::Ok;
}

void Core::write_reg(uint32_t o, uint32_t v, uint32_t mask, double t_s, bool& reserved) {
  reserved = false;
  auto store = [&](uint32_t& r, uint32_t wm) { r = (r & ~(mask & wm)) | (v & mask & wm); };
  const uint32_t w1 = v & mask;   // write-one bits
  if (o >= reg::SS_BASE && o < reg::SS_BASE + kNumSs * reg::SS_STRIDE) {
    const unsigned ss = (o - reg::SS_BASE) / reg::SS_STRIDE;
    const uint32_t steps = nibble_mask(kFifoDepth[ss]);
    switch ((o - reg::SS_BASE) % reg::SS_STRIDE) {
      case reg::SSMUX: store(ssmux_[ss], steps); return;
      case reg::SSCTL: store(ssctl_[ss], steps); return;
      case reg::SSFIFO: case reg::SSFSTAT: return;   // read only: write ignored
      case reg::SSOP: store(ssop_[ss], steps & 0x11111111u); return;
      case reg::SSDC: store(ssdc_[ss], steps); return;
      default: reserved = true; return;
    }
  }
  if (o >= reg::DCCTL0 && o < reg::DCCTL0 + 4 * kNumDc) { store(dcctl_[(o - reg::DCCTL0) / 4], 0x1F1F); return; }
  if (o >= reg::DCCMP0 && o < reg::DCCMP0 + 4 * kNumDc) { store(dccmp_[(o - reg::DCCMP0) / 4], 0x0FFF0FFF); return; }
  switch (o) {
    case reg::ACTSS:
      store(actss_, 0xF);
      abort_disabled(t_s);
      arm_always(t_s);
      return;
    case reg::RIS: return;
    case reg::IM: store(im_, 0x000F000F); return;
    case reg::ISC:
      ris_ &= ~(w1 & 0xF);
      if (w1 & 0xF0000) ris_ &= ~bits::RIS_INRDC;   // [V-16]
      return;
    case reg::OSTAT: ostat_ &= ~(w1 & 0xF); return;
    case reg::EMUX: store(emux_, 0xFFFF); arm_always(t_s); return;
    case reg::USTAT: ustat_ &= ~(w1 & 0xF); return;
    case reg::TSSEL: store(tssel_, 0x30303030); return;
    case reg::SSPRI: store(sspri_, 0x3333); return;
    case reg::SPC: store(spc_, 0xF); return;
    case reg::PSSI: {
      const uint32_t ss_bits = w1 & 0xF;
      if (w1 & bits::PSSI_SYNCWAIT) sync_latch_ |= ss_bits & actss_;
      else
        for (unsigned ss = 0; ss < kNumSs; ++ss)
          if (ss_bits & (1u << ss)) pend(ss, t_s, "processor");   // EMUX not checked [V-12]
      if (w1 & bits::PSSI_GSYNC) {
        for (unsigned ss = 0; ss < kNumSs; ++ss)
          if (sync_latch_ & (1u << ss)) pend(ss, t_s, "gsync");
        sync_latch_ = 0;
        ++gsync_cnt_;
        emit(t_s, "gsync", {}, Level::Debug);
      }
      return;
    }
    case reg::SAC: store(sac_, 0x7); return;
    case reg::DCISC:
      dcisc_ &= ~(w1 & 0xFF);
      if (dcisc_ == 0) ris_ &= ~bits::RIS_INRDC;   // [V-16]
      return;
    case reg::CTL: store(ctl_, 0x1); return;
    case reg::TMLB: store(tmlb_, 0x1); return;   // stored only, loopback not modelled
    case reg::DCRIC:
      for (unsigned d = 0; d < kNumDc; ++d) {
        if (w1 & (1u << d)) dc_int_[d] = DcSide{};
        if (w1 & (1u << (16 + d))) dc_trg_[d] = DcSide{};
      }
      return;
    case reg::PP: return;
    case reg::PC: store(pc_, 0xF); return;
    case reg::CC: {
      const bool was = running();
      store(cc_, 0xF);
      clock_transition(was, t_s);
      return;
    }
    default: reserved = true; return;
  }
}

}  // namespace dt::soc::tm4c123::adc
