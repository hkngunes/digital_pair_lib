// SPDX-License-Identifier: Apache-2.0
// C2000 control peripherals together: frames, triggers, sync chain, X-BARs, pins.
#include "dt/soc/c2000/control.hpp"

#include <algorithm>

namespace dt::soc::c2000 {

namespace {
// GPIO pin functions for the control units (C2000Ware f2838x pin_map.h; the F2837xD table is the
// same without ePWM13-16): {pin, mux = (GMUX << 2) | MUX, kind, unit}. kind: 0 EPWMxA, 1 EPWMxB,
// 2 EQEPxA, 3 EQEPxB, 4 EQEPxS (strobe), 5 EQEPxI (index); unit 1-based.
struct PinMap { uint8_t pin, mux, kind, unit; };
constexpr PinMap kPinMap[] = {
  {0,1,0,1},{1,1,1,1},{2,1,0,2},{3,1,1,2},{4,1,0,3},{5,1,1,3},{6,1,0,4},{6,5,2,3},{7,1,1,4},{7,5,3,3},
  {8,1,0,5},{8,5,4,3},{9,1,1,5},{9,5,5,3},{10,1,0,6},{10,5,2,1},{11,1,1,6},{11,5,3,1},{12,1,0,7},
  {12,5,4,1},{13,1,1,7},{13,5,5,1},{14,1,0,8},{15,1,1,8},{16,5,0,9},{17,5,1,9},{18,5,0,10},{19,5,1,10},
  {20,1,2,1},{20,5,0,11},{21,1,3,1},{21,5,1,11},{22,1,4,1},{22,5,0,12},{23,1,5,1},{23,5,1,12},
  {24,2,2,2},{24,13,0,13},{25,2,3,2},{25,13,1,13},{26,2,5,2},{26,13,0,14},{27,2,4,2},{27,13,1,14},
  {28,6,2,3},{28,13,0,15},{29,6,3,3},{29,13,1,15},{30,6,4,3},{30,13,0,16},{31,6,5,3},{31,13,1,16},
  {50,1,2,1},{51,1,3,1},{52,1,4,1},{53,1,5,1},{54,5,2,2},{55,5,3,2},{56,5,4,2},{57,5,5,2},
  {62,5,2,3},{63,5,3,3},{64,5,4,3},{65,5,5,3},{78,6,2,2},{79,6,3,2},{80,6,4,2},{81,6,5,2},
  {96,5,2,1},{97,5,3,1},{98,5,4,1},{99,5,5,1},{100,5,2,2},{101,5,3,2},{102,5,4,2},{103,5,5,2},
  {104,5,2,3},{105,5,3,3},{106,5,4,3},{107,5,5,3},
  {137,1,0,13},{138,1,1,13},{139,1,0,14},{140,1,1,14},{141,1,0,15},{142,1,1,15},{143,1,0,16},{144,1,1,16},
  {145,1,0,1},{146,1,1,1},{147,1,0,2},{148,1,1,2},{149,1,0,3},{150,1,1,3},{151,1,0,4},{152,1,1,4},
  {153,1,0,5},{154,1,1,5},{155,1,0,6},{156,1,1,6},{157,1,0,7},{158,1,1,7},{159,1,0,8},{160,1,1,8},
  {161,1,0,9},{162,1,1,9},{163,1,0,10},{164,1,1,10},{165,1,0,11},{166,1,1,11},{167,1,0,12},{168,1,1,12},
};
// ePWM X-BAR outputs in register order (hw_epwmxbar.h: TRIP4, 5, 7, 8, 9, 10, 11, 12)
constexpr unsigned kTrips[8] = {4, 5, 7, 8, 9, 10, 11, 12};
// F2837xD sync chain: source ePWM of each EPWMxSYNCI (SYNCSELECT at reset) [A-XB3]
constexpr unsigned kChain379[13] = {0, 0, 1, 2, 1, 4, 5, 4, 7, 8, 7, 10, 11};
}  // namespace

// A unit's bus frame: after a write, the signals it caused (SOC, sync) run before the CPU goes on.
class ControlUnits::UnitFrame : public Peripheral {
 public:
  UnitFrame(ControlUnits& cu, Peripheral& p) : cu_(cu), p_(p) {}
  const char* kind() const override { return p_.kind(); }
  uint16_t read(uint32_t off, const BusCtx& c) override { return p_.read(off, c); }
  void write(uint32_t off, uint16_t v, const BusCtx& c) override { p_.write(off, v, c); cu_.flush(); }
 private:
  ControlUnits& cu_;
  Peripheral& p_;
};

// INPUTXBAR (0x7900): INPUT1..16SELECT = GPIO number, INPUTSELECTLOCK; EALLOW.
class ControlUnits::InputXbar : public Peripheral {
 public:
  explicit InputXbar(ControlUnits& cu) : cu_(cu) {}
  const char* kind() const override { return "inputxbar"; }
  uint16_t read(uint32_t off, const BusCtx&) override { return off < r.size() ? r[off] : 0; }
  void write(uint32_t off, uint16_t v, const BusCtx& c) override {
    if (off >= r.size()) return;
    if (!c.eallow && !c.debug) { if (cu_.on_protected_write) cu_.on_protected_write("INPUTXBAR"); return; }
    if (off < 16 && (r[0x1E] >> off & 1)) return;   // INPUTSELECTLOCK
    r[off] = v;
    cu_.update_trips();
  }
  void reset() override { r.fill(0); }
  std::array<uint16_t, 0x20> r{};
 private:
  ControlUnits& cu_;
};

// EPWMXBAR (0x7A00): TRIPxMUX0TO15CFG / MUX16TO31CFG, TRIPxMUXENABLE, TRIPOUTINV; EALLOW.
class ControlUnits::EpwmXbar : public Peripheral {
 public:
  explicit EpwmXbar(ControlUnits& cu) : cu_(cu) {}
  const char* kind() const override { return "epwmxbar"; }
  uint16_t read(uint32_t off, const BusCtx&) override { return off < r.size() ? r[off] : 0; }
  void write(uint32_t off, uint16_t v, const BusCtx& c) override {
    if (off >= r.size()) return;
    if (!c.eallow && !c.debug) { if (cu_.on_protected_write) cu_.on_protected_write("EPWMXBAR"); return; }
    r[off] = v;
    cu_.update_trips();
  }
  void reset() override { r.fill(0); }
  std::array<uint16_t, 0x40> r{};
 private:
  ControlUnits& cu_;
};

ControlUnits::ControlUnits(const ControlConfig& cfg, Gpio& gpio) : cfg_(cfg), gpio_(gpio) {
  auto prot = [this](const std::string& r) { if (on_protected_write) on_protected_write(r); };
  auto irq = [this](Unit u, unsigned i, unsigned g, unsigned b) { if (on_irq) on_irq(u, i, g, b); };
  for (unsigned n = 1; n <= cfg_.epwms; ++n) {
    auto e = std::make_unique<Epwm>(n, cfg_.f2838x);
    e->on_output = [this, n](unsigned ch, PinDrive d) { epwm_out(n, ch, d); };
    e->on_int = [irq, n] { irq(Unit::Epwm, n, 3, n); };
    e->on_tz_int = [irq, n] { irq(Unit::EpwmTz, n, 2, n); };
    e->on_soc = [this, n](unsigned w) { defer([this, n, w] { soc(n, w); }); };
    e->on_sync_out = [this, n] { defer([this, n] { epwm_sync_out(n); }); };
    e->on_pwmsync = [this, n] {
      defer([this, n] {
        for (auto& c : cmpss_)
          if (((c->read(0x04, BusCtx{}) >> 1) & 0xFu) + 1u == n) c->pwm_sync();   // RAMPSOURCE [A-CMP5]
      });
    };
    e->on_protected_write = prot;
    epwm_.push_back(std::move(e));
  }
  static const uint8_t int1_bit[4] = {1, 2, 3, 6};
  for (unsigned x = 0; x < 4; ++x) {
    auto a = std::make_unique<Adc>(x);
    a->vin = [this, x](unsigned ch) { return ain_[x][ch & 15]; };
    a->vrefhi = cfg_.vrefhi;
    a->on_int = [irq, x](unsigned k) {
      if (k == 1) irq(Unit::Adc, x, 1, int1_bit[x]);
      else irq(Unit::Adc, x, 10, 4 * x + k);   // ADCA2-4 10.2-4, ADCB 10.6-8, ADCC 10.10-12, ADCD 10.14-16
    };
    a->on_protected_write = prot;
    adc_res_.push_back(std::make_unique<AdcResultFrame>(*a));
    adc_.push_back(std::move(a));
  }
  ain_.assign(4, {});
  for (unsigned n = 1; n <= cfg_.eqeps; ++n) {
    auto q = std::make_unique<Eqep>(n);
    q->on_int = [irq, n] { irq(Unit::Eqep, n, 5, n); };
    eqep_.push_back(std::move(q));
  }
  qep_pin_.assign(cfg_.eqeps, {-1, -1, -1, -1});
  for (unsigned n = 1; n <= cfg_.cmpss; ++n) {
    auto c = std::make_unique<Cmpss>(n);
    c->vdda = c->vdac = cfg_.vdda;
    c->on_trip_change = [this] { update_trips(); };
    c->on_protected_write = prot;
    cmpss_.push_back(std::move(c));
  }
  ixbar_ = std::make_unique<InputXbar>(*this);
  exbar_ = std::make_unique<EpwmXbar>(*this);

  auto frame = [this](uint32_t base, uint32_t size, Peripheral& p) {
    wrap_.push_back(std::make_unique<UnitFrame>(*this, p));
    frames_.push_back({base, size, wrap_.back().get()});
  };
  for (unsigned x = 0; x < 4; ++x) frames_.push_back({0x0B00 + 0x20 * x, 0x20, adc_res_[x].get()});
  for (unsigned n = 0; n < epwm_.size(); ++n) frame(0x4000 + 0x100 * n, 0x100, *epwm_[n]);
  for (unsigned n = 0; n < eqep_.size(); ++n) frame(0x5100 + 0x40 * n, 0x40, *eqep_[n]);
  for (unsigned n = 0; n < cmpss_.size(); ++n) frame(0x5C80 + 0x20 * n, 0x20, *cmpss_[n]);
  for (unsigned x = 0; x < 4; ++x) frame(0x7400 + 0x80 * x, 0x80, *adc_[x]);
  frame(0x7900, 0x20, *ixbar_);
  frame(0x7A00, 0x40, *exbar_);

  pin_fns_.assign(gpio_.pins(), {});
  pin_out_.assign(gpio_.pins(), -1);
  for (const PinMap& m : kPinMap) {
    if (m.pin >= gpio_.pins()) continue;
    if (m.kind <= 1 && m.unit > cfg_.epwms) continue;
    if (m.kind >= 2 && m.unit > cfg_.eqeps) continue;
    pin_fns_[m.pin].push_back({m.mux, m.kind, m.unit});
  }
}

ControlUnits::~ControlUnits() = default;

void ControlUnits::reset() {
  queue_.clear();
  for (auto& e : epwm_) e->reset();
  for (auto& a : adc_) a->reset();
  for (auto& q : eqep_) q->reset();
  for (auto& c : cmpss_) c->reset();
  ixbar_->reset();
  exbar_->reset();
  trip_.fill(false);   // the INPUTn levels are the pins' (update_trips)
  std::fill(pin_out_.begin(), pin_out_.end(), int16_t(-1));
  remap_pins();
  update_trips();
  queue_.clear();
}

void ControlUnits::set_clocks(double sysclk_hz, double epwmclk_hz, bool tbclksync) {
  for (auto& e : epwm_) { e->set_epwmclk_hz(epwmclk_hz); e->set_tbclksync(tbclksync); }
  for (auto& a : adc_) a->set_sysclk_hz(sysclk_hz);
  for (auto& q : eqep_) q->set_sysclk_hz(sysclk_hz);
}

// ---------------------------------------------------------------- time
uint64_t ControlUnits::ps_to_event() const {
  uint64_t m = ~uint64_t(0);
  for (auto& e : epwm_) m = std::min(m, e->ps_to_event());
  for (auto& a : adc_) m = std::min(m, a->ps_to_event());
  for (auto& q : eqep_) m = std::min(m, q->ps_to_event());
  return m;
}

void ControlUnits::advance(uint64_t ps) {
  while (ps) {
    const uint64_t dt = std::min(ps, std::max<uint64_t>(1, ps_to_event()));
    // ADCs and eQEPs first: a SOC from an ePWM at the end of this step finds them there
    for (auto& a : adc_) a->advance(dt);
    for (auto& q : eqep_) q->advance(dt);
    for (auto& e : epwm_) e->advance(dt);
    flush();
    ps -= dt;
  }
}

void ControlUnits::flush() {
  if (flushing_) return;
  flushing_ = true;
  for (size_t i = 0; i < queue_.size() && i < 100000; ++i) {
    auto f = std::move(queue_[i]);
    f();
  }
  queue_.clear();
  flushing_ = false;
}

// ---------------------------------------------------------------- signals between units
void ControlUnits::soc(unsigned n, unsigned which) {
  const unsigned trig = n <= 12 ? 5 + 2 * (n - 1) + which : 32 + 2 * (n - 13) + which;   // adc.h ADC_Trigger
  for (auto& a : adc_) a->trigger(trig);
}

void ControlUnits::cpu_timer_tint(unsigned cpu, unsigned timer) {
  const unsigned trig = cpu == 2 ? 29 + timer : 1 + timer;
  for (auto& a : adc_) a->trigger(trig);
  flush();
}

void ControlUnits::epwm_sync_out(unsigned n) {
  for (unsigned m = 1; m <= epwm_.size(); ++m) {
    if (m == n) continue;
    const unsigned src = cfg_.f2838x ? epwm(m).syncin_sel() : (m < 13 ? kChain379[m] : 0);
    if (src == n) epwm(m).sync_in();
  }
}

bool ControlUnits::trip_out(unsigned k) const { return k < trip_.size() && trip_[k]; }
bool ControlUnits::input_xbar(unsigned n) const { return n < inx_.size() && inx_[n]; }

void ControlUnits::update_trips() {
  for (unsigned n = 1; n <= 16; ++n) {
    const bool lv = gpio_.level(ixbar_->r[n - 1]);
    const bool changed = inx_[n] != lv;
    inx_[n] = lv;
    if (changed && on_input_xbar) on_input_xbar(n, lv);
  }
  const auto& r = exbar_->r;
  for (unsigned i = 0; i < 8; ++i) {
    const uint32_t lo = r[4 * i] | (uint32_t(r[4 * i + 1]) << 16);
    const uint32_t en = r[0x20 + 2 * i] | (uint32_t(r[0x21 + 2 * i]) << 16);
    bool out = false;
    for (unsigned m = 0; m < 16 && !out; ++m) {   // MUX0-15: CMPSS1-8, INPUTXBAR1-8 [A-XB2]
      if (!(en >> m & 1)) continue;
      const unsigned sel = (lo >> (2 * m)) & 3, c = m / 2 + 1;
      const bool have = c <= cmpss_.size();
      if (m % 2 == 0) {
        if (sel == 0 && have) out = cmpss(c).ctrip_h();
        if (sel == 1 && have) out = cmpss(c).ctrip_h() || cmpss(c).ctrip_l();
      } else {
        if (sel == 0 && have) out = cmpss(c).ctrip_l();
        if (sel == 1) out = inx_[c];
      }
    }
    trip_[kTrips[i]] = out ^ bool(r[0x38] >> i & 1);   // TRIPOUTINV
  }
  for (auto& e : epwm_) {
    for (unsigned k : kTrips) e->set_tripin(k, trip_[k]);
    for (unsigned k = 1; k <= 3; ++k) {
      e->set_tripin(k, inx_[k]);
      e->set_tz(k, !inx_[k]);   // TZ1-3 = INPUT1-3, active low [A-XB1]
    }
    e->set_tripin(6, inx_[6]);
  }
}

// ---------------------------------------------------------------- pins
void ControlUnits::remap_pins() {
  for (auto& q : qep_pin_) q = {-1, -1, -1, -1};
  for (unsigned pin = 0; pin < pin_fns_.size(); ++pin) {
    if (pin_fns_[pin].empty()) continue;
    const unsigned mux = gpio_.mux(pin);
    int16_t out = -1;
    for (const PinFn& f : pin_fns_[pin]) {
      if (f.mux != mux) continue;
      if (f.kind <= 1) out = int16_t((f.unit - 1) * 2 + f.kind);
      else qep_pin_[f.unit - 1][f.kind == 4 ? unsigned(Eqep::S) : f.kind == 5 ? unsigned(Eqep::I) : unsigned(f.kind - 2)] = int16_t(pin);
    }
    if (out != pin_out_[pin]) {
      pin_out_[pin] = out;
      gpio_.set_alt(pin, out < 0 ? -1 : int(epwm_[out / 2]->out(out % 2)));
    }
  }
  for (unsigned n = 0; n < eqep_.size(); ++n)
    for (unsigned s = 0; s < 4; ++s)
      if (qep_pin_[n][s] >= 0) eqep_[n]->set_input(Eqep::Input(s), gpio_.level(unsigned(qep_pin_[n][s])));
  update_trips();
}

void ControlUnits::epwm_out(unsigned n, unsigned ch, PinDrive d) {
  const int16_t id = int16_t((n - 1) * 2 + ch);
  for (unsigned pin = 0; pin < pin_out_.size(); ++pin)
    if (pin_out_[pin] == id) gpio_.set_alt(pin, int(d));
}

void ControlUnits::pin_changed(unsigned pin) {
  const bool lv = gpio_.level(pin);
  for (unsigned n = 0; n < eqep_.size(); ++n)
    for (unsigned s = 0; s < 4; ++s)
      if (qep_pin_[n][s] == int16_t(pin)) eqep_[n]->set_input(Eqep::Input(s), lv);
  for (unsigned k = 0; k < 16; ++k)
    if (ixbar_->r[k] == pin) { update_trips(); break; }
  flush();
}

// ---------------------------------------------------------------- analog
void ControlUnits::set_analog(unsigned adc, unsigned ch, double volts) {
  if (adc < ain_.size() && ch < 16) ain_[adc][ch] = volts;
}

double ControlUnits::analog(unsigned adc, unsigned ch) const {
  return adc < ain_.size() && ch < 16 ? ain_[adc][ch] : 0.0;
}

void ControlUnits::set_cmpss_input(unsigned n, Cmpss::Pin p, double volts) {
  if (n >= 1 && n <= cmpss_.size()) cmpss(n).set_input(p, volts);
  flush();
}

}  // namespace dt::soc::c2000
