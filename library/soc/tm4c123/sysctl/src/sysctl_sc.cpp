// SPDX-License-Identifier: Apache-2.0
// TM4C123GH6PM System Control SystemC/TLM wrapper. All signal writes happen in
// update_method (one writer process, SC_ONE_WRITER safe); bus accesses only
// change the core and notify that method.
#include "dt/soc/tm4c123/sysctl/sysctl_sc.hpp"

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <functional>

namespace dt::soc::tm4c123::sysctl {

using dt::common::write_if_bound;
using sc_core::SC_SEC;
using sc_core::SC_ZERO_TIME;
using sc_core::sc_time;

Sysctl::Sysctl(sc_core::sc_module_name name, const Params& params)
    : sc_core::sc_module(name),
      bus("bus"),
      sysclk_hz("sysclk_hz"), pwm_clk_hz("pwm_clk_hz"), piosc_hz("piosc_hz"), mosc_hz("mosc_hz"),
      lfiosc_hz("lfiosc_hz"), hib_clk_hz("hib_clk_hz"), adc_clk_hz("adc_clk_hz"), usbpll_hz("usbpll_hz"), por("por"),
      irq("irq"), sys_reset("sys_reset"), ext_reset("ext_reset"),
      sysresetreq("sysresetreq"), wdt0_reset("wdt0_reset"), wdt1_reset("wdt1_reset"),
      sleeping("sleeping"), sleepdeep("sleepdeep"), gpiohbctl("gpiohbctl"), nv_forward("nv_forward"),
      params_(params), core_(params.core), regs_("regs"), fwd_("fwd") {
  core_.set_source_name(basename());
  for (unsigned c = 0; c < kNumClasses; ++c) {
    const std::string n = kClasses[c].name;
    clk_en_.emplace_back(new SignalOutVec((n + "_clk_en").c_str(), kClasses[c].count));
    rst_.emplace_back(new ResetOutVec((n + "_rst").c_str(), kClasses[c].count));
  }

  bus.register_b_transport(this, &Sysctl::b_transport);
  bus.register_transport_dbg(this, &Sysctl::transport_dbg);
  fwd_.bind(regs_.socket);
  regs_.set_reserved_reads_zero(params_.reserved_reads_zero);
  regs_.set_access_latency(sc_time(params_.access_latency_s, SC_SEC));
  for (uint32_t off : core_.mapped_offsets()) {
    dt::common::RegHooks h;
    h.read = [this, off] { return core_.read(off, access_now_); };
    h.write = [this, off](uint32_t v) { core_.write(off, v, access_now_); };
    h.peek = [this, off] { return core_.peek(off); };
    regs_.add(off, core_.reg_name(off), std::move(h));
  }

  // Resets the core decides on itself (MOSC failure) also drive sys_reset.
  core_.set_reset_request_handler([this](uint32_t cause) { do_reset(cause); });

  SC_METHOD(update_method);
  sensitive << timer_ev_ << refresh_ev_;
}

Sysctl::SignalOutVec* Sysctl::clk_en_by_name(const std::string& n) {
  for (unsigned c = 0; c < kNumClasses; ++c)
    if (n == std::string(kClasses[c].name) + "_clk_en") return clk_en_[c].get();
  return nullptr;
}
Sysctl::ResetOutVec* Sysctl::rst_by_name(const std::string& n) {
  for (unsigned c = 0; c < kNumClasses; ++c)
    if (n == std::string(kClasses[c].name) + "_rst") return rst_[c].get();
  return nullptr;
}

void Sysctl::end_of_elaboration() {
  auto spawn = [](const sc_core::sc_event& ev, std::function<void()> fn, const char* nm) {
    sc_core::sc_spawn_options o;
    o.spawn_method();
    o.dont_initialize();
    o.set_sensitivity(&ev);
    sc_core::sc_spawn(std::move(fn), sc_core::sc_gen_unique_name(nm), &o);
  };
  if (ext_reset.size()) spawn(ext_reset->value_changed_event(), [this] { on_ext_reset(); }, "ext_reset_m");
  if (por.size()) spawn(por->value_changed_event(), [this] { on_por(); }, "por_m");
  if (sysresetreq.size())
    spawn(sysresetreq->value_changed_event(), [this] { on_pulse(&sysresetreq, bits::RESC_SW); }, "srr_m");
  if (wdt0_reset.size())
    spawn(wdt0_reset->value_changed_event(), [this] { on_pulse(&wdt0_reset, bits::RESC_WDT0); }, "wdt0_m");
  if (wdt1_reset.size())
    spawn(wdt1_reset->value_changed_event(), [this] { on_pulse(&wdt1_reset, bits::RESC_WDT1); }, "wdt1_m");
  if (sleeping.size()) spawn(sleeping->value_changed_event(), [this] { on_sleep(); }, "sleep_m");
  if (sleepdeep.size()) spawn(sleepdeep->value_changed_event(), [this] { on_sleep(); }, "sleepdeep_m");
}

// Flash non-volatile registers that live in this window but belong to the memory model
// (TI hw_flash.h): RMCTL, BOOTCFG, USER_REG0..3, FMPRE0..3, FMPPE0..3.
bool Sysctl::is_flash_nv_offset(uint32_t w) {
  return w == 0x0F0 || w == 0x1D0 || (w >= 0x1E0 && w <= 0x1EC) || (w >= 0x200 && w <= 0x20C) ||
         (w >= 0x400 && w <= 0x40C);
}

void Sysctl::b_transport(tlm::tlm_generic_payload& gp, sc_time& delay) {
  if (nv_forward.size() && is_flash_nv_offset(static_cast<uint32_t>(gp.get_address() & ~3ull))) {
    nv_forward->b_transport(gp, delay);  // offset unchanged
    return;
  }
  access_now_ = (sc_core::sc_time_stamp() + delay).to_seconds();
  const uint64_t gen = core_.output_generation();
  fwd_->b_transport(gp, delay);
  if (gp.get_response_status() == tlm::TLM_ADDRESS_ERROR_RESPONSE)
    core_.publisher().emit(access_now_, "unmapped_access",
                           {{"offset", std::to_string(gp.get_address())}, {"write", gp.is_write() ? "1" : "0"}},
                           dt::obs::Level::Warn);
  if (core_.output_generation() != gen) refresh_ev_.notify(SC_ZERO_TIME);
  schedule();
}

// Debug access: reads have no side effects (peek); writes go to the model
// (a debugger writing RCC changes the clock), see PROPOSALS_sysctl.md P-2.
unsigned Sysctl::transport_dbg(tlm::tlm_generic_payload& gp) {
  if (nv_forward.size() && is_flash_nv_offset(static_cast<uint32_t>(gp.get_address() & ~3ull)))
    return nv_forward->transport_dbg(gp);
  const uint64_t addr = gp.get_address();
  const unsigned len = gp.get_data_length();
  if (!(len == 1 || len == 2 || len == 4) || (addr & (len - 1)) || addr >= reg::WINDOW_SIZE) return 0;
  const uint32_t word = static_cast<uint32_t>(addr & ~3ull);
  if (!core_.is_mapped(word)) {
    if (!params_.reserved_reads_zero) return 0;
    if (gp.is_read()) std::memset(gp.get_data_ptr(), 0, len);
    return len;
  }
  const unsigned shift = static_cast<unsigned>(addr & 3) * 8;
  const uint32_t lane = len == 4 ? 0xFFFFFFFFu : ((1u << (len * 8)) - 1) << shift;
  const uint32_t cur = core_.peek(word);
  if (gp.is_read()) {
    dt::common::store_le(gp.get_data_ptr(), len, (cur & lane) >> shift);
  } else if (gp.is_write()) {
    const uint32_t in = static_cast<uint32_t>(dt::common::load_le(gp.get_data_ptr(), len)) << shift;
    core_.write(word, (cur & ~lane) | (in & lane), now_s());
    kick();
  }
  return len;
}

void Sysctl::schedule() {
  double d = core_.next_deadline();
  if (hold_active_ && !pin_held()) d = std::min(d, release_at_);
  if (d == kNever) return;
  // A deadline less than one time resolution ahead must not round to zero: the method would
  // wake again in the same instant forever (seen after a software reset, 2026-12-18).
  timer_ev_.notify(dt::common::time_until(d, now_s()));
}

void Sysctl::do_reset(uint32_t cause) {
  const double now = now_s();
  core_.system_reset(cause, now);
  hold_active_ = true;
  core_.set_reset_hold(true, now);
  release_at_ = now + params_.reset_hold_s;
  kick();
}

void Sysctl::on_ext_reset() {
  const bool held = ext_reset->read();
  if (held == ext_held_) return;
  ext_held_ = held;
  if (held) {
    do_reset(bits::RESC_EXT);
  } else {
    release_at_ = now_s();  // released with the pin
    kick();
  }
}

void Sysctl::on_por() {
  const bool held = por->read();
  if (held == por_held_) return;
  por_held_ = held;
  if (held) {
    do_reset(bits::RESC_POR);
  } else {
    release_at_ = now_s();
    kick();
  }
}

void Sysctl::on_pulse(dt::common::SignalInPort* port, uint32_t cause) {
  if ((*port)->read()) do_reset(cause);  // rising edge
}

void Sysctl::on_sleep() {
  const bool s = dt::common::read_or(sleeping, false);
  const bool d = dt::common::read_or(sleepdeep, false);
  core_.set_power_mode(s ? (d ? PowerMode::DeepSleep : PowerMode::Sleep) : PowerMode::Run, now_s());
  kick();
}

void Sysctl::update_method() {
  const double now = now_s();
  core_.advance(now);
  if (hold_active_ && !pin_held() && release_at_ <= now) {
    hold_active_ = false;
    release_at_ = kNever;
    core_.set_reset_hold(false, now);
  }
  refresh_outputs();
  schedule();
}

void Sysctl::refresh_outputs() {
  const ClockState& c = core_.clocks();
  write_if_bound(sysclk_hz, c.sysclk_hz);
  write_if_bound(pwm_clk_hz, c.pwm_hz);
  write_if_bound(piosc_hz, c.piosc_hz);
  write_if_bound(mosc_hz, c.mosc_hz);
  write_if_bound(lfiosc_hz, c.lfiosc_hz);
  write_if_bound(hib_clk_hz, c.hib_hz);
  write_if_bound(irq, core_.irq());
  write_if_bound(sys_reset, hold_active_ || pin_held());
  write_if_bound(usbpll_hz, c.usbpll_locked ? 60e6 : 0.0);
  write_if_bound(adc_clk_hz, c.pll_locked && c.pll_vco_hz > 0.0 ? c.pll_vco_hz / 25.0 : c.sysclk_hz);
  write_if_bound(gpiohbctl, core_.gpiohbctl() & 0x3Fu);  // port select bits only (A-16)
  for (unsigned cl = 0; cl < kNumClasses; ++cl) {
    for (unsigned i = 0; i < kClasses[cl].count; ++i) {
      const PeriphState s = core_.periph(static_cast<Periph>(cl), i);
      write_if_bound((*clk_en_[cl])[i], s.clk_en);
      write_if_bound((*rst_[cl])[i], s.in_reset);
    }
  }
}

}  // namespace dt::soc::tm4c123::sysctl
