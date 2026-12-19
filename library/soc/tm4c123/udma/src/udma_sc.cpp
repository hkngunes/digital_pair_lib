// SPDX-License-Identifier: Apache-2.0
#include "dt/soc/tm4c123/udma/udma_sc.hpp"

#include <algorithm>
#include <cstring>
#include <stdexcept>

#include "dt/common/bus.hpp"

namespace dt::soc::tm4c123::udma {

using namespace sc_core;

namespace {
Config make_config(const Params& p) {
  Config c;
  c.clk_hz = p.clk_hz;
  c.arb_overhead_cycles = p.arb_overhead_cycles;
  c.element_cycles = p.element_cycles;
  return c;
}
sc_time ps_time(Ps p) { return sc_time(static_cast<double>(p), SC_PS); }
Ps time_ps(const sc_time& t) { return to_ps(t.to_seconds()); }
}  // namespace

Udma::Udma(sc_module_name name, const Params& p)
    : sc_module(name), bus("bus"), master("master"), req("req", kNumSources), sreq("sreq", kNumSources),
      done("done", kNumSources), irq_sw("irq_sw"), irq_err("irq_err"), clk_hz("clk_hz"), clk_en("clk_en"),
      reset("reset"), params_(p), core_(make_config(p)) {
  core_.publisher().set_source(basename());
  bus.register_b_transport(this, &Udma::b_transport);
  bus.register_transport_dbg(this, &Udma::transport_dbg);
  core_.mem_read = [this](uint32_t a, unsigned n, uint32_t& v, Ps& d) { return mem_access(false, a, n, v, d); };
  core_.mem_write = [this](uint32_t a, unsigned n, uint32_t v, Ps& d) { return mem_access(true, a, n, v, d); };
  core_.on_done = [this](unsigned src, Ps at) { pulse(done[src], at); };
  core_.on_sw_done = [this](unsigned, Ps at) { pulse(irq_sw, at); };
  core_.on_error_irq = [this](bool lvl, Ps at) { schedule(at, [this, lvl] { dt::common::write_if_bound(irq_err, lvl); }); };
  // The engine runs whole arbitrations (bus calls through the router into targets) on its
  // own coroutine stack: give it room (SystemC's default is small).
  SC_THREAD(engine_thread);
  set_stack_size(512 * 1024);
  SC_THREAD(output_thread);
  SC_THREAD(inputs_thread);
  set_stack_size(128 * 1024);
}

dt::dma::ReqInPort& Udma::req_port(const std::string& s) {
  const int i = source_by_name(s.c_str());
  if (i < 0) throw std::invalid_argument("udma: unknown request source '" + s + "'");
  return req[i];
}
dt::dma::ReqInPort& Udma::sreq_port(const std::string& s) {
  const int i = source_by_name(s.c_str());
  if (i < 0) throw std::invalid_argument("udma: unknown request source '" + s + "'");
  return sreq[i];
}
dt::dma::DoneOutPort& Udma::done_port(const std::string& s) {
  const int i = source_by_name(s.c_str());
  if (i < 0) throw std::invalid_argument("udma: unknown request source '" + s + "'");
  return done[i];
}

void Udma::start_of_simulation() {
  for (auto& d : done) dt::common::write_if_bound(d, false);
  dt::common::write_if_bound(irq_sw, false);
  dt::common::write_if_bound(irq_err, false);
}

Ps Udma::now_ps(const sc_time& delay) {
  const Ps t = time_ps(sc_time_stamp() + delay);
  last_ps_ = std::max(last_ps_, t);
  return last_ps_;
}

void Udma::schedule(Ps at, std::function<void()> fn) {
  outq_.emplace(at, std::move(fn));
  out_kick_.notify(SC_ZERO_TIME);
}

void Udma::pulse(dt::common::SignalOutPort& port, Ps at) {
  if (port.size() == 0) return;
  schedule(at, [&port] { port->write(true); });
  schedule(at + to_ps(params_.pulse_ns * 1e-9), [&port] { port->write(false); });
}

bool Udma::runnable() const {
  if (in_reset_) return false;
  if (clk_en.size() > 0 && !clk_en->read()) return false;
  return core_.has_work();
}

bool Udma::mem_access(bool write, uint32_t addr, unsigned size, uint32_t& v, Ps& delay) {
  unsigned char data[4] = {};
  tlm::tlm_generic_payload gp;
  dt::common::BusAttr attr;
  attr.master_id = params_.master_id;
  attr.privileged = true;
  if (write) dt::common::store_le(data, size, v);
  dt::common::make_access(gp, write ? tlm::TLM_WRITE_COMMAND : tlm::TLM_READ_COMMAND, addr, data, size);
  // The extension lives on this stack frame: detach it even if a target throws (an
  // sc_report error unwinds through here), or ~tlm_generic_payload would free() it.
  struct Detach {
    tlm::tlm_generic_payload& g;
    dt::common::BusAttr* a;
    ~Detach() { g.clear_extension(a); }
  };
  gp.set_extension(&attr);
  sc_time t = ps_time(delay);
  {
    Detach guard{gp, &attr};
    master->b_transport(gp, t);
  }
  delay = time_ps(t);
  if (!gp.is_response_ok()) return false;
  if (!write) v = static_cast<uint32_t>(dt::common::load_le(data, size));
  return true;
}

void Udma::b_transport(tlm::tlm_generic_payload& gp, sc_time& delay) {
  const uint64_t addr = gp.get_address();
  const unsigned len = gp.get_data_length();
  unsigned char* p = gp.get_data_ptr();
  delay += sc_time(params_.access_latency_ns, SC_NS);
  if (gp.get_byte_enable_ptr()) { gp.set_response_status(tlm::TLM_BYTE_ENABLE_ERROR_RESPONSE); return; }
  if (!(len == 1 || len == 2 || len == 4) || (addr & (len - 1)) || addr >= kWindowSize ||
      gp.get_streaming_width() < len) {
    gp.set_response_status(tlm::TLM_BURST_ERROR_RESPONSE);
    return;
  }
  const Ps now = now_ps(delay);
  if (clk_en.size() > 0 && !clk_en->read()) {
    core_.publisher().emit(to_s(now), "bus_error", {{"reason", "clock_gated"}, {"offset", std::to_string(addr)}},
                           dt::obs::Level::Error);
    gp.set_response_status(tlm::TLM_GENERIC_ERROR_RESPONSE);
    return;
  }
  const uint32_t word = static_cast<uint32_t>(addr & ~3ull);
  const unsigned shift = static_cast<unsigned>(addr & 3) * 8;
  const uint32_t lane = len == 4 ? 0xFFFFFFFFu : ((1u << (len * 8)) - 1) << shift;
  if (!core_.has_register(word)) {
    core_.publisher().emit(to_s(now), "reserved_access",
                           {{"offset", std::to_string(word)}, {"write", gp.is_write() ? "1" : "0"}},
                           dt::obs::Level::Warn);
    if (params_.reserved_access == "fault") { gp.set_response_status(tlm::TLM_ADDRESS_ERROR_RESPONSE); return; }
    if (gp.is_read()) std::memset(p, 0, len);
    gp.set_response_status(tlm::TLM_OK_RESPONSE);
    return;
  }
  if (gp.is_read()) {
    dt::common::store_le(p, len, (core_.read(word, now) & lane) >> shift);
  } else if (gp.is_write()) {
    const uint32_t in = static_cast<uint32_t>(dt::common::load_le(p, len)) << shift;
    // Set/clear registers act on the written bits only; plain registers keep the other lanes.
    const bool plain = word == reg::CTLBASE || word == reg::CFG || (word >= reg::CHMAP0 && word <= reg::CHMAP3);
    const uint32_t old = (plain && len != 4) ? core_.peek(word) : 0;
    core_.write(word, plain ? ((old & ~lane) | (in & lane)) : (in & lane), now);
  }
  gp.set_response_status(tlm::TLM_OK_RESPONSE);
  kick_.notify(SC_ZERO_TIME);
}

unsigned Udma::transport_dbg(tlm::tlm_generic_payload& gp) {
  if (!gp.is_read()) return 0;
  const uint64_t addr = gp.get_address();
  const unsigned len = gp.get_data_length();
  unsigned char* p = gp.get_data_ptr();
  unsigned n = 0;
  for (; n < len && addr + n < kWindowSize; ++n) {
    const uint64_t a = addr + n;
    const uint32_t word = static_cast<uint32_t>(a & ~3ull);
    p[n] = static_cast<unsigned char>(core_.peek(word) >> ((a & 3) * 8));
  }
  return n;
}

void Udma::engine_thread() {
  while (true) {
    if (!runnable()) { wait(kick_); continue; }
    const StepResult r = core_.step(now_ps());
    if (!r.did) { wait(kick_); continue; }
    // The arbitration took r.duration; requests and register writes made meanwhile are
    // seen at the next arbitration (level sources have settled by then, R2).
    wait(ps_time(r.duration));
  }
}

void Udma::output_thread() {
  while (true) {
    if (outq_.empty()) { wait(out_kick_); continue; }
    const Ps t = outq_.begin()->first;
    const Ps now = time_ps(sc_time_stamp());
    if (t > now) { wait(ps_time(t - now), out_kick_); continue; }
    auto fn = std::move(outq_.begin()->second);
    outq_.erase(outq_.begin());
    fn();
  }
}

void Udma::inputs_thread() {
  auto apply = [this] {
    if (clk_hz.size() > 0) core_.set_clk_hz(clk_hz->read());
    for (unsigned i = 0; i < kNumSources; ++i) {
      if (req[i].size() > 0) core_.set_burst_request(i, req[i]->read());
      if (sreq[i].size() > 0) core_.set_single_request(i, sreq[i]->read());
    }
  };
  sc_event_or_list evs;
  bool any = false;
  auto add = [&](auto& port) { if (port.size() > 0) { evs |= port->value_changed_event(); any = true; } };
  add(clk_hz);
  add(clk_en);
  add(reset);
  for (auto& p : req) add(p);
  for (auto& p : sreq) add(p);
  in_reset_ = reset.size() > 0 && reset->read();
  if (in_reset_) core_.reset();
  apply();
  kick_.notify(SC_ZERO_TIME);
  if (!any) return;
  while (true) {
    wait(evs);
    if (reset.size() > 0) {
      const bool r = reset->read();
      if (r && !in_reset_) {
        core_.reset();
        outq_.clear();
        dt::common::write_if_bound(irq_err, false);
      }
      in_reset_ = r;
    }
    apply();
    kick_.notify(SC_ZERO_TIME);
  }
}

}  // namespace dt::soc::tm4c123::udma
