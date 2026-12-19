// SPDX-License-Identifier: Apache-2.0
#define SC_INCLUDE_DYNAMIC_PROCESSES  // sc_spawn for per-IRQ-line methods
#include "dt/cpu/cortex_m4f/cortex_m4f_sc.hpp"

#include <cstdio>
#include <set>

#include "dt/common/bus.hpp"

namespace dt::cpu::cortex_m4f {

using namespace sc_core;

// MemoryPort -> TLM-2.0 (LT, quantum keeper, DMI).
class CortexM4F::Port : public MemoryPort {
 public:
  explicit Port(CortexM4F& o) : o_(o) {}

  bool read(uint32_t addr, unsigned size, uint32_t& v, const MemAttrs& a) override {
    unsigned char buf[4] = {};
    if (!access(tlm::TLM_READ_COMMAND, addr, buf, size, a)) return false;
    v = static_cast<uint32_t>(dt::common::load_le(buf, size));
    return true;
  }
  bool write(uint32_t addr, unsigned size, uint32_t v, const MemAttrs& a) override {
    unsigned char buf[4];
    dt::common::store_le(buf, size, v);
    return access(tlm::TLM_WRITE_COMMAND, addr, buf, size, a);
  }
  uint8_t* direct(uint32_t addr, bool for_write, uint32_t& start, uint32_t& end) override {
    for (auto& r : regions_)
      if (addr >= r.start && addr <= r.end && (!for_write || r.writable)) { start = r.start; end = r.end; return r.ptr; }
    if (denied_.count(addr >> 12)) return nullptr;
    tlm::tlm_generic_payload gp;
    tlm::tlm_dmi dmi;
    unsigned char dummy[4];
    dt::common::make_access(gp, for_write ? tlm::TLM_WRITE_COMMAND : tlm::TLM_READ_COMMAND, addr, dummy, 4);
    if (o_.bus->get_direct_mem_ptr(gp, dmi) && dmi.get_dmi_ptr()) {
      Region r{static_cast<uint32_t>(dmi.get_start_address()), static_cast<uint32_t>(dmi.get_end_address()),
               dmi.get_dmi_ptr() , dmi.is_write_allowed()};
      if (addr >= r.start && addr <= r.end && (!for_write || r.writable) && dmi.is_read_allowed()) {
        regions_.push_back(r);
        start = r.start; end = r.end;
        return r.ptr;
      }
    }
    denied_.insert(addr >> 12);
    return nullptr;
  }
  void invalidate() { regions_.clear(); denied_.clear(); }

 private:
  bool access(tlm::tlm_command cmd, uint32_t addr, unsigned char* buf, unsigned size, const MemAttrs& a) {
    tlm::tlm_generic_payload gp;
    dt::common::make_access(gp, cmd, addr, buf, size);
    dt::common::BusAttr attr;
    attr.master_id = o_.p_.master_id;
    attr.privileged = a.privileged;
    attr.instruction = a.instruction;
    attr.exclusive = a.exclusive;
    attr.debug = a.debug;
    gp.set_extension(&attr);
    bool ok;
    if (a.debug) {
      ok = o_.bus->transport_dbg(gp) == size && gp.is_response_ok();
    } else {
      sc_time delay = o_.qk_.get_local_time();
      o_.bus->b_transport(gp, delay);
      o_.qk_.set(delay);
      ok = gp.is_response_ok();
      if (cmd == tlm::TLM_WRITE_COMMAND && o_.p_.sync_on_periph_write && addr >= 0x40000000u &&
          addr < 0x60000000u) {
        o_.sync_req_ = true;
        o_.core_->end_run();
      }
    }
    gp.clear_extension(&attr);
    return ok;
  }
  struct Region { uint32_t start, end; uint8_t* ptr; bool writable; };
  CortexM4F& o_;
  std::vector<Region> regions_;
  std::set<uint32_t> denied_;
};

CortexM4F::CortexM4F(sc_module_name name, const Params& p)
    : sc_module(name), bus("bus"), irq("irq", p.core.num_irq), nmi("nmi"), clk_hz("clk_hz"), rst("rst"),
      sysresetreq("sysresetreq"), lockup("lockup"), sleeping("sleeping"), p_(p), pub_(this->name()) {
  port_ = std::make_unique<Port>(*this);
  core_ = std::make_unique<Core>(p_.core, *port_);   // reset happens in run_thread (bus is bound then)
  core_->trace_instructions = p_.trace_instructions;
  core_->time_now_s = [this] { return (sc_time_stamp() + qk_.get_local_time()).to_seconds(); };
  core_->event_sink = [this](const dt::obs::Event& e) {
    const auto lvl = e.type == "insn" ? dt::obs::Level::Trace
                     : (e.type == "cpu_lockup" || e.type == "cpu_fault") ? dt::obs::Level::Warn
                     : dt::obs::Level::Info;
    if (pub_.enabled(lvl)) pub_.emit(e.time_s, e.type, e.data, lvl);
  };
  core_->on_sysresetreq = [this] {
    dt::common::write_if_bound(sysresetreq, true);
    if (p_.reset_on_sysresetreq) reset_req_ = true;
  };
  core_->on_semihost_exit = [this](int code) { exit_code_ = code; };
  core_->on_semihost_write = [](const std::string& s) { std::fputs(s.c_str(), stdout); std::fflush(stdout); };
  bus.register_invalidate_direct_mem_ptr(this, &CortexM4F::invalidate_direct_mem_ptr);
  irq_prev_.assign(p_.core.num_irq, false);
  SC_THREAD(run_thread);
}

CortexM4F::~CortexM4F() = default;

void CortexM4F::end_of_elaboration() {
  // Static sensitivity for bound inputs: one method per bound IRQ line.
  for (unsigned i = 0; i < irq.size(); ++i) {
    if (irq[i].size() == 0) continue;
    sc_spawn_options o;
    o.spawn_method();
    o.set_sensitivity(&irq[i]->value_changed_event());
    o.dont_initialize();
    sc_spawn([this, i] {
      const bool v = irq[i]->read();
      core_->set_irq(i, v);
      wake_ev_.notify(SC_ZERO_TIME);
    }, sc_gen_unique_name("irq_m"), &o);
  }
  if (nmi.size()) {
    sc_spawn_options o; o.spawn_method(); o.set_sensitivity(&nmi->value_changed_event()); o.dont_initialize();
    sc_spawn([this] { core_->set_nmi(nmi->read()); wake_ev_.notify(SC_ZERO_TIME); }, sc_gen_unique_name("nmi_m"), &o);
  }
  if (rst.size()) {
    sc_spawn_options o; o.spawn_method(); o.set_sensitivity(&rst->value_changed_event()); o.dont_initialize();
    sc_spawn([this] { if (rst->read()) reset_req_ = true; wake_ev_.notify(SC_ZERO_TIME); }, sc_gen_unique_name("rst_m"), &o);
  }
  if (clk_hz.size()) {
    sc_spawn_options o; o.spawn_method(); o.set_sensitivity(&clk_hz->value_changed_event()); o.dont_initialize();
    sc_spawn([this] { wake_ev_.notify(SC_ZERO_TIME); }, sc_gen_unique_name("clk_m"), &o);
  }
}

void CortexM4F::start_of_simulation() {
  if (tlm::tlm_global_quantum::instance().get() < sc_time(p_.quantum_s, SC_SEC))
    tlm::tlm_global_quantum::instance().set(sc_time(p_.quantum_s, SC_SEC));
  qk_.reset();
}

double CortexM4F::hz() const {
  if (clk_hz.size()) return clk_hz->read();
  return p_.cpu_hz;
}

void CortexM4F::invalidate_direct_mem_ptr(sc_dt::uint64, sc_dt::uint64) {
  port_->invalidate();
  core_->invalidate_dmi();
}

// Debugger halt (kept out of run_thread so its loop stays as fast as before).
#if defined(__GNUC__)
__attribute__((noinline, cold))
#endif
void CortexM4F::debug_stop() {
  qk_.sync();
  if (!core_->debug_halted()) return;
  const uint32_t pc = core_->r(15);
  const char* why[] = {"none", "request", "breakpoint", "step"};
  char b[16];
  std::snprintf(b, sizeof b, "0x%08X", pc);
  pub_.emit(sc_time_stamp().to_seconds(), "cpu_debug_halt",
            {{"pc", b}, {"reason", why[static_cast<int>(core_->debug_reason())]}});
  if (debug_hold_hook) debug_hold_hook();   // the live monitor: the whole simulation waits here
  while (core_->debug_halted() && !reset_req_ && !(rst.size() && rst->read())) wait(wake_ev_);
}

void CortexM4F::run_thread() {
  // Let other components (memories, loaders) initialise in their start-up deltas.
  wait(SC_ZERO_TIME);
  wait(SC_ZERO_TIME);
  for (unsigned i = 0; i < irq.size(); ++i) if (irq[i].size()) core_->set_irq(i, irq[i]->read());
  core_->reset();
  for (;;) {
    if (rst.size() && rst->read()) {
      qk_.sync();
      while (rst->read()) wait(rst->value_changed_event());
      reset_req_ = true;
    }
    if (reset_req_) {
      reset_req_ = false;
      qk_.sync();
      dt::common::write_if_bound(sysresetreq, false);
      port_->invalidate();
      core_->reset();
      pub_.emit(sc_time_stamp().to_seconds(), "cpu_reset_done", {});
    }
    if (core_->debug_active() && core_->debug_take_halt()) {   // debugger: halted at an instruction boundary
      debug_stop();
      continue;
    }
    const double f = hz();
    if (f <= 0.0) { qk_.sync(); wait(wake_ev_); continue; }   // clock stopped
    core_->set_cpu_hz(f);
    switch (core_->state()) {
      case State::Running: {
        const sc_time left = qk_.get_global_quantum() > qk_.get_local_time()
                                 ? qk_.get_global_quantum() - qk_.get_local_time() : SC_ZERO_TIME;
        uint64_t budget = dt::common::time_to_cycles(left, f);
        if (budget == 0) budget = 1;
        const uint64_t n = core_->run(budget);
        qk_.inc(dt::common::cycles_to_time(n, f));
        if (qk_.need_sync() || sync_req_) {
          sync_req_ = false;
          qk_.sync();
        }
        break;
      }
      case State::Sleeping: {
        qk_.sync();
        dt::common::write_if_bound(sleeping, true);
        const uint64_t c = core_->cycles_until_timer_event();
        const sc_time t0 = sc_time_stamp();
        if (c == UINT64_MAX) wait(wake_ev_);
        else wait(dt::common::cycles_to_time(c, f), wake_ev_);
        const uint64_t elapsed = dt::common::time_to_cycles(sc_time_stamp() - t0, f);
        core_->advance_idle(elapsed);   // SysTick keeps counting; it wakes the core when it fires
        if (core_->state() != State::Sleeping) dt::common::write_if_bound(sleeping, false);
        break;
      }
      case State::Lockup:
        qk_.sync();
        dt::common::write_if_bound(lockup, true);
        while (!reset_req_ && !(rst.size() && rst->read()) && !core_->debug_halt_pending()) wait(wake_ev_);
        if (core_->debug_halt_pending() && !reset_req_) break;   // debugger halt while locked up
        dt::common::write_if_bound(lockup, false);
        break;
      case State::Halted:
        qk_.sync();
        halted_ev_.notify(SC_ZERO_TIME);
        while (!reset_req_ && !(rst.size() && rst->read())) wait(wake_ev_);
        break;
    }
  }
}

}  // namespace dt::cpu::cortex_m4f
