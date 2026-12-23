// SPDX-License-Identifier: Apache-2.0
#define SC_INCLUDE_DYNAMIC_PROCESSES
#include "dt/fpga/bridges/emif16/emif16_bridge_sc.hpp"

#include "dt/fpga/bridges/emif16/emif_cycle_tlm.hpp"

#include <cstdio>
#include <string>

namespace dt::fpga::emif16 {

using namespace sc_core;

Emif16Bridge::Emif16Bridge(sc_module_name n, Config cfg, double hz)
    : sc_module(n), cpu("cpu"), fpga("fpga"), emif_clk("emif_clk"), cs_cr("cs_cr"), wccr("wccr"),
      at_pulse("at_pulse"), reset("reset"), core_(cfg), emif_clk_hz_(hz), pub_(name()) {
  cpu.register_b_transport(this, &Emif16Bridge::b_transport);
  cpu.register_transport_dbg(this, &Emif16Bridge::transport_dbg);
  SC_METHOD(clear_at);  // the only process that drives at_pulse
  sensitive << at_clear_ev_;
  dont_initialize();
}

void Emif16Bridge::on_reset() {
  if (reset->read()) core_.reset();
}

void Emif16Bridge::end_of_elaboration() {
  if (reset.size() > 0) {
    sc_spawn_options o;
    o.spawn_method();
    o.set_sensitivity(&reset->value_changed_event());
    o.dont_initialize();
    sc_spawn([this] { on_reset(); }, sc_gen_unique_name("reset_watch"), &o);
  }
}

double Emif16Bridge::emif_clk_hz() const {
  return emif_clk.size() > 0 ? emif_clk->read() : emif_clk_hz_;
}

uint64_t Emif16Bridge::cpu_window_base() const {
  const auto w = emif::cs_window(core_.config().emif, core_.config().cs);
  return core_.config().cpu_addressing == Config::CpuAddressing::Byte ? uint64_t(w.base_word) * 2 : w.base_word;
}

void Emif16Bridge::clear_at() {
  if (at_pending_) {           // timeout seen: high for one delta, then low again
    at_pending_ = false;
    dt::common::write_if_bound(at_pulse, true);
    at_clear_ev_.notify(SC_ZERO_TIME);
  } else {
    dt::common::write_if_bound(at_pulse, false);
  }
}

static tlm::tlm_response_status to_tlm(Status s) {
  switch (s) {
    case Status::Ok: return tlm::TLM_OK_RESPONSE;
    case Status::AddressError: return tlm::TLM_ADDRESS_ERROR_RESPONSE;
    case Status::BurstError: return tlm::TLM_BURST_ERROR_RESPONSE;
    case Status::ByteEnableError: return tlm::TLM_BYTE_ENABLE_ERROR_RESPONSE;
    case Status::FpgaError: return tlm::TLM_GENERIC_ERROR_RESPONSE;
  }
  return tlm::TLM_GENERIC_ERROR_RESPONSE;
}

Status Emif16Bridge::fpga_cycle(FpgaCycle& c) {
  unsigned char d[2];
  unsigned char be[2] = {static_cast<unsigned char>((c.be & 1) ? 0xFF : 0x00),
                         static_cast<unsigned char>((c.be & 2) ? 0xFF : 0x00)};
  dt::common::store_le(d, 2, c.data);
  tlm::tlm_generic_payload gp;
  dt::common::BusAttr attr;
  attr.master_id = 0;
  gp.set_extension(&attr);
  dt::common::make_access(gp, c.write ? tlm::TLM_WRITE_COMMAND : tlm::TLM_READ_COMMAND, c.addr, d, 2);
  if (c.be != 0x3) { gp.set_byte_enable_ptr(be); gp.set_byte_enable_length(2); }
  sc_time lat = SC_ZERO_TIME;
  fpga->b_transport(gp, lat);

  if (gp.get_response_status() == tlm::TLM_BYTE_ENABLE_ERROR_RESPONSE && c.be != 0x3) {
    // FPGA block ignores byte enables: emulate DQM with a read-modify-write (two FPGA accesses).
    unsigned char old[2] = {0, 0};
    dt::common::make_access(gp, tlm::TLM_READ_COMMAND, c.addr, old, 2);
    fpga->b_transport(gp, lat);
    if (gp.get_response_status() == tlm::TLM_OK_RESPONSE) {
      if (c.write) {
        if (c.be & 1) old[0] = d[0];
        if (c.be & 2) old[1] = d[1];
        dt::common::make_access(gp, tlm::TLM_WRITE_COMMAND, c.addr, old, 2);
        fpga->b_transport(gp, lat);
      } else {
        d[0] = old[0]; d[1] = old[1];
      }
    }
  }
  gp.clear_extension(&attr);
  c.latency_s = lat.to_seconds();
  if (gp.get_response_status() != tlm::TLM_OK_RESPONSE) {
    if (!fpga_err_reported_ && pub_.enabled(dt::obs::Level::Warn)) {
      fpga_err_reported_ = true;
      char buf[24];
      std::snprintf(buf, sizeof buf, "0x%08llX", static_cast<unsigned long long>(c.addr));
      pub_.emit(sc_time_stamp().to_seconds(), "emif_fpga_error",
                {{"fpga_addr", buf}, {"cmd", c.write ? "write" : "read"}, {"status", gp.get_response_string()}},
                dt::obs::Level::Warn);
    }
    return Status::FpgaError;
  }
  fpga_err_reported_ = false;
  if (!c.write) c.data = static_cast<uint16_t>(dt::common::load_le(d, 2));
  return Status::Ok;
}

void Emif16Bridge::emit_access(bool write, uint64_t off, unsigned len, const AccessResult& r, double t) {
  using dt::obs::Level;
  char buf[24];
  std::snprintf(buf, sizeof buf, "0x%08llX", static_cast<unsigned long long>(off));
  if (r.timeout && pub_.enabled(Level::Warn))
    pub_.emit(t, "emif_timeout", {{"offset", buf}, {"cmd", write ? "write" : "read"}}, Level::Warn);
  if (core_.config().cs_cr != reported_cr_) {   // reconfigured: report again
    reported_cr_ = core_.config().cs_cr;
    violation_reported_ = mismatch_reported_ = false;
  }
  if (r.timing_violation && !violation_reported_ && pub_.enabled(Level::Warn)) {
    violation_reported_ = true;
    pub_.emit(t, "emif_timing_violation",
              {{"offset", buf}, {"cmd", write ? "write" : "read"},
               {"reason", "FPGA needs wait states but ASYNC_CSx_CR.EW = 0"}},
              Level::Warn);
  }
  if (r.width_mismatch && !mismatch_reported_ && pub_.enabled(Level::Warn)) {
    mismatch_reported_ = true;
    pub_.emit(t, "emif_config_mismatch", {{"reason", "ASYNC_CSx_CR.ASIZE is not 16 bit"}}, Level::Warn);
  }
  if (pub_.enabled(Level::Trace))
    pub_.emit(t, "emif_access",
              {{"offset", buf}, {"cmd", write ? "write" : "read"}, {"len", std::to_string(len)},
               {"bus_cycles", std::to_string(r.bus_cycles)}, {"emif_cycles", std::to_string(r.emif_cycles)},
               {"status", status_name(r.status)}},
              Level::Trace);
}

void Emif16Bridge::b_transport(tlm::tlm_generic_payload& gp, sc_time& delay) {
  if (cs_cr.size() > 0) core_.set_cs_cr(cs_cr->read());
  if (wccr.size() > 0) core_.set_wccr(wccr->read());
  auto* ctl = gp.get_extension<emif::EmifCycleExtension>();   // the initiator's EMIF controller times the cycle
  if (ctl) {
    core_.set_cs_cr(ctl->cs_cr);
    core_.set_wccr(ctl->wccr);
    ctl->handled = true;
    ctl->wait_cycles = 0;
  }
  if (dt::common::read_or(reset, false)) { gp.set_response_status(tlm::TLM_GENERIC_ERROR_RESPONSE); return; }
  const double hz = ctl ? ctl->emif_clk_hz : emif_clk_hz();
  if (hz <= 0.0) {  // EMIF clock stopped
    gp.set_response_status(tlm::TLM_GENERIC_ERROR_RESPONSE);
    return;
  }
  if (!gp.is_read() && !gp.is_write()) { gp.set_response_status(tlm::TLM_OK_RESPONSE); return; }
  if (gp.get_streaming_width() < gp.get_data_length()) {
    gp.set_response_status(tlm::TLM_BURST_ERROR_RESPONSE);
    return;
  }
  const bool write = gp.is_write();
  const AccessResult r = core_.access(write, gp.get_address(), gp.get_data_ptr(), gp.get_data_length(),
                                      gp.get_byte_enable_ptr(), gp.get_byte_enable_length(), hz,
                                      [this](FpgaCycle& c) { return fpga_cycle(c); });
  if (ctl) ctl->wait_cycles = r.wait_cycles;
  else delay += dt::common::cycles_to_time(r.emif_cycles, hz);
  gp.set_response_status(to_tlm(r.status));
  if (r.timeout && !ctl && at_pulse.size() > 0) {
    at_pending_ = true;
    at_clear_ev_.notify(delay);  // pulse at the end of the access
  }
  emit_access(write, gp.get_address(), gp.get_data_length(), r, (sc_time_stamp() + delay).to_seconds());
}

bool Emif16Bridge::dbg_half(bool write, uint64_t addr, uint8_t* two) {
  tlm::tlm_generic_payload gp;
  dt::common::make_access(gp, write ? tlm::TLM_WRITE_COMMAND : tlm::TLM_READ_COMMAND, addr, two, 2);
  return fpga->transport_dbg(gp) == 2;
}

// Side-effect-free path (loader/debugger). Same address mapping as b_transport, no timing,
// no turnaround state change. Errors read as float_value.
unsigned Emif16Bridge::transport_dbg(tlm::tlm_generic_payload& gp) {
  const Config& cfg = core_.config();
  const unsigned len = gp.get_data_length();
  uint8_t* p = gp.get_data_ptr();
  const uint64_t off_b =
      cfg.cpu_addressing == Config::CpuAddressing::Byte ? gp.get_address() : gp.get_address() * 2;
  if (off_b + len > uint64_t(core_.window_words()) * 2) {
    gp.set_response_status(tlm::TLM_ADDRESS_ERROR_RESPONSE);
    return 0;
  }
  for (unsigned i = 0; i < len;) {
    const uint64_t b = off_b + i;
    uint32_t word = static_cast<uint32_t>(b >> 1);
    if (len == 4 && cfg.word_swap && (off_b & 3) == 0) word ^= 1u;  // swap halves of an aligned 32-bit access
    const uint64_t a = core_.fpga_addr(core_.ext_word(uint64_t(word) * 2));
    uint8_t two[2];
    bool ok = dbg_half(false, a, two);
    if (!ok) { two[0] = static_cast<uint8_t>(cfg.float_value); two[1] = static_cast<uint8_t>(cfg.float_value >> 8); }
    if (cfg.swap_bytes) std::swap(two[0], two[1]);
    const unsigned lane = static_cast<unsigned>(b & 1);
    const unsigned take = (lane == 0 && i + 1 < len) ? 2 : 1;
    if (gp.is_read()) {
      for (unsigned k = 0; k < take; ++k) p[i + k] = two[lane + k];
    } else if (gp.is_write() && ok) {
      for (unsigned k = 0; k < take; ++k) two[lane + k] = p[i + k];
      if (cfg.swap_bytes) std::swap(two[0], two[1]);
      dbg_half(true, a, two);
    }
    i += take;
  }
  gp.set_response_status(tlm::TLM_OK_RESPONSE);
  return len;
}

}  // namespace dt::fpga::emif16
