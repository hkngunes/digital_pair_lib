// SPDX-License-Identifier: Apache-2.0
#include "dt/cpu/c28x/c28x_sc.hpp"

#include "dt/common/bus.hpp"

namespace dt::cpu::c28x {

using namespace sc_core;

C28x::C28x(sc_module_name name, double clk_hz, Config cfg, const sc_time& quantum, uint32_t reset_pc)
    : sc_module(name), bus("bus"), clk_hz_(clk_hz), quantum_(quantum), reset_pc_(reset_pc), pub_(std::string(this->name())) {
  core_ = std::make_unique<Core>(*static_cast<MemoryPort*>(this), cfg);
  core_->set_event_sink([this](const dt::obs::Event& e) {
    pub_.emit(e.time_s, e.type, e.data, e.type == "insn" ? dt::obs::Level::Trace : dt::obs::Level::Info);
  });
  core_->set_time_source([this] { return (sc_time_stamp() + local_).to_seconds(); });
  SC_THREAD(run);
}

bool C28x::xfer(bool write, uint32_t waddr, unsigned char* data, unsigned len, Access a) {
  tlm::tlm_generic_payload gp;
  dt::common::make_access(gp, write ? tlm::TLM_WRITE_COMMAND : tlm::TLM_READ_COMMAND, uint64_t(waddr) * 2, data, len);
  dt::common::BusAttr attr;
  attr.instruction = a.kind == AccessKind::Fetch;
  attr.debug = a.kind == AccessKind::Debug;
  C28xAccess ca;
  ca.access = a;
  gp.set_extension(&attr);
  gp.set_extension(&ca);
  if (a.kind == AccessKind::Debug) {
    bus->transport_dbg(gp);
    gp.set_response_status(tlm::TLM_OK_RESPONSE);
  } else {
    bus->b_transport(gp, local_);
  }
  gp.clear_extension(&attr);
  gp.clear_extension(&ca);
  return gp.get_response_status() == tlm::TLM_OK_RESPONSE;
}

bool C28x::read16(uint32_t a, uint16_t& v, Access k) {
  unsigned char b[2] = {};
  const bool ok = xfer(false, a, b, 2, k);
  v = uint16_t(b[0] | (b[1] << 8));
  return ok;
}
bool C28x::write16(uint32_t a, uint16_t v, Access k) {
  unsigned char b[2] = {uint8_t(v), uint8_t(v >> 8)};
  return xfer(true, a, b, 2, k);
}
bool C28x::read32(uint32_t a, uint32_t& v, Access k) {
  unsigned char b[4] = {};
  const bool ok = xfer(false, a, b, 4, k);
  v = uint32_t(dt::common::load_le(b, 4));
  return ok;
}
bool C28x::write32(uint32_t a, uint32_t v, Access k) {
  unsigned char b[4];
  dt::common::store_le(b, 4, v);
  return xfer(true, a, b, 4, k);
}

void C28x::poll_irqs() {
  for (unsigned i = 0; i < 16; ++i) {
    const bool lv = dt::common::read_or(int_in[i], false);
    if (lv && !last_[i]) core_->raise_int(i + 1);
    last_[i] = lv;
  }
  const bool n = dt::common::read_or(nmi, false);
  if (n && !last_[16]) core_->raise_nmi();
  last_[16] = n;
}

void C28x::run() {
  if (reset_pc_) {
    core_->reset_to(reset_pc_);
    core_->regs().st1 |= st1::OBJMODE;
  } else {
    core_->reset();
  }
  const sc_time cycle(1.0 / clk_hz_, SC_SEC);
  for (;;) {
    local_ = SC_ZERO_TIME;
    poll_irqs();
    while (local_ < quantum_) {
      const StopReason s = core_->stop_reason();
      if (s == StopReason::Halted || s == StopReason::Estop || s == StopReason::BusError) break;
      if (core_->idle() && !(core_->regs().ifr & core_->regs().ier) && !core_->interrupt_pending()) { core_->debug_take_halt(); break; }
      if (core_->debug_active()) {   // debugger: core().debug_* (halted = no cycles)
        const unsigned c = core_->debug_run_one();
        if (!c) break;
        local_ += cycle * double(c);
        continue;
      }
      local_ += cycle * double(core_->step());
    }
    wait(quantum_);
  }
}

}  // namespace dt::cpu::c28x
