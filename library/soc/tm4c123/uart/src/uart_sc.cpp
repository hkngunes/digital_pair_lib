// SPDX-License-Identifier: Apache-2.0
#include "dt/soc/tm4c123/uart/uart_sc.hpp"

#include <algorithm>
#include <cstring>

#include "dt/common/bus.hpp"

namespace dt::soc::tm4c123::uart {

using namespace sc_core;
using dt::serial::SerialFrame;
using dt::serial::SerialFrameExtension;

namespace {
Config make_config(const Params& p) {
  Config c;
  c.index = p.index;
  c.flow_control = p.flow_control < 0 ? (p.index < 8 && kInstances[p.index].flow_control) : p.flow_control != 0;
  c.sysclk_hz = p.sysclk_hz;
  c.rx_timeout_bits = p.rx_timeout_bits;
  return c;
}
}  // namespace

Uart::Uart(sc_module_name name, const Params& p)
    : sc_module(name),
      bus("bus"), irq("irq"), sysclk_hz("sysclk_hz"), piosc_hz("piosc_hz"), clk_en("clk_en"), reset("reset"),
      tx_frame("tx_frame"), rx_frame("rx_frame"), tx("tx"), rx("rx"), cts_n("cts_n"), rts_n("rts_n"),
      dma_rx_req("dma_rx_req"), dma_tx_req("dma_tx_req"), dma_rx_burst("dma_rx_burst"), dma_tx_burst("dma_tx_burst"),
      params_(p), core_(make_config(p)) {
  if (p.index > 7) SC_REPORT_ERROR(this->name(), "Params::index must be 0..7");
  core_.publisher().set_source(basename());
  bus.register_b_transport(this, &Uart::b_transport);
  bus.register_transport_dbg(this, &Uart::transport_dbg);
  rx_frame.register_b_transport(this, &Uart::rx_frame_b_transport);

  // Core outputs -> scheduled at their own time stamp.
  core_.on_irq = [this](bool v) {
    const Ps t = last_ps_;
    schedule(t, [this, v] { dt::common::write_if_bound(irq, v); });
  };
  core_.on_rts = [this](bool asserted) {
    schedule(last_ps_, [this, asserted] { dt::common::write_if_bound(rts_n, !asserted); });
  };
  core_.on_dma_burst = [this](bool r, bool t) {
    schedule(last_ps_, [this, r, t] {
      dt::common::write_if_bound(dma_rx_burst, r);
      dt::common::write_if_bound(dma_tx_burst, t);
    });
  };
  core_.on_dma = [this](bool r, bool t) {
    schedule(last_ps_, [this, r, t] {
      dt::common::write_if_bound(dma_rx_req, r);
      dt::common::write_if_bound(dma_tx_req, t);
    });
  };
  core_.on_tx_start = [this](const SerialFrame& f, Ps start) {
    if (tx.size() == 0) return;
    if (f.is_break) { schedule(start, [this] { tx->write(false); }); return; }
    // Signal level: one write per bit boundary.
    const unsigned n = f.bit_count();
    for (unsigned k = 0; k < n; ++k) {
      const bool lvl = f.level_at((k + 0.5) * f.bit_time_s);
      schedule(start + to_ps(k * f.bit_time_s), [this, lvl] { tx->write(lvl); });
    }
    schedule(start + to_ps(f.duration_s()), [this] { tx->write(true); });
  };
  core_.on_tx_frame = [this](const SerialFrame& f, Ps end) {
    if (f.is_break && tx.size() > 0) schedule(end, [this] { tx->write(true); });
    if (tx_frame.size() == 0) return;
    schedule(end, [this, f] {
      uint8_t data[2] = {static_cast<uint8_t>(f.data), static_cast<uint8_t>(f.data >> 8)};
      tlm::tlm_generic_payload gp;
      dt::common::make_access(gp, tlm::TLM_WRITE_COMMAND, 0, data, 2);
      SerialFrameExtension ext;
      ext.frame = f;
      gp.set_extension(&ext);
      sc_time d = SC_ZERO_TIME;
      tx_frame->b_transport(gp, d);
      gp.clear_extension(&ext);
    });
  };

  SC_THREAD(timer_thread);
  SC_THREAD(output_thread);
  SC_THREAD(rx_pin_thread);
  SC_THREAD(inputs_thread);
}

void Uart::start_of_simulation() {
  dt::common::write_if_bound(tx, true);      // idle line is high
  dt::common::write_if_bound(rts_n, true);   // deasserted
  dt::common::write_if_bound(irq, false);
}

Ps Uart::now_ps(const sc_time& delay) {
  const Ps t = to_ps((sc_time_stamp() + delay).to_seconds());
  last_ps_ = std::max(last_ps_, t);  // core time never goes backwards
  return last_ps_;
}

void Uart::schedule(Ps at, std::function<void()> fn) {
  outq_.emplace(at, std::move(fn));
  out_kick_.notify(SC_ZERO_TIME);
}

// ---------------------------------------------------------------------------------
void Uart::b_transport(tlm::tlm_generic_payload& gp, sc_time& delay) {
  const uint64_t addr = gp.get_address();
  const unsigned len = gp.get_data_length();
  unsigned char* p = gp.get_data_ptr();
  if (gp.get_byte_enable_ptr()) { gp.set_response_status(tlm::TLM_BYTE_ENABLE_ERROR_RESPONSE); return; }
  if (!(len == 1 || len == 2 || len == 4) || (addr & (len - 1)) || addr >= kWindowSize ||
      gp.get_streaming_width() < len) {
    gp.set_response_status(tlm::TLM_BURST_ERROR_RESPONSE);
    return;
  }
  if (clk_en.size() > 0 && !clk_en->read()) {
    // Module clock gated in RCGCUART: the access faults (MEM) -> GENERIC_ERROR (B5).
    core_.publisher().emit(sc_time_stamp().to_seconds(), "access_clock_gated",
                           {{"offset", std::to_string(addr)}}, dt::obs::Level::Warn);
    gp.set_response_status(tlm::TLM_GENERIC_ERROR_RESPONSE);
    return;
  }
  const uint32_t word = static_cast<uint32_t>(addr & ~3ull);
  const unsigned shift = static_cast<unsigned>(addr & 3) * 8;
  const uint32_t lane = len == 4 ? 0xFFFFFFFFu : ((1u << (len * 8)) - 1) << shift;
  if (!core_.has_register(word)) {
    if (params_.reserved_access == "fault") { gp.set_response_status(tlm::TLM_ADDRESS_ERROR_RESPONSE); return; }
    if (gp.is_read()) std::memset(p, 0, len);
    gp.set_response_status(tlm::TLM_OK_RESPONSE);
    return;
  }
  const Ps t = now_ps(delay);
  if (gp.is_read()) {
    const uint32_t v = core_.read(word, t);
    dt::common::store_le(p, len, (v & lane) >> shift);
  } else if (gp.is_write()) {
    const uint32_t in = static_cast<uint32_t>(dt::common::load_le(p, len)) << shift;
    const uint32_t old = len == 4 ? 0 : core_.peek(word);
    core_.write(word, (old & ~lane) | (in & lane), t);
  }
  gp.set_response_status(tlm::TLM_OK_RESPONSE);
  kick();
}

unsigned Uart::transport_dbg(tlm::tlm_generic_payload& gp) {
  // Debug reads use peek() (no FIFO pop). Debug writes are not supported (no side-effect-free meaning).
  const uint64_t addr = gp.get_address();
  const unsigned len = gp.get_data_length();
  if (!gp.is_read() || addr + len > kWindowSize) { gp.set_response_status(tlm::TLM_COMMAND_ERROR_RESPONSE); return 0; }
  for (unsigned i = 0; i < len; ++i) {
    const uint32_t a = static_cast<uint32_t>(addr + i);
    gp.get_data_ptr()[i] = static_cast<unsigned char>(core_.peek(a & ~3u) >> ((a & 3) * 8));
  }
  gp.set_response_status(tlm::TLM_OK_RESPONSE);
  return len;
}

void Uart::rx_frame_b_transport(tlm::tlm_generic_payload& gp, sc_time& delay) {
  auto* ext = gp.get_extension<SerialFrameExtension>();
  if (!ext) { gp.set_response_status(tlm::TLM_GENERIC_ERROR_RESPONSE); return; }
  core_.receive_frame(ext->frame, now_ps(delay));
  gp.set_response_status(tlm::TLM_OK_RESPONSE);
  kick();
}

// ---------------------------------------------------------------------------------
void Uart::timer_thread() {
  while (true) {
    const Ps d = core_.next_deadline();
    if (d == kNever) {
      wait(kick_);
    } else {
      const Ps now = to_ps(sc_time_stamp().to_seconds());
      if (d > now) wait(sc_time(static_cast<double>(d - now), SC_PS), kick_);
    }
    core_.advance(now_ps());
  }
}

void Uart::output_thread() {
  while (true) {
    if (outq_.empty()) { wait(out_kick_); continue; }
    const Ps t = outq_.begin()->first;
    const Ps now = to_ps(sc_time_stamp().to_seconds());
    if (t > now) { wait(sc_time(static_cast<double>(t - now), SC_PS), out_kick_); continue; }
    auto fn = std::move(outq_.begin()->second);
    outq_.erase(outq_.begin());
    fn();
  }
}

void Uart::rx_pin_thread() {
  if (rx.size() == 0) return;
  while (true) {
    wait(rx->negedge_event());
    const double tr = core_.bit_time_s();
    if (!core_.rx_enabled() || tr <= 0) continue;
    // Mid-bit sampling with the receiver's own bit period.
    RxSample s;
    wait(sc_time(0.5 * tr, SC_SEC));
    s.start_ok = !rx->read();
    if (s.start_ok) {
      bool any_one = false;
      const unsigned wl = core_.word_bits();
      for (unsigned i = 0; i < wl; ++i) {
        wait(sc_time(tr, SC_SEC));
        if (rx->read()) { s.data |= static_cast<uint16_t>(1u << i); any_one = true; }
      }
      if (core_.slot_sampled()) { wait(sc_time(tr, SC_SEC)); s.slot = rx->read(); any_one |= s.slot; }
      wait(sc_time(tr, SC_SEC));
      s.stop = rx->read();
      any_one |= s.stop;
      s.all_zero = !any_one;
    }
    core_.receive_sampled(s, now_ps());
    kick();
    if (!rx->read()) wait(rx->posedge_event());  // break / stuck low: wait for idle
  }
}

void Uart::inputs_thread() {
  if (sysclk_hz.size() > 0) core_.set_sysclk_hz(sysclk_hz->read(), now_ps());
  if (piosc_hz.size() > 0) core_.set_piosc_hz(piosc_hz->read(), now_ps());
  if (cts_n.size() > 0) core_.set_cts(!cts_n->read(), now_ps());
  bool rst = reset.size() > 0 && reset->read();
  if (rst) core_.reset(now_ps());
  sc_event_or_list evs;
  bool any = false;
  if (sysclk_hz.size() > 0) { evs |= sysclk_hz->value_changed_event(); any = true; }
  if (piosc_hz.size() > 0) { evs |= piosc_hz->value_changed_event(); any = true; }
  if (cts_n.size() > 0) { evs |= cts_n->value_changed_event(); any = true; }
  if (reset.size() > 0) { evs |= reset->value_changed_event(); any = true; }
  if (!any) return;
  while (true) {
    wait(evs);
    if (sysclk_hz.size() > 0) core_.set_sysclk_hz(sysclk_hz->read(), now_ps());
    if (piosc_hz.size() > 0) core_.set_piosc_hz(piosc_hz->read(), now_ps());
    if (cts_n.size() > 0) core_.set_cts(!cts_n->read(), now_ps());
    if (reset.size() > 0) {
      const bool r = reset->read();
      if (r && !rst) core_.reset(now_ps());  // C3: reset state on the rising edge
      rst = r;
    }
    kick();
  }
}

}  // namespace dt::soc::tm4c123::uart
