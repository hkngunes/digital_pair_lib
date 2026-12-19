// SPDX-License-Identifier: Apache-2.0
#include "dt/soc/tm4c123/ssi/ssi_sc.hpp"

#include <algorithm>
#include <cstring>
#include <vector>

#include "dt/common/bus.hpp"

namespace dt::soc::tm4c123::ssi {

using namespace sc_core;
using dt::common::write_if_bound;
using dt::iface::SpiFormat;
using dt::iface::SpiFrameExtension;
using dt::iface::SpiLinkExtension;

namespace {
Config make_config(const Params& p) {
  Config c;
  c.index = p.index;
  c.sysclk_hz = p.sysclk_hz;
  c.rx_timeout_clocks = p.rx_timeout_clocks;
  c.frame_gap_clocks = p.frame_gap_clocks;
  return c;
}
inline bool bit_of(const std::vector<unsigned char>& b, unsigned i) { return (b[i / 8] >> (7 - i % 8)) & 1u; }
inline void set_bit(std::vector<unsigned char>& b, unsigned i, bool v) {
  const unsigned char m = static_cast<unsigned char>(1u << (7 - i % 8));
  b[i / 8] = static_cast<unsigned char>(v ? (b[i / 8] | m) : (b[i / 8] & ~m));
}
}  // namespace

Ssi::Ssi(sc_module_name name, const Params& p)
    : sc_module(name),
      bus("bus"), irq("irq"), sysclk_hz("sysclk_hz"), piosc_hz("piosc_hz"), clk_en("clk_en"), reset("reset"),
      spi_out("spi_out"), spi_in("spi_in"), clk_out("clk_out"), fss_out("fss_out"), tx("tx"),
      clk_oe("clk_oe"), fss_oe("fss_oe"), tx_oe("tx_oe"), clk_in("clk_in"), fss_in("fss_in"), rx("rx"),
      dma_rx_req("dma_rx_req"), dma_tx_req("dma_tx_req"), dma_rx_burst("dma_rx_burst"), dma_tx_burst("dma_tx_burst"), params_(p), core_(make_config(p)) {
  if (p.index > 3) SC_REPORT_ERROR(this->name(), "Params::index must be 0..3");
  core_.publisher().set_source(basename());
  bus.register_b_transport(this, &Ssi::b_transport);
  bus.register_transport_dbg(this, &Ssi::transport_dbg);
  spi_in.register_b_transport(this, &Ssi::spi_in_b_transport);

  core_.on_irq = [this](bool v) { schedule(last_ps_, [this, v] { write_if_bound(irq, v); }); };
  core_.on_dma = [this](bool r, bool t) {
    schedule(last_ps_, [this, r, t] {
      write_if_bound(dma_rx_req, r);
      write_if_bound(dma_tx_req, t);
    });
  };
  core_.on_dma_burst = [this](bool r, bool t) {
    schedule(last_ps_, [this, r, t] {
      write_if_bound(dma_rx_burst, r);
      write_if_bound(dma_tx_burst, t);
    });
  };
  core_.on_word_start = [this](const Word& w) { word_started(w); };

  SC_THREAD(timer_thread);
  SC_THREAD(output_thread);
  SC_THREAD(slave_pin_thread);
  SC_THREAD(inputs_thread);
}

void Ssi::start_of_simulation() {
  write_if_bound(clk_out, false);
  write_if_bound(fss_out, true);
  write_if_bound(tx, false);
  write_if_bound(clk_oe, false);
  write_if_bound(fss_oe, false);
  write_if_bound(tx_oe, false);
  write_if_bound(irq, false);
}

Ps Ssi::now_ps(const sc_time& delay) {
  const Ps t = to_ps((sc_time_stamp() + delay).to_seconds());
  last_ps_ = std::max(last_ps_, t);
  return last_ps_;
}

void Ssi::schedule(Ps at, std::function<void()> fn) {
  outq_.emplace(at, std::move(fn));
  out_kick_.notify(SC_ZERO_TIME);
}

// Idle pin levels and output enables follow the configuration [S-14].
void Ssi::refresh_idle_pins() {
  const bool en = core_.enabled();
  const bool m = core_.master();
  const bool cpol = core_.format() == Format::Freescale && (core_.mode() & 2);
  const bool active = core_.word_active();
  schedule(last_ps_, [this, en, m, cpol, active] {
    write_if_bound(clk_oe, en && m);
    write_if_bound(fss_oe, en && m);
    if (m) write_if_bound(tx_oe, en);
    if (en && m && !active) write_if_bound(clk_out, cpol);
  });
}

// ------------------------------------------------------------------ register bus
void Ssi::b_transport(tlm::tlm_generic_payload& gp, sc_time& delay) {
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
    core_.publisher().emit(sc_time_stamp().to_seconds(), "access_clock_gated", {{"offset", std::to_string(addr)}},
                           dt::obs::Level::Warn);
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
    if (word == SSICR0 || word == SSICR1) refresh_idle_pins();
  }
  gp.set_response_status(tlm::TLM_OK_RESPONSE);
  kick();
}

unsigned Ssi::transport_dbg(tlm::tlm_generic_payload& gp) {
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

// ----------------------------------------------------------------------- master
void Ssi::word_started(const Word& w) {
  auto sampled = std::make_shared<uint32_t>(0);
  const bool pins = !w.loopback && (clk_out.size() || fss_out.size() || tx.size() || rx.size());
  if (pins) schedule_pins(w, sampled);
  // Exchange at the end of the word (SP3). Inserted after the pin events, so at an
  // equal time stamp the last MISO sample runs first.
  schedule(w.end, [this, w, sampled] {
    const bool cont = core_.continues_after_current();
    uint16_t miso = 0xFFFF;  // not driven (SP4)
    if (w.loopback) {
      miso = 0;
    } else if (spi_out.size() > 0) {
      miso = link_exchange(w, !cont);
    } else if (rx.size() > 0) {
      miso = static_cast<uint16_t>(*sampled);
    }
    if (!w.loopback && !cont && w.format != Format::Ti && fss_out.size() > 0) {
      // Fss rises half a clock after the last edge (inside the frame gap) [S-8].
      const Ps hold = params_.frame_gap_clocks > 0 ? to_ps(0.5 / w.sclk_hz) : 0;
      schedule(w.end + hold, [this] { fss_out->write(true); });
    }
    core_.complete_word(w.seq, miso, w.end);
    kick();
  });
}

void Ssi::schedule_pins(const Word& w, std::shared_ptr<uint32_t> sampled) {
  const double T = 1.0 / w.sclk_hz;
  const Ps t0 = w.start;
  auto at = [&](double s) { return t0 + to_ps(s); };
  const unsigned n = w.data_bits;
  auto txbit = [&](unsigned k) -> bool {  // MSB first
    if (w.format == Format::Microwire) return k < 8 ? (w.tx >> (7 - k)) & 1u : false;
    return (w.tx >> (n - 1 - k)) & 1u;
  };
  auto sample = [this, sampled]() {
    *sampled = (*sampled << 1) | (rx.size() > 0 && rx->read() ? 1u : 0u);
  };
  switch (w.format) {
    case Format::Freescale: {
      const bool cpol = w.mode & 2, cpha = w.mode & 1;
      if (w.cs_begin) schedule(t0, [this] { write_if_bound(fss_out, false); });
      for (unsigned k = 0; k < n; ++k) {
        const bool b = txbit(k);
        if (!cpha) {
          schedule(at(k * T), [this, b] { write_if_bound(tx, b); });
          schedule(at(k * T + T / 2), [this, cpol, sample] { write_if_bound(clk_out, !cpol); sample(); });
          schedule(at((k + 1) * T), [this, cpol] { write_if_bound(clk_out, cpol); });
        } else {
          schedule(at(k * T + T / 2), [this, cpol, b] { write_if_bound(clk_out, !cpol); write_if_bound(tx, b); });
          schedule(at((k + 1) * T), [this, cpol, sample] { write_if_bound(clk_out, cpol); sample(); });
        }
      }
      break;
    }
    case Format::Ti: {
      schedule(t0, [this] { write_if_bound(fss_out, true); write_if_bound(clk_out, true); });
      schedule(at(T / 2), [this] { write_if_bound(clk_out, false); });
      schedule(at(T), [this] { write_if_bound(fss_out, false); });
      for (unsigned k = 0; k < n; ++k) {
        const bool b = txbit(k);
        schedule(at((k + 1) * T), [this, b] { write_if_bound(clk_out, true); write_if_bound(tx, b); });
        schedule(at((k + 1) * T + T / 2), [this, sample] { write_if_bound(clk_out, false); sample(); });
      }
      break;
    }
    case Format::Microwire: {
      schedule(t0, [this] { write_if_bound(fss_out, false); });
      const unsigned m = w.wire_bits;
      for (unsigned j = 0; j < m; ++j) {
        const bool b = txbit(j);
        const bool do_sample = j >= 9;
        schedule(at(j * T), [this, b] { write_if_bound(tx, b); });
        schedule(at(j * T + T / 2), [this, do_sample, sample] {
          write_if_bound(clk_out, true);
          if (do_sample) sample();
        });
        schedule(at((j + 1) * T), [this] { write_if_bound(clk_out, false); });
      }
      break;
    }
    default: break;
  }
}

uint16_t Ssi::link_exchange(const Word& w, bool cs_end) {
  const unsigned bits = w.wire_bits;
  std::vector<unsigned char> buf((bits + 7) / 8, 0);
  for (unsigned k = 0; k < bits; ++k) {
    bool b = false;
    if (w.format == Format::Microwire) b = k < 8 && ((w.tx >> (7 - k)) & 1u);
    else b = (w.tx >> (w.data_bits - 1 - k)) & 1u;
    set_bit(buf, k, b);
  }
  tlm::tlm_generic_payload gp;
  dt::common::make_access(gp, tlm::TLM_IGNORE_COMMAND, 0, buf.data(), static_cast<unsigned>(buf.size()));
  SpiFrameExtension fe;
  fe.bits = bits;
  fe.sclk_hz = w.sclk_hz;
  fe.cs_index = 0;
  SpiLinkExtension le;
  le.mode = w.mode;
  le.format = static_cast<SpiFormat>(w.format);
  le.cs_begin = w.format == Format::Ti ? true : w.cs_begin;
  le.cs_end = w.format == Format::Freescale ? cs_end : true;
  le.master_id = params_.index;
  gp.set_extension(&fe);
  gp.set_extension(&le);
  dt::iface::SpiExtensionGuard<SpiFrameExtension> g1{gp, &fe};
  dt::iface::SpiExtensionGuard<SpiLinkExtension> g2{gp, &le};
  sc_time d = SC_ZERO_TIME;
  spi_out->b_transport(gp, d);  // returned delay ignored: the master owns the timing (SP3)
  if (gp.get_response_status() != tlm::TLM_OK_RESPONSE) {
    core_.publisher().emit(sc_time_stamp().to_seconds(), "link_error",
                           {{"status", gp.get_response_string()}}, dt::obs::Level::Warn);
    return 0xFFFF;
  }
  uint32_t miso = 0;
  const unsigned first = w.format == Format::Microwire ? 9 : 0;
  for (unsigned k = 0; k < w.data_bits; ++k) miso = (miso << 1) | (bit_of(buf, first + k) ? 1u : 0u);
  return static_cast<uint16_t>(miso);
}

// ------------------------------------------------------------- slave, frame level
void Ssi::spi_in_b_transport(tlm::tlm_generic_payload& gp, sc_time& delay) {
  unsigned char* data = gp.get_data_ptr();
  const unsigned len = gp.get_data_length();
  auto* fe = gp.get_extension<SpiFrameExtension>();
  auto* le = gp.get_extension<SpiLinkExtension>();
  const unsigned bits = (fe && fe->bits) ? fe->bits : len * 8;
  if (!data || (bits + 7) / 8 > len) { gp.set_response_status(tlm::TLM_GENERIC_ERROR_RESPONSE); return; }
  std::vector<unsigned char> buf(data, data + len);
  const Ps t = now_ps(delay);
  const bool listening = core_.enabled() && !core_.master();
  const bool drive = listening && core_.slave_output_enabled();
  if (!listening) {
    for (unsigned k = 0; k < bits; ++k) set_bit(buf, k, true);  // not driven (SP4)
    std::memcpy(data, buf.data(), len);
    gp.set_response_status(tlm::TLM_OK_RESPONSE);
    return;
  }
  if (fe && fe->sclk_hz > 0) core_.check_slave_clock(fe->sclk_hz, t);
  const Format f = core_.format();
  if (le && (static_cast<uint8_t>(le->format) != static_cast<uint8_t>(f) ||
             (f == Format::Freescale && le->mode != core_.mode())))
    core_.publisher().emit(to_s(t), "mode_mismatch",
                           {{"master_format", std::to_string(static_cast<int>(le->format))},
                            {"master_mode", std::to_string(le->mode)},
                            {"slave_format", format_name(f)}, {"slave_mode", std::to_string(core_.mode())}},
                           dt::obs::Level::Warn);  // data still exchanged [S-15]
  const unsigned n = core_.data_bits();
  core_.slave_frame_active(true, t);
  if (f == Format::Microwire) {
    uint32_t cmd = 0;
    for (unsigned k = 0; k < 8 && k < bits; ++k) cmd = (cmd << 1) | (bit_of(buf, k) ? 1u : 0u);
    core_.slave_word_done(static_cast<uint16_t>(cmd), t);
    const uint16_t out = core_.slave_next_tx(t);
    for (unsigned k = 0; k < n && 9 + k < bits; ++k)
      set_bit(buf, 9 + k, drive ? ((out >> (n - 1 - k)) & 1u) : true);
    if (bits != 9 + n)
      core_.publisher().emit(to_s(t), "bits_mismatch", {{"bits", std::to_string(bits)}, {"expected", std::to_string(9 + n)}},
                             dt::obs::Level::Warn);
  } else {
    unsigned k = 0;
    for (; k + n <= bits; k += n) {
      const uint16_t out = core_.slave_next_tx(t);
      uint32_t in = 0;
      for (unsigned i = 0; i < n; ++i) {
        in = (in << 1) | (bit_of(buf, k + i) ? 1u : 0u);
        set_bit(buf, k + i, drive ? ((out >> (n - 1 - i)) & 1u) : true);
      }
      core_.slave_word_done(static_cast<uint16_t>(in), t);
    }
    if (k != bits) {
      for (; k < bits; ++k) set_bit(buf, k, true);
      core_.publisher().emit(to_s(t), "bits_mismatch", {{"bits", std::to_string(bits)}, {"word_bits", std::to_string(n)}},
                             dt::obs::Level::Warn);  // trailing partial word dropped [S-15]
    }
  }
  if (!le || le->cs_end) core_.slave_frame_active(false, t);
  std::memcpy(data, buf.data(), len);
  gp.set_response_status(tlm::TLM_OK_RESPONSE);
  kick();
}

// ------------------------------------------------------------ slave, signal level
void Ssi::slave_pin_thread() {
  if (!clk_in.size() || !fss_in.size() || !rx.size()) return;
  wait(SC_ZERO_TIME);
  while (true) {
    if (fss_in->read()) wait(fss_in->negedge_event());
    if (!core_.enabled() || core_.master()) {
      wait(fss_in->posedge_event());
      continue;
    }
    if (core_.format() != Format::Freescale) {
      core_.publisher().emit(sc_time_stamp().to_seconds(), "unsupported_feature",
                             {{"feature", "signal-level slave in TI/Microwire format"}}, dt::obs::Level::Warn);
      wait(fss_in->posedge_event());
      continue;
    }
    const bool cpol = core_.mode() & 2, cpha = core_.mode() & 1;
    const unsigned n = core_.data_bits();
    const bool drive = core_.slave_output_enabled();
    core_.slave_frame_active(true, now_ps());
    // All pin writes go through the output thread (single writer per signal).
    schedule(now_ps(), [this, drive] { write_if_bound(tx_oe, drive); });
    uint16_t out = core_.slave_next_tx(now_ps());
    unsigned out_idx = 0, got = 0;
    uint32_t in = 0;
    auto put = [&]() {
      const bool b = out_idx < n && ((out >> (n - 1 - out_idx)) & 1u);
      ++out_idx;
      if (drive) schedule(now_ps(), [this, b] { write_if_bound(tx, b); });
    };
    if (!cpha) put();  // CPHA=0: first bit valid when Fss falls
    double last_lead = -1;
    while (true) {
      wait(clk_in->value_changed_event() | fss_in->posedge_event());
      if (fss_in->read()) break;
      const bool leading = clk_in->read() != cpol;
      const double now = sc_time_stamp().to_seconds();
      if (leading) {
        if (last_lead >= 0) core_.check_slave_clock(1.0 / (now - last_lead), now_ps());
        last_lead = now;
      }
      const bool sample_edge = leading != cpha;  // CPHA=0: sample leading, CPHA=1: trailing
      if (sample_edge) {
        in = (in << 1) | (rx->read() ? 1u : 0u);
        if (++got == n) {
          core_.slave_word_done(static_cast<uint16_t>(in), now_ps());
          kick();
          in = 0;
          got = 0;
          out = core_.slave_next_tx(now_ps());  // continuous transfer (SPH=1)
          out_idx = 0;
          if (!cpha) put();
        }
      } else {
        put();
      }
    }
    if (got != 0)
      core_.publisher().emit(sc_time_stamp().to_seconds(), "bits_mismatch", {{"partial_bits", std::to_string(got)}},
                             dt::obs::Level::Warn);
    core_.slave_frame_active(false, now_ps());
    schedule(now_ps(), [this] { write_if_bound(tx_oe, false); });
    kick();
  }
}

// ------------------------------------------------------------------- threads
void Ssi::timer_thread() {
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

void Ssi::output_thread() {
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

void Ssi::inputs_thread() {
  if (sysclk_hz.size() > 0) core_.set_sysclk_hz(sysclk_hz->read(), now_ps());
  if (piosc_hz.size() > 0) core_.set_piosc_hz(piosc_hz->read(), now_ps());
  bool rst = reset.size() > 0 && reset->read();
  if (rst) core_.reset(now_ps());
  sc_event_or_list evs;
  bool any = false;
  if (sysclk_hz.size() > 0) { evs |= sysclk_hz->value_changed_event(); any = true; }
  if (piosc_hz.size() > 0) { evs |= piosc_hz->value_changed_event(); any = true; }
  if (reset.size() > 0) { evs |= reset->value_changed_event(); any = true; }
  if (!any) return;
  while (true) {
    wait(evs);
    if (sysclk_hz.size() > 0) core_.set_sysclk_hz(sysclk_hz->read(), now_ps());
    if (piosc_hz.size() > 0) core_.set_piosc_hz(piosc_hz->read(), now_ps());
    if (reset.size() > 0) {
      const bool r = reset->read();
      if (r && !rst) {
        core_.reset(now_ps());
        refresh_idle_pins();
      }
      rst = r;
    }
    kick();
  }
}

}  // namespace dt::soc::tm4c123::ssi
