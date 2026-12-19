// SPDX-License-Identifier: Apache-2.0
#include "dt/spi/spi_cs_demux.hpp"

#include <cstring>

namespace dt::spi {

using namespace sc_core;
using dt::iface::SpiFrameExtension;
using dt::iface::SpiLinkExtension;

SpiCsDemux::SpiCsDemux(sc_module_name name, const Params& p)
    : sc_module(name), spi_in("spi_in"), spi_out("spi_out"), cs_n("cs_n", p.slaves), params_(p),
      in_frame_(p.slaves, false) {
  pub_.set_source(basename());
  params_.end_marker.resize(p.slaves, false);
  spi_in.register_b_transport(this, &SpiCsDemux::b_transport);
  for (unsigned i = 0; i < p.slaves; ++i)
    sc_spawn(sc_bind(&SpiCsDemux::cs_thread, this, i), sc_gen_unique_name("cs_thread"));
}

bool SpiCsDemux::selected(unsigned i) const { return cs_n[i].size() > 0 && !cs_n[i]->read(); }

void SpiCsDemux::b_transport(tlm::tlm_generic_payload& gp, sc_time& delay) {
  const unsigned n = static_cast<unsigned>(spi_out.size());
  std::vector<unsigned> targets;
  for (unsigned i = 0; i < n && i < params_.slaves; ++i)
    if (selected(i)) targets.push_back(i);
  if (targets.empty())  // slaves without a GPIO select follow the master's own Fss
    for (unsigned i = 0; i < n && i < params_.slaves; ++i)
      if (cs_n[i].size() == 0) targets.push_back(i);
  const unsigned len = gp.get_data_length();
  unsigned char* data = gp.get_data_ptr();
  const double t = (sc_time_stamp() + delay).to_seconds();
  if (targets.empty()) {
    std::memset(data, 0xFF, len);
    pub_.emit(t, "no_slave_selected", {}, dt::obs::Level::Warn);
    gp.set_response_status(tlm::TLM_OK_RESPONSE);
    return;
  }
  if (targets.size() > 1) pub_.emit(t, "cs_conflict", {{"count", std::to_string(targets.size())}}, dt::obs::Level::Warn);
  std::vector<unsigned char> mosi(data, data + len), acc(len, 0xFF);
  auto* master_le = gp.get_extension<SpiLinkExtension>();
  for (unsigned i : targets) {
    std::vector<unsigned char> buf = mosi;
    tlm::tlm_generic_payload g;
    g.set_command(gp.get_command());
    g.set_address(gp.get_address());
    g.set_data_ptr(buf.data());
    g.set_data_length(len);
    g.set_streaming_width(len);
    g.set_response_status(tlm::TLM_INCOMPLETE_RESPONSE);
    SpiFrameExtension fe;
    if (auto* m = gp.get_extension<SpiFrameExtension>()) fe = *m;
    SpiLinkExtension le;
    if (master_le) le = *master_le;
    if (cs_n[i].size() > 0) {
      le.cs_begin = !in_frame_[i];
      le.cs_end = false;  // a GPIO select ends the frame (SP6), not the word
      in_frame_[i] = true;
    }
    g.set_extension(&fe);
    g.set_extension(&le);
    dt::iface::SpiExtensionGuard<SpiFrameExtension> g1{g, &fe};
    dt::iface::SpiExtensionGuard<SpiLinkExtension> g2{g, &le};
    sc_time d = delay;
    spi_out[i]->b_transport(g, d);
    for (unsigned k = 0; k < len; ++k) acc[k] &= buf[k];
  }
  std::memcpy(data, acc.data(), len);
  gp.set_response_status(tlm::TLM_OK_RESPONSE);
}

void SpiCsDemux::cs_thread(unsigned i) {
  if (cs_n[i].size() == 0) return;
  while (true) {
    wait(cs_n[i]->posedge_event());
    if (in_frame_[i] && params_.end_marker[i] && i < spi_out.size()) {
      unsigned char dummy = 0;
      tlm::tlm_generic_payload g;
      g.set_command(tlm::TLM_IGNORE_COMMAND);
      g.set_data_ptr(&dummy);
      g.set_data_length(0);
      g.set_streaming_width(0);
      SpiFrameExtension fe;  // bits = 0 and data_length = 0: frame end marker (SP6)
      SpiLinkExtension le;
      le.cs_begin = false;
      le.cs_end = true;
      g.set_extension(&fe);
      g.set_extension(&le);
      dt::iface::SpiExtensionGuard<SpiFrameExtension> g1{g, &fe};
      dt::iface::SpiExtensionGuard<SpiLinkExtension> g2{g, &le};
      sc_time d = SC_ZERO_TIME;
      spi_out[i]->b_transport(g, d);
    }
    in_frame_[i] = false;
  }
}

}  // namespace dt::spi
