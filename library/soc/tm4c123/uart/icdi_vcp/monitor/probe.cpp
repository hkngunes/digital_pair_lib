// SPDX-License-Identifier: Apache-2.0
// Monitor probe of icdi_vcp (contract: monitor.yaml): console ring + send action.
#include <memory>

#include "dt/mon/probe.hpp"
#include "dt/serial/serial_endpoint.hpp"

DT_MON_PROBE(icdi_vcp, [](dt::mon::ProbeContext& c) {
  auto* ep = c.model<dt::serial::SerialEndpoint>();
  auto ring = c.ring("console");
  auto count = std::make_shared<uint64_t>(0);
  auto prev = ep->on_byte;   // keep the runner's hook (dt_board_sim prints the text)
  ep->on_byte = [prev, ring, count](uint8_t ch, bool err) {
    if (prev) prev(ch, err);
    if (err) return;
    ++*count;
    const char b = static_cast<char>(ch);
    ring(&b, 1);
  };
  c.u("rx_bytes", [count] { return *count; });
  c.u("rx_errors", [ep] { return ep->rx_errors(); });
  c.f("baud", [ep] { return ep->line_baud(); });
  c.u("tx_idle", [ep] { return ep->tx_idle(); });
  c.action("send", [ep](const dt::mon::Args& a) {
    std::vector<uint8_t> bytes;
    for (const auto& s : a)
      for (size_t i = 0; i + 1 < s.size(); i += 2) bytes.push_back(static_cast<uint8_t>(std::stoul(s.substr(i, 2), nullptr, 16)));
    ep->send_bytes(bytes);
  });
});
