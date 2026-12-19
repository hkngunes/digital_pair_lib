// SPDX-License-Identifier: Apache-2.0
// Observability event (architecture doc section 8: time, source, type, data).
//
// NOTE: The definitions below must stay token-identical to the early copy in
// library/sensors/as5048a/include/dt/obs/event.hpp, so that both headers can
// coexist in one build (ODR). Add new things in other headers (see hub.hpp),
// never here.
#pragma once

#include <cstdint>
#include <functional>
#include <map>
#include <string>

namespace dt::obs {

struct Event {
  double time_s = 0.0;                    // simulation time in seconds
  std::string source;                     // component instance id, e.g. "enc"
  std::string type;                       // e.g. "spi_frame", "spi_error"
  std::map<std::string, std::string> data;  // free-form key/value payload
};

using EventSink = std::function<void(const Event&)>;

}  // namespace dt::obs
