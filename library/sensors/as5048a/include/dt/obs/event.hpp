// SPDX-License-Identifier: Apache-2.0
// Minimal observability event type used by the AS5048A model.
//
// ASSUMPTION: The architecture document (section 8) says every component
// publishes time-stamped events (time, source, type, data) but the library's
// common observability API does not exist yet. This header is a placeholder
// with exactly those four fields. When library/common defines the real API,
// replace this header and adapt As5048a::publish().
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
