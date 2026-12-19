// SPDX-License-Identifier: Apache-2.0
// ARM semihosting subset (BKPT 0xAB), only when Config::semihosting = true.
// Used by tests: console output and exit. A real TM4C123 without a debugger
// would take a HardFault on BKPT instead.
#include <ctime>
#include <string>

#include "dt/cpu/cortex_m4f/core.hpp"

namespace dt::cpu::cortex_m4f {

void Core::semihosting() {
  const uint32_t op = R_[0], arg = R_[1];
  auto rd = [&](uint32_t a, unsigned sz) { uint32_t v = 0; debug_read(a, sz, v); return v; };
  auto out = [&](const std::string& s) {
    if (on_semihost_write) on_semihost_write(s);
    emit("semihost_write", {{"text", s}});
  };
  switch (op) {
    case 0x01: { static uint32_t next = 1; R_[0] = next++; return; }        // SYS_OPEN (":tt" etc.)
    case 0x02: R_[0] = 0; return;                                         // SYS_CLOSE
    case 0x03: out(std::string(1, static_cast<char>(rd(arg, 1)))); return;  // SYS_WRITEC
    case 0x04: {                                                          // SYS_WRITE0
      std::string s;
      for (uint32_t a = arg; s.size() < 65536; ++a) { const char c = static_cast<char>(rd(a, 1)); if (!c) break; s += c; }
      out(s);
      return;
    }
    case 0x05: {                                                          // SYS_WRITE
      const uint32_t buf = rd(arg + 4, 4), len = rd(arg + 8, 4);
      std::string s;
      for (uint32_t i = 0; i < len && i < 65536; ++i) s += static_cast<char>(rd(buf + i, 1));
      out(s);
      R_[0] = 0;
      return;
    }
    case 0x06: R_[0] = rd(arg + 8, 4); return;                             // SYS_READ: nothing read
    case 0x09: R_[0] = 1; return;                                         // SYS_ISTTY
    case 0x0A: R_[0] = 0; return;                                         // SYS_SEEK
    case 0x0C: R_[0] = 0; return;                                         // SYS_FLEN
    case 0x10: R_[0] = static_cast<uint32_t>(now() * 100.0); return;      // SYS_CLOCK (centiseconds)
    case 0x11: R_[0] = static_cast<uint32_t>(std::time(nullptr)); return;   // SYS_TIME
    case 0x13: R_[0] = 0; return;                                         // SYS_ERRNO
    case 0x15: debug_write(rd(arg, 4), 1, 0); R_[0] = 0; return;          // SYS_GET_CMDLINE: empty
    case 0x16: { const uint32_t blk = rd(arg, 4); for (unsigned i = 0; i < 4; ++i) debug_write(blk + 4 * i, 4, 0); return; }  // SYS_HEAPINFO
    case 0x18: case 0x20: {                                               // SYS_EXIT / SYS_EXIT_EXTENDED
      int code;
      if (op == 0x18) code = (arg == 0x20026) ? 0 : 1;
      else code = (rd(arg, 4) == 0x20026) ? static_cast<int>(rd(arg + 4, 4)) : 1;
      state_ = State::Halted;
      emit("semihost_exit", {{"code", std::to_string(code)}});
      if (on_semihost_exit) on_semihost_exit(code);
      return;
    }
    default:
      R_[0] = static_cast<uint32_t>(-1);
      return;
  }
}

}  // namespace dt::cpu::cortex_m4f
