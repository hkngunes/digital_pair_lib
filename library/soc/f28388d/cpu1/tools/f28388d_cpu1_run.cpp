// SPDX-License-Identifier: Apache-2.0
// f28388d_cpu1_run: power on a TMS320F28388D (CPU1) with the firmware found in a flash folder and
// print what the program sends on SCI-A (or another SCI) to stdout.
//
//   f28388d_cpu1_run <flash_dir> [-t seconds] [--sci A|B|C|D|all] [--events] [--boot pins|flash|debugger]
//               [--firmware file] [--no-persist] [--trace] [--xtal hz] [--rx "text"]
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

#include "dt/soc/f28388d/cpu1.hpp"

using namespace dt::soc::f28388d;
using dt::soc::c2000::format_name;
using dt::soc::c2000::kPsPerS;

int main(int argc, char** argv) {
  Cpu1Config cfg;
  double secs = 1.0;
  std::string sci = "A", rx;
  bool events = false;
  for (int i = 1; i < argc; ++i) {
    std::string a = argv[i];
    auto next = [&]() -> std::string { return i + 1 < argc ? argv[++i] : ""; };
    if (a == "-t") secs = std::atof(next().c_str());
    else if (a == "--sci") sci = next();
    else if (a == "--events") events = true;
    else if (a == "--boot") cfg.boot = next();
    else if (a == "--firmware") cfg.firmware = next();
    else if (a == "--no-persist") cfg.persist_flash = false;
    else if (a == "--trace") { cfg.trace = true; events = true; }
    else if (a == "--xtal") cfg.xtal_hz = std::atof(next().c_str());
    else if (a == "--rx") rx = next();
    else if (a == "-h" || a == "--help") {
      std::printf("usage: f28388d_cpu1_run <flash_dir> [-t s] [--sci A|B|C|D|all] [--events] [--boot pins|flash|debugger]\n"
                  "                   [--firmware file] [--no-persist] [--trace] [--xtal hz] [--rx text]\n");
      return 0;
    } else cfg.flash_dir = a;
  }
  Cpu1 dev(cfg);
  if (events)
    dev.set_event_sink([](const dt::obs::Event& e) {
      std::fprintf(stderr, "[%.6f] %s %s", e.time_s, e.source.c_str(), e.type.c_str());
      for (const auto& [k, v] : e.data) std::fprintf(stderr, " %s=%s", k.c_str(), v.c_str());
      std::fputc('\n', stderr);
    });
  dev.on_sci_tx = [&](unsigned i, const SciFrame& f) {
    if (sci == "all" || (sci.size() == 1 && unsigned(sci[0] - 'A') == i)) {
      std::fputc(int(f.data & 0xFF), stdout);
      std::fflush(stdout);
    }
  };
  std::string err;
  if (!dev.power_on(&err)) {
    std::fprintf(stderr, "f28388d_cpu1_run: %s\n", err.c_str());
    return 2;
  }
  std::fprintf(stderr, "f28388d_cpu1_run: %s (%s)\n", dev.firmware_path().c_str(), format_name(dev.image().format));
  const uint64_t total = uint64_t(secs * double(kPsPerS));
  uint64_t done = 0;
  const uint64_t slice = kPsPerS / 1000;
  size_t rx_pos = 0;
  while (done < total && !dev.stopped()) {
    if (rx_pos < rx.size()) {   // one character per ms into the selected SCI
      SciFrame f;
      f.data = uint8_t(rx[rx_pos++]);
      dev.sci_receive(sci.size() == 1 ? unsigned(sci[0] - 'A') : 0, f);
    }
    const uint64_t r = dev.run_for(std::min(slice, total - done));
    if (!r) break;
    done += r;
  }
  const auto& r = dev.cpu().regs();
  std::fprintf(stderr, "\nf28388d_cpu1_run: %.6f s, %llu instructions, PC=0x%06x%s\n", dev.now_s(),
               (unsigned long long)dev.cpu().instructions(), r.pc, dev.stopped() ? " (stopped)" : "");
  return 0;
}
