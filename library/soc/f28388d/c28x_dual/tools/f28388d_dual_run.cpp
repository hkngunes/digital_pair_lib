// SPDX-License-Identifier: Apache-2.0
// f28388d_dual_run: power on the F28388D's two C28x cores (CPU1 + CPU2) with the firmware found
// in their flash folders and print what they send on SCI to stdout. CPU1 boots CPU2
// (Device_bootCPU2) as on the device.
//
//   f28388d_dual_run <cpu1_flash_dir> [cpu2_flash_dir] [-t seconds] [--sci A|B|C|D|all]
//                    [--events] [--sync us] [--no-persist] [--xtal hz]
// Without cpu2_flash_dir, <cpu1_flash_dir>/../cpu2 is used when it exists.
// Shared peripherals by CPUSELx are not modelled yet (M5): CPU2's SCI writes print nothing.
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <string>

#include "dt/soc/f28388d/c28x_dual.hpp"

using namespace dt::soc::f28388d;
using dt::soc::c2000::kPsPerS;

int main(int argc, char** argv) {
  C28xDualConfig cfg;
  double secs = 1.0;
  std::string sci = "A";
  bool events = false;
  int dirs = 0;
  for (int i = 1; i < argc; ++i) {
    std::string a = argv[i];
    auto next = [&]() -> std::string { return i + 1 < argc ? argv[++i] : ""; };
    if (a == "-t") secs = std::atof(next().c_str());
    else if (a == "--sci") sci = next();
    else if (a == "--events") events = true;
    else if (a == "--sync") cfg.sync_ps = uint64_t(std::atof(next().c_str()) * 1e6);
    else if (a == "--no-persist") cfg.cpu1.persist_flash = cfg.cpu2.persist_flash = false;
    else if (a == "--xtal") cfg.cpu1.xtal_hz = std::atof(next().c_str());
    else if (a == "-h" || a == "--help") {
      std::printf("usage: f28388d_dual_run <cpu1_flash_dir> [cpu2_flash_dir] [-t s] [--sci A|B|C|D|all]\n"
                  "                        [--events] [--sync us] [--no-persist] [--xtal hz]\n");
      return 0;
    } else if (dirs++ == 0) cfg.cpu1.flash_dir = a;
    else cfg.cpu2.flash_dir = a;
  }
  if (cfg.cpu2.flash_dir.empty() && !cfg.cpu1.flash_dir.empty()) {
    const auto p = std::filesystem::path(cfg.cpu1.flash_dir).parent_path() / "cpu2";
    if (std::filesystem::is_directory(p)) cfg.cpu2.flash_dir = p.string();
  }
  C28xDual dev(cfg);
  if (events)
    dev.set_event_sink([](const dt::obs::Event& e) {
      std::fprintf(stderr, "[%.6f] %s %s", e.time_s, e.source.c_str(), e.type.c_str());
      for (const auto& [k, v] : e.data) std::fprintf(stderr, " %s=%s", k.c_str(), v.c_str());
      std::fputc('\n', stderr);
    });
  dev.cpu1().on_sci_tx = [&](unsigned i, const SciFrame& f) {
    if (sci == "all" || (sci.size() == 1 && unsigned(sci[0] - 'A') == i)) {
      std::fputc(int(f.data & 0xFF), stdout);
      std::fflush(stdout);
    }
  };
  std::string err, err2;
  if (!dev.power_on(&err, &err2)) {
    std::fprintf(stderr, "f28388d_dual_run: CPU1: %s\n", err.c_str());
    return 2;
  }
  if (!err2.empty()) std::fprintf(stderr, "f28388d_dual_run: CPU2: %s\n", err2.c_str());
  dev.run_for(uint64_t(secs * double(kPsPerS)));
  std::fprintf(stderr, "\nf28388d_dual_run: %.6f s, CPU1 PC=0x%06x, CPU2 %s PC=0x%06x\n", dev.now_s(),
               dev.cpu1().cpu().regs().pc, dev.cpu2_running() ? "running" : "in reset",
               dev.cpu2().cpu().regs().pc);
  return 0;
}
