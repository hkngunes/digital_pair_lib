// SPDX-License-Identifier: Apache-2.0
// f28388d_run: power on the whole F28388D (CPU1, CPU2, CM) with the firmware found in the flash
// folders and print what goes out on the serial lines, line by line, with the line in front:
// "[SCI-A]" .. "[SCI-D]" (whichever C28x core owns the SCI by CPUSEL5) and "[CM UART0]". CPU1
// boots CPU2 and the CM as on the device.
//
//   f28388d_run <flash_dir> [-t seconds] [--sci list|all|none] [--no-uart] [--events]
//               [--sync us] [--no-persist] [--xtal hz]
// <flash_dir> holds cpu1/, cpu2/ and cm/ (cpu2/ and cm/ may be missing). Default --sci all.
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <string>

#include "dt/soc/f28388d/device.hpp"

using namespace dt::soc::f28388d;
using dt::soc::c2000::kPsPerS;

int main(int argc, char** argv) {
  F28388dConfig cfg;
  double secs = 1.0;
  std::string sci = "ABCD", dir;
  bool events = false, uart = true;
  for (int i = 1; i < argc; ++i) {
    std::string a = argv[i];
    auto next = [&]() -> std::string { return i + 1 < argc ? argv[++i] : ""; };
    if (a == "-t") secs = std::atof(next().c_str());
    else if (a == "--sci") { sci = next(); if (sci == "all") sci = "ABCD"; if (sci == "none") sci.clear(); }
    else if (a == "--no-uart") uart = false;
    else if (a == "--events") events = true;
    else if (a == "--sync") cfg.sync_ps = uint64_t(std::atof(next().c_str()) * 1e6);
    else if (a == "--no-persist") cfg.cpu1.persist_flash = cfg.cpu2.persist_flash = false;
    else if (a == "--xtal") cfg.cpu1.xtal_hz = std::atof(next().c_str());
    else if (a == "-h" || a == "--help" || !dir.empty()) {
      std::printf("usage: f28388d_run <flash_dir with cpu1/ cpu2/ cm/> [-t s] [--sci ABCD|all|none]\n"
                  "                   [--no-uart] [--events] [--sync us] [--no-persist] [--xtal hz]\n");
      return a == "-h" || a == "--help" ? 0 : 1;
    } else dir = a;
  }
  if (dir.empty()) {
    std::fprintf(stderr, "f28388d_run: no flash folder (see --help)\n");
    return 1;
  }
  namespace fs = std::filesystem;
  cfg.cpu1.flash_dir = (fs::path(dir) / "cpu1").string();
  if (fs::is_directory(fs::path(dir) / "cpu2")) cfg.cpu2.flash_dir = (fs::path(dir) / "cpu2").string();
  if (fs::is_directory(fs::path(dir) / "cm")) cfg.cm.flash_dir = (fs::path(dir) / "cm").string();
  F28388d dev(cfg);
  if (events)
    dev.set_event_sink([](const dt::obs::Event& e) {
      std::fprintf(stderr, "[%.6f] %s %s", e.time_s, e.source.c_str(), e.type.c_str());
      for (const auto& [k, v] : e.data) std::fprintf(stderr, " %s=%s", k.c_str(), v.c_str());
      std::fputc('\n', stderr);
    });
  // one line buffer per serial line, so that the outputs do not mix inside a line
  std::string line[5];
  const char* tags[5] = {"SCI-A", "SCI-B", "SCI-C", "SCI-D", "CM UART0"};
  auto put = [&](unsigned i, char c) {
    if (c == '\r') return;
    if (c != '\n') { line[i] += c; return; }
    std::printf("[%s] %s\n", tags[i], line[i].c_str());
    std::fflush(stdout);
    line[i].clear();
  };
  dev.cpu1().on_sci_tx = [&](unsigned i, const SciFrame& f) {
    if (i < 4 && sci.find(char('A' + i)) != std::string::npos) put(i, char(f.data & 0xFF));
  };
  if (uart) dev.cm().on_uart_tx = [&](const dt::serial::SerialFrame& f) { put(4, char(f.data & 0xFF)); };
  PowerOnReport rep;
  if (!dev.power_on(&rep)) {
    std::fprintf(stderr, "f28388d_run: CPU1: %s\n", rep.cpu1.c_str());
    return 2;
  }
  if (!rep.cpu2.empty()) std::fprintf(stderr, "f28388d_run: CPU2: %s\n", rep.cpu2.c_str());
  if (!rep.cm.empty()) std::fprintf(stderr, "f28388d_run: CM: %s\n", rep.cm.c_str());
  dev.run_for(uint64_t(secs * double(kPsPerS)));
  for (unsigned i = 0; i < 5; ++i)
    if (!line[i].empty()) std::printf("[%s] %s\n", tags[i], line[i].c_str());
  std::fprintf(stderr, "f28388d_run: %.6f s, CPU1 PC=0x%06x, CPU2 %s PC=0x%06x, CM %s PC=0x%08x (%s)\n", dev.now_s(),
               dev.cpu1().cpu().regs().pc, dev.cpu2_running() ? "running" : "in reset", dev.cpu2().cpu().regs().pc,
               dev.cm().running() ? "running" : dev.cm().stopped() ? "stopped" : "in reset", dev.cm().core().r(15),
               dev.cm().symbol_at(dev.cm().core().r(15)).c_str());
  return 0;
}
