// SPDX-License-Identifier: Apache-2.0
// f28388d_cm_run: power on the F28388D's CPU1 and CM with the firmware found in their flash
// folders and print what they send on CPU1's SCI and the CM's UART0 to stdout, line by line with
// "[CPU1 SCI-A]" / "[CM UART0]" in front. CPU1 boots the CM (Device_bootCM) as on the device.
//
//   f28388d_cm_run <cpu1_flash_dir> [cm_flash_dir] [-t seconds] [--sci A|B|C|D|none]
//                  [--uart|--no-uart] [--events] [--sync us] [--no-persist] [--xtal hz]
//                  [--send text] [--send-after ms]
// Without cm_flash_dir, <cpu1_flash_dir>/../cm is used when it exists. --send puts the text into
// the CM's UART0 receiver (escapes \r, \n) when the CM has run --send-after ms (default 10).
#include <cstdio>
#include <algorithm>
#include <cstdlib>
#include <filesystem>
#include <string>

#include "dt/soc/f28388d/cpu1_cm.hpp"

using namespace dt::soc::f28388d;
using dt::soc::c2000::kPsPerS;

int main(int argc, char** argv) {
  Cpu1CmConfig cfg;
  double secs = 1.0;
  std::string sci = "A", send;
  double send_after_ms = 10.0;
  bool events = false, uart = true;
  int dirs = 0;
  for (int i = 1; i < argc; ++i) {
    std::string a = argv[i];
    auto next = [&]() -> std::string { return i + 1 < argc ? argv[++i] : ""; };
    if (a == "-t") secs = std::atof(next().c_str());
    else if (a == "--sci") sci = next();
    else if (a == "--uart") uart = true;
    else if (a == "--no-uart") uart = false;
    else if (a == "--events") events = true;
    else if (a == "--sync") cfg.sync_ps = uint64_t(std::atof(next().c_str()) * 1e6);
    else if (a == "--no-persist") cfg.cpu1.persist_flash = false;
    else if (a == "--xtal") cfg.cpu1.xtal_hz = std::atof(next().c_str());
    else if (a == "--send") {
      for (std::string s = next(); !s.empty();) {
        if (s.size() > 1 && s[0] == '\\') { send += s[1] == 'r' ? '\r' : s[1] == 'n' ? '\n' : s[1]; s.erase(0, 2); }
        else { send += s[0]; s.erase(0, 1); }
      }
    } else if (a == "--send-after") send_after_ms = std::atof(next().c_str());
    else if (a == "-h" || a == "--help") {
      std::printf("usage: f28388d_cm_run <cpu1_flash_dir> [cm_flash_dir] [-t s] [--sci A|B|C|D|none]\n"
                  "                      [--uart|--no-uart] [--events] [--sync us] [--no-persist]\n"
                  "                      [--xtal hz] [--send text] [--send-after ms]\n");
      return 0;
    } else if (dirs++ == 0) cfg.cpu1.flash_dir = a;
    else cfg.cm.flash_dir = a;
  }
  if (cfg.cm.flash_dir.empty() && !cfg.cpu1.flash_dir.empty()) {
    const auto p = std::filesystem::path(cfg.cpu1.flash_dir).parent_path() / "cm";
    if (std::filesystem::is_directory(p)) cfg.cm.flash_dir = p.string();
  }
  Cpu1Cm dev(cfg);
  if (events)
    dev.set_event_sink([](const dt::obs::Event& e) {
      std::fprintf(stderr, "[%.6f] %s %s", e.time_s, e.source.c_str(), e.type.c_str());
      for (const auto& [k, v] : e.data) std::fprintf(stderr, " %s=%s", k.c_str(), v.c_str());
      std::fputc('\n', stderr);
    });
  // one line buffer per source, so that the two outputs do not mix inside a line
  std::string line_sci, line_uart;
  auto put = [](std::string& buf, const char* tag, char c) {
    if (c == '\r') return;
    if (c != '\n') { buf += c; return; }
    std::printf("[%s] %s\n", tag, buf.c_str());
    std::fflush(stdout);
    buf.clear();
  };
  const std::string sci_tag = "CPU1 SCI-" + sci;
  dev.cpu1().on_sci_tx = [&](unsigned i, const SciFrame& f) {
    if (sci.size() == 1 && unsigned(sci[0] - 'A') == i) put(line_sci, sci_tag.c_str(), char(f.data & 0xFF));
  };
  if (uart)
    dev.cm().on_uart_tx = [&](const dt::serial::SerialFrame& f) { put(line_uart, "CM UART0", char(f.data & 0xFF)); };
  std::string err, err_cm;
  if (!dev.power_on(&err, &err_cm)) {
    std::fprintf(stderr, "f28388d_cm_run: CPU1: %s\n", err.c_str());
    return 2;
  }
  if (!err_cm.empty()) std::fprintf(stderr, "f28388d_cm_run: CM: %s\n", err_cm.c_str());
  const uint64_t end = dev.now_ps() + uint64_t(secs * double(kPsPerS));
  if (!send.empty()) {
    dev.run_until([&] { return dev.cm().running() && dev.cm().uart().baud() > 0; }, end - dev.now_ps());
    if (dev.now_ps() < end) dev.run_for(std::min(end - dev.now_ps(), uint64_t(send_after_ms * 1e9)));
    for (char c : send) {
      dev.cm().uart_receive_char(uint8_t(c));
      dev.run_for(uint64_t(dev.cm().uart().bit_time_s() * 10 * double(kPsPerS)) + 1);
    }
  }
  if (dev.now_ps() < end) dev.run_for(end - dev.now_ps());
  if (!line_sci.empty()) std::printf("[%s] %s\n", sci_tag.c_str(), line_sci.c_str());
  if (!line_uart.empty()) std::printf("[CM UART0] %s\n", line_uart.c_str());
  std::fprintf(stderr, "f28388d_cm_run: %.6f s, CPU1 PC=0x%06x, CM %s PC=0x%08x (%s)\n", dev.now_s(),
               dev.cpu1().cpu().regs().pc, dev.cm().running() ? "running" : dev.cm().stopped() ? "stopped" : "in reset",
               dev.cm().core().r(15), dev.cm().symbol_at(dev.cm().core().r(15)).c_str());
  return 0;
}
