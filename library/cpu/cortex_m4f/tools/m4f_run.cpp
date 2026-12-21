// SPDX-License-Identifier: Apache-2.0
// m4f_run: run an ELF on the Cortex-M4F core with flat memory and semihosting.
//   m4f_run [--max-cycles N] [--hz F] [--trace] [--no-dmi] [--map base:size ...]
//           [--no-fpu] [--num-irq N] program.elf
// --no-fpu --num-irq 64: the core as the F28388D CM uses it (Cortex-M4 without FPU, 80 vectors).
// Default map: 0x00000000 4 MiB (code, read/write so the loader can fill it),
//              0x20000000 4 MiB SRAM, 0x40000000 64 KiB scratch.
// Exit status = semihosting exit code; 124 when the cycle budget runs out; 125 on lockup.
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

#include "flat_memory.hpp"

using namespace dt::cpu::cortex_m4f;

int main(int argc, char** argv) {
  uint64_t max_cycles = 2'000'000'000ull;
  double hz = 25e6;
  bool trace = false, dmi = true, stats = false, fpu = true;
  unsigned num_irq = 0;
  std::string elf;
  test::FlatMemory mem;
  bool custom_map = false;
  for (int i = 1; i < argc; ++i) {
    std::string a = argv[i];
    if (a == "--max-cycles" && i + 1 < argc) max_cycles = std::strtoull(argv[++i], nullptr, 0);
    else if (a == "--hz" && i + 1 < argc) hz = std::atof(argv[++i]);
    else if (a == "--trace") trace = true;
    else if (a == "--no-dmi") dmi = false;
    else if (a == "--stats") stats = true;
    else if (a == "--no-fpu") fpu = false;
    else if (a == "--num-irq" && i + 1 < argc) num_irq = static_cast<unsigned>(std::strtoul(argv[++i], nullptr, 0));
    else if (a == "--map" && i + 1 < argc) {
      std::string m = argv[++i];
      const auto c = m.find(':');
      mem.add(static_cast<uint32_t>(std::strtoul(m.substr(0, c).c_str(), nullptr, 0)),
              static_cast<uint32_t>(std::strtoul(m.substr(c + 1).c_str(), nullptr, 0)), true, m);
      custom_map = true;
    } else elf = a;
  }
  if (elf.empty()) { std::fprintf(stderr, "usage: m4f_run [options] program.elf\n"); return 2; }
  if (!custom_map) {
    mem.add(0x00000000, 4u << 20, true, "code");
    mem.add(0x20000000, 4u << 20, true, "sram");
    mem.add(0x40000000, 64u << 10, true, "scratch");
  }
  mem.dmi = dmi;
  if (!mem.load_elf(elf)) { std::fprintf(stderr, "cannot load %s\n", elf.c_str()); return 2; }
  Config cfg;
  cfg.semihosting = true;
  cfg.fpu = fpu;
  if (num_irq) cfg.num_irq = num_irq;
  Core core(cfg, mem);
  core.set_cpu_hz(hz);
  int code = -1;
  core.on_semihost_exit = [&](int c) { code = c; };
  core.on_semihost_write = [](const std::string& s) { std::fputs(s.c_str(), stdout); };
  if (trace) {
    core.trace_instructions = true;
  }
  core.event_sink = [&](const dt::obs::Event& e) {
    if (e.type == "insn" || e.type == "cpu_fault" || e.type == "cpu_lockup" || (trace && e.type == "cpu_exception")) {
      std::fprintf(stderr, "[%s]", e.type.c_str());
      for (auto& [k, v] : e.data) std::fprintf(stderr, " %s=%s", k.c_str(), v.c_str());
      std::fprintf(stderr, "\n");
    }
  };
  core.reset();
  const auto t0 = std::chrono::steady_clock::now();
  while (core.state() == State::Running || core.state() == State::Sleeping) {
    if (core.cycle_count() >= max_cycles) break;
    if (core.state() == State::Sleeping) {
      const uint64_t c = core.cycles_until_timer_event();
      if (c == UINT64_MAX) break;
      core.advance_idle(c);
      continue;
    }
    core.run(1'000'000);
  }
  const double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  if (stats)
    std::fprintf(stderr, "instructions=%llu cycles=%llu host_s=%.3f MIPS=%.1f\n",
                 static_cast<unsigned long long>(core.instruction_count()), static_cast<unsigned long long>(core.cycle_count()),
                 secs, core.instruction_count() / secs / 1e6);
  std::fflush(stdout);
  if (core.state() == State::Lockup) { std::fprintf(stderr, "LOCKUP pc=0x%08X\n", core.r(15)); return 125; }
  if (core.state() == State::Halted) return code;
  if (core.state() == State::Sleeping) { std::fprintf(stderr, "sleeping forever (WFI with nothing pending)\n"); return 126; }
  std::fprintf(stderr, "cycle budget exhausted pc=0x%08X\n", core.r(15));
  return 124;
}
