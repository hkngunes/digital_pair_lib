// SPDX-License-Identifier: Apache-2.0
// Command-line checker: reads a MAX 10 configuration in a simple line format (written by
// tools/check_max10_config.py from a board file) and runs dt::fpga::max10::check().
//   max10_check config.txt      (or - for stdin)
// Lines:  part P | config_mode M | config_sel N | config_time_s T | clock_hz F | fabric_clock S
//         irq_count N | addr_space N | unmapped S | unknown_cost S
//         image I [invalid]                      (following block/pin lines belong to image I)
//         block ID TYPE BASE IRQ [key=value ...] (IRQ -1 = none; values without spaces)
//         pin PIN BLOCK SIGNAL
//         pll ID TOL_PPM LOCK_S HZ [HZ ...]
// Exit code 0 = fits, 1 = errors, 2 = bad input.
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>

#include "dt/fpga/max10/config.hpp"

using namespace dt::fpga::max10;

int main(int argc, char** argv) {
  if (argc != 2) { std::cerr << "usage: max10_check <file|->\n"; return 2; }
  std::ifstream f;
  std::istream* in = &std::cin;
  if (std::string(argv[1]) != "-") {
    f.open(argv[1]);
    if (!f) { std::cerr << "cannot open " << argv[1] << "\n"; return 2; }
    in = &f;
  }
  Max10Config c;
  c.images.clear();
  ImageConfig* img = nullptr;
  std::string line;
  int ln = 0;
  try {
    while (std::getline(*in, line)) {
      ++ln;
      std::istringstream s(line);
      std::string k;
      if (!(s >> k) || k[0] == '#') continue;
      auto need = [&](ImageConfig* i) { if (!i) throw std::invalid_argument("'image' line missing before " + k); return i; };
      if (k == "part") s >> c.part;
      else if (k == "config_mode") s >> c.config_mode;
      else if (k == "config_sel") s >> c.config_sel;
      else if (k == "config_time_s") s >> c.config_time_s;
      else if (k == "clock_hz") s >> c.clock_hz;
      else if (k == "fabric_clock") s >> c.fabric_clock;
      else if (k == "irq_count") s >> c.irq_count;
      else if (k == "addr_space") { std::string v; s >> v; c.addr_space = std::stoull(v, nullptr, 0); }
      else if (k == "unmapped") s >> c.unmapped;
      else if (k == "unknown_cost") s >> c.unknown_cost;
      else if (k == "image") {
        size_t i = 0; std::string flag;
        s >> i >> flag;
        if (c.images.size() <= i) c.images.resize(i + 1);
        img = &c.images[i];
        img->valid = flag != "invalid";
      } else if (k == "block") {
        BlockReq b; std::string base;
        s >> b.id >> b.type >> base >> b.irq;
        b.base = std::stoull(base, nullptr, 0);
        std::string kv;
        while (s >> kv) {
          auto eq = kv.find('=');
          if (eq == std::string::npos) throw std::invalid_argument("bad key=value '" + kv + "'");
          b.params[kv.substr(0, eq)] = kv.substr(eq + 1);
        }
        need(img)->blocks.push_back(b);
      } else if (k == "pin") {
        PinReq p; s >> p.pin >> p.block >> p.signal;
        need(img)->pins.push_back(p);
      } else if (k == "pll") {
        PllReq p; s >> p.id >> p.tolerance_ppm >> p.lock_time_s;
        double hz;
        while (s >> hz) p.out_hz.push_back(hz);
        c.plls.push_back(p);
      } else {
        throw std::invalid_argument("unknown key '" + k + "'");
      }
    }
  } catch (const std::exception& e) {
    std::cerr << "line " << ln << ": " << e.what() << "\n";
    return 2;
  }
  if (c.images.empty()) c.images.resize(1);
  CheckReport r = check(c);
  std::cout << r.text();
  return r.ok() ? 0 : 1;
}
