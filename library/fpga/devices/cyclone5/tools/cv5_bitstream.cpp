// SPDX-License-Identifier: Apache-2.0
// Makes and inspects digital-twin configuration bitstreams (bitstream.hpp), e.g. the initial
// content of the configuration flash model.
//   cv5_bitstream make --device 5CEA7 --image 1 [--usercode 0x1234] [--compressed [--ratio 0.5]]
//                      [--design name] -o out.bin
//   cv5_bitstream info file.bin          (exit 0 = valid)
#include <cstdio>
#include <fstream>
#include <iostream>
#include <iterator>
#include <string>
#include <vector>

#include "dt/fpga/cyclone5/bitstream.hpp"
#include "dt/fpga/cyclone5/device.hpp"

using namespace dt::fpga::cyclone5;

int main(int argc, char** argv) {
  if (argc < 3) {
    std::cerr << "usage: cv5_bitstream make --device D --image N [--usercode U] [--compressed] [--ratio R] [--design S] -o FILE\n"
                 "       cv5_bitstream info FILE\n";
    return 2;
  }
  const std::string cmd = argv[1];
  try {
    if (cmd == "info") {
      std::ifstream f(argv[2], std::ios::binary);
      if (!f) { std::cerr << "cannot open " << argv[2] << "\n"; return 2; }
      std::vector<uint8_t> b((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
      BitstreamInfo i;
      std::string why;
      const bool ok = verify_bitstream(b, i, &why);
      if (!ok && !parse_header(b.data(), b.size(), i, nullptr)) { std::cout << "invalid: " << why << "\n"; return 1; }
      const DeviceInfo* d = DeviceRegistry::instance().find_idcode(i.idcode);
      std::printf("device %s (IDCODE 0x%08X), image %u, usercode 0x%08X, %s, %u bytes, design '%s': %s\n",
                  d ? d->name.c_str() : "?", i.idcode, i.image, i.usercode, i.compressed ? "compressed" : "uncompressed",
                  i.total_bytes, i.design.c_str(), ok ? "valid" : why.c_str());
      return ok ? 0 : 1;
    }
    if (cmd != "make") { std::cerr << "unknown command " << cmd << "\n"; return 2; }
    std::string dev = "5CEA7", out, design;
    uint32_t image = 0, usercode = 0xFFFFFFFFu;
    bool comp = false;
    double ratio = 0.5;
    for (int i = 2; i < argc; ++i) {
      const std::string a = argv[i];
      auto val = [&]() -> std::string { if (i + 1 >= argc) throw std::invalid_argument(a + " needs a value"); return argv[++i]; };
      if (a == "--device") dev = val();
      else if (a == "--image") image = static_cast<uint32_t>(std::stoul(val(), nullptr, 0));
      else if (a == "--usercode") usercode = static_cast<uint32_t>(std::stoul(val(), nullptr, 0));
      else if (a == "--compressed") comp = true;
      else if (a == "--ratio") ratio = std::stod(val());
      else if (a == "--design") design = val();
      else if (a == "-o") out = val();
      else throw std::invalid_argument("unknown option " + a);
    }
    if (out.empty()) throw std::invalid_argument("-o FILE missing");
    auto b = make_bitstream(dev, image, usercode, comp, ratio, design);
    std::ofstream f(out, std::ios::binary);
    f.write(reinterpret_cast<const char*>(b.data()), static_cast<std::streamsize>(b.size()));
    if (!f) { std::cerr << "cannot write " << out << "\n"; return 2; }
    std::printf("%s: %zu bytes, image %u\n", out.c_str(), b.size(), image);
    return 0;
  } catch (const std::exception& e) {
    std::cerr << e.what() << "\n";
    return 2;
  }
}
