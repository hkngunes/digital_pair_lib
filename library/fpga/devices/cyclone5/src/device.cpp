// SPDX-License-Identifier: Apache-2.0
#include "dt/fpga/cyclone5/device.hpp"

#include <algorithm>
#include <cctype>
#include <stdexcept>

namespace dt::fpga::cyclone5 {

DeviceRegistry& DeviceRegistry::instance() {
  static DeviceRegistry r;
  return r;
}
DeviceRegistry::DeviceRegistry() { register_generated_devices(*this); }
void DeviceRegistry::add(DeviceInfo d) { devs_[d.name] = std::move(d); }
const DeviceInfo* DeviceRegistry::find(const std::string& n) const {
  auto it = devs_.find(n);
  return it == devs_.end() ? nullptr : &it->second;
}
const DeviceInfo* DeviceRegistry::find_idcode(uint32_t id) const {
  for (auto& [_, d] : devs_)
    if (d.idcode == id) return &d;
  return nullptr;
}
std::vector<std::string> DeviceRegistry::names() const {
  std::vector<std::string> v;
  for (auto& [k, _] : devs_) v.push_back(k);
  return v;
}

PartInfo decode_part(const std::string& part_in) {
  std::string part;
  for (char c : part_in) part += static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
  auto bad = [&](const std::string& why) {
    return std::invalid_argument("cyclone5: part '" + part_in + "': " + why +
                                 " (expected e.g. 5CEFA7U19I7N = 5C E, option F, member A7, package U19, grade I7, N)");
  };
  // 5C | variant E | option (one letter, E variant) | member A<n> | package U19/F23 ... | temp | speed | suffix
  if (part.size() < 11 || part.compare(0, 2, "5C") != 0) throw bad("not a Cyclone V ordering code");
  size_t i = 2;
  const char variant = part[i++];
  if (variant != 'E') throw bad("only the E variant is modelled (GX/GT/SE/SX/ST: add a device.yaml and decoding)");
  PartInfo p;
  p.part = part_in;
  p.option = part[i++];
  if (part[i] != 'A' || !std::isdigit(static_cast<unsigned char>(part[i + 1]))) throw bad("member code A<n> missing");
  const std::string dev = std::string("5C") + variant + part.substr(i, 2);
  i += 2;
  p.device = DeviceRegistry::instance().find(dev);
  if (!p.device) {
    std::string k;
    for (auto& n : DeviceRegistry::instance().names()) k += (k.empty() ? "" : ", ") + n;
    throw bad("device " + dev + " has no device.yaml (known: " + k + ")");
  }
  const DeviceInfo& d = *p.device;
  if (std::find(d.options.begin(), d.options.end(), p.option) == d.options.end())
    throw bad(std::string("option '") + p.option + "' does not exist for " + dev);
  size_t j = i + 1;
  while (j < part.size() && std::isdigit(static_cast<unsigned char>(part[j]))) ++j;
  const std::string pkg = part.substr(i, j - i);
  auto pit = d.packages.find(pkg);
  if (pit == d.packages.end()) {
    std::string k;
    for (auto& [c, _] : d.packages) k += (k.empty() ? "" : ", ") + c;
    throw bad("package '" + pkg + "' not offered for " + dev + " (" + k + ")");
  }
  p.package = &pit->second;
  if (j + 2 > part.size()) throw bad("temperature/speed grade missing");
  p.temperature = part[j];
  if (!std::isdigit(static_cast<unsigned char>(part[j + 1]))) throw bad("speed grade missing");
  p.speed = static_cast<unsigned>(part[j + 1] - '0');
  p.suffix = part.substr(j + 2);
  auto g = d.grades.find(p.temperature);
  if (g == d.grades.end()) throw bad(std::string("temperature grade '") + p.temperature + "' does not exist");
  if (std::find(g->second.begin(), g->second.end(), p.speed) == g->second.end())
    throw bad(std::string("speed grade ") + std::to_string(p.speed) + " is not offered with temperature grade " + p.temperature);
  if (!(p.suffix.empty() || p.suffix == "N" || p.suffix == "ES" || p.suffix == "NES"))
    throw bad("unknown suffix '" + p.suffix + "' (N, ES or none)");
  return p;
}

}  // namespace dt::fpga::cyclone5
