// SPDX-License-Identifier: Apache-2.0
#include "dt/fpga/max10/device.hpp"

#include <cctype>
#include <stdexcept>

namespace dt::fpga::max10 {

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
std::vector<std::string> DeviceRegistry::names() const {
  std::vector<std::string> v;
  for (auto& [k, _] : devs_) v.push_back(k);
  return v;
}

namespace {
std::string join(const std::vector<std::string>& v) {
  std::string s;
  for (auto& x : v) s += (s.empty() ? "" : ", ") + x;
  return s;
}
}  // namespace

PartInfo decode_part(const std::string& part) {
  // 10M16 SA U169 C 8 G : device(5) option(2) package(letter+digits) temp(1) speed(1) suffix
  auto bad = [&](const std::string& why) -> std::invalid_argument {
    return std::invalid_argument("max10: part '" + part + "': " + why +
                                 " (expected e.g. 10M16SAU169C8G = device 10M16, option SA, package U169, grade C8)");
  };
  PartInfo p;
  p.part = part;
  std::string s;
  for (char ch : part) s += static_cast<char>(std::toupper(static_cast<unsigned char>(ch)));
  if (s.size() < 5) throw bad("too short");
  const std::string dev = s.substr(0, 5);
  p.device = DeviceRegistry::instance().find(dev);
  if (!p.device) throw bad("unknown device '" + dev + "'; known: " + join(DeviceRegistry::instance().names()));
  size_t i = 5;
  if (s.size() < i + 2) throw bad("missing feature option (SC, SA, DC, DF, DA)");
  const std::string opt = s.substr(i, 2);
  i += 2;
  bool known = false;
  for (auto& o : p.device->options) known |= (o == opt);
  if (!known) throw bad("option '" + opt + "' not offered for " + dev + "; offered: " + join(p.device->options));
  p.single_supply = opt[0] == 'S';
  p.feature = opt[1];
  size_t j = i + 1;
  while (j < s.size() && std::isdigit(static_cast<unsigned char>(s[j]))) ++j;
  const std::string pkg = s.substr(i, j - i);
  if (pkg.size() < 2) throw bad("missing package code (E144, U169, U324, F256, F484 ...)");
  auto it = p.device->packages.find(pkg);
  if (it == p.device->packages.end()) {
    std::vector<std::string> k;
    for (auto& [c, _] : p.device->packages) k.push_back(c);
    throw bad("package '" + pkg + "' not offered for " + dev + "; offered: " + join(k));
  }
  p.package = &it->second;
  if (p.single_supply && !p.package->supply_single)
    throw bad("package " + pkg + " is not offered as a single-supply (S) device");
  if (!p.single_supply && !p.package->supply_dual)
    throw bad("package " + pkg + " is not offered as a dual-supply (D) device");
  p.adc_blocks = p.package->adc_blocks;
  p.adc_dual_function_inputs = p.package->adc_dual_function_inputs;
  if (p.single_supply && p.package->adc_blocks_single >= 0) p.adc_blocks = unsigned(p.package->adc_blocks_single);
  if (p.single_supply && p.package->adc_dual_function_inputs_single >= 0)
    p.adc_dual_function_inputs = unsigned(p.package->adc_dual_function_inputs_single);
  i = j;
  if (i + 2 > s.size()) throw bad("missing temperature and speed grade (e.g. C8, I7)");
  p.temperature = s[i];
  bool tk = false;
  for (char t : p.device->temperature_grades) tk |= (t == p.temperature);
  if (!tk) throw bad(std::string("temperature grade '") + p.temperature + "' unknown (C, I, A)");
  if (!std::isdigit(static_cast<unsigned char>(s[i + 1]))) throw bad("speed grade must be a digit (6, 7, 8)");
  p.speed = static_cast<unsigned>(s[i + 1] - '0');
  bool sk = false;
  for (unsigned g : p.device->speed_grades) sk |= (g == p.speed);
  if (!sk) throw bad("speed grade " + std::to_string(p.speed) + " unknown");
  p.suffix = s.substr(i + 2);
  if (!p.suffix.empty() && p.suffix != "G" && p.suffix != "ES" && p.suffix != "P" && p.suffix != "GES")
    throw bad("unknown suffix '" + p.suffix + "' (G, ES, P)");
  return p;
}

}  // namespace dt::fpga::max10
