// SPDX-License-Identifier: Apache-2.0
// Component manifests (library/**/manifest.yaml) as the simulator sees them.
#pragma once

#include <yaml-cpp/yaml.h>

#include <cstdint>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>

namespace dt::sim {

struct PortInfo {
  std::string name, iface, dir, protocol;
  unsigned count = 0;          // 0 = scalar port
  uint64_t window_size = 0;    // bus targets
};

struct ParamInfo {
  std::string name, type;      // integer | number | boolean | string | array | object
  YAML::Node def, min, max, enumv;
};

struct Manifest {
  std::string name, kind, path;
  std::map<std::string, ParamInfo> params;
  std::map<std::string, PortInfo> ports;
  uint64_t window_size = 0;    // top-level window_size (some manifests have it)
};

class ManifestLibrary {
 public:
  // Scans <root>/**/manifest.yaml.
  void scan(const std::string& root);
  const Manifest* find(const std::string& type) const;
  const std::map<std::string, Manifest>& all() const { return by_name_; }

 private:
  std::map<std::string, Manifest> by_name_;
};

// Reads component params with manifest defaults and type/range/enum checks.
class Params {
 public:
  Params(const std::string& who, const Manifest* m, YAML::Node given);
  bool has(const std::string& k) const;
  bool b(const std::string& k) const;
  int64_t i(const std::string& k) const;
  uint64_t u(const std::string& k) const { return static_cast<uint64_t>(i(k)); }
  double d(const std::string& k) const;
  std::string s(const std::string& k) const;
  YAML::Node node(const std::string& k) const;
  const std::string& who() const { return who_; }

 private:
  YAML::Node get(const std::string& k) const;
  std::string who_;
  const Manifest* m_;
  YAML::Node given_;
};

struct SimError : std::runtime_error {
  using std::runtime_error::runtime_error;
};

}  // namespace dt::sim
