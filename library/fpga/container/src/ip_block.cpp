// SPDX-License-Identifier: Apache-2.0
#include "dt/fpga/container/ip_block.hpp"

#include <stdexcept>

#include "dt/fpga/container/blocks.hpp"

namespace dt::fpga {

namespace {
const std::string* find(const Params& p, const std::string& k) {
  auto it = p.find(k);
  return it == p.end() ? nullptr : &it->second;
}
[[noreturn]] void bad(const std::string& k, const std::string& v, const char* want) {
  throw std::invalid_argument("param '" + k + "': '" + v + "' is not " + want);
}
}  // namespace

uint64_t param_u64(const Params& p, const std::string& k, uint64_t dflt) {
  const std::string* v = find(p, k);
  if (!v) return dflt;
  try {
    size_t pos = 0;
    uint64_t r = std::stoull(*v, &pos, 0);
    if (pos != v->size()) bad(k, *v, "an integer");
    return r;
  } catch (const std::invalid_argument&) {
    bad(k, *v, "an integer");
  } catch (const std::out_of_range&) {
    bad(k, *v, "an integer in range");
  }
}

double param_f64(const Params& p, const std::string& k, double dflt) {
  const std::string* v = find(p, k);
  if (!v) return dflt;
  try {
    size_t pos = 0;
    double r = std::stod(*v, &pos);
    if (pos != v->size()) bad(k, *v, "a number");
    return r;
  } catch (const std::exception&) {
    bad(k, *v, "a number");
  }
}

bool param_bool(const Params& p, const std::string& k, bool dflt) {
  const std::string* v = find(p, k);
  if (!v) return dflt;
  if (*v == "true" || *v == "1") return true;
  if (*v == "false" || *v == "0") return false;
  bad(k, *v, "true|false");
}

std::string param_str(const Params& p, const std::string& k, const std::string& dflt) {
  const std::string* v = find(p, k);
  return v ? *v : dflt;
}

BlockRegistry& BlockRegistry::instance() {
  static BlockRegistry r;
  return r;
}

BlockRegistry::BlockRegistry() { register_builtin_blocks(*this); }

void BlockRegistry::add(const std::string& type, BlockFactory f) { factories_[type] = std::move(f); }

std::unique_ptr<IpBlock> BlockRegistry::create(const std::string& type, const char* inst_name,
                                               const Params& p) const {
  auto it = factories_.find(type);
  if (it == factories_.end()) {
    std::string known;
    for (auto& [k, _] : factories_) known += (known.empty() ? "" : ", ") + k;
    throw std::invalid_argument("fpga_container: unknown block type '" + type + "'; known: " + known);
  }
  return it->second(inst_name, p);
}

std::vector<std::string> BlockRegistry::types() const {
  std::vector<std::string> t;
  for (auto& [k, _] : factories_) t.push_back(k);
  return t;
}

}  // namespace dt::fpga
