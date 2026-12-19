// SPDX-License-Identifier: Apache-2.0
#include "dt/sim/manifest.hpp"

#include <filesystem>
#include <sstream>

namespace fs = std::filesystem;

namespace dt::sim {

static std::string str(const YAML::Node& n, const char* k) {
  return n[k] && n[k].IsScalar() ? n[k].as<std::string>() : std::string();
}

void ManifestLibrary::scan(const std::string& root) {
  for (auto it = fs::recursive_directory_iterator(root, fs::directory_options::skip_permission_denied);
       it != fs::recursive_directory_iterator(); ++it) {
    if (it->is_directory() && it->path().filename().string().rfind('.', 0) == 0) {
      it.disable_recursion_pending();
      continue;
    }
    if (!it->is_regular_file() || it->path().filename() != "manifest.yaml") continue;
    YAML::Node y;
    try {
      y = YAML::LoadFile(it->path().string());
    } catch (const std::exception& e) {
      throw SimError("manifest " + it->path().string() + ": " + e.what());
    }
    Manifest m;
    m.name = str(y, "name");
    m.kind = str(y, "kind");
    m.path = it->path().string();
    if (m.name.empty()) continue;
    if (y["window_size"]) m.window_size = y["window_size"].as<uint64_t>();
    if (y["params"] && y["params"].IsMap())
      for (auto p : y["params"]) {
        ParamInfo pi;
        pi.name = p.first.as<std::string>();
        pi.type = str(p.second, "type");
        pi.def = p.second["default"];
        pi.min = p.second["min"];
        pi.max = p.second["max"];
        pi.enumv = p.second["enum"];
        m.params[pi.name] = pi;
      }
    if (y["ports"] && y["ports"].IsMap())
      for (auto p : y["ports"]) {
        PortInfo po;
        po.name = p.first.as<std::string>();
        po.iface = str(p.second, "iface");
        po.dir = str(p.second, "dir");
        po.protocol = str(p.second, "protocol");
        if (p.second["count"]) po.count = p.second["count"].as<unsigned>();
        if (p.second["window_size"]) po.window_size = p.second["window_size"].as<uint64_t>();
        m.ports[po.name] = po;
      }
    if (by_name_.count(m.name))
      throw SimError("two manifests named '" + m.name + "': " + by_name_[m.name].path + " and " + m.path);
    by_name_[m.name] = m;
  }
}

const Manifest* ManifestLibrary::find(const std::string& type) const {
  auto it = by_name_.find(type);
  return it == by_name_.end() ? nullptr : &it->second;
}

Params::Params(const std::string& who, const Manifest* m, YAML::Node given)
    : who_(who), m_(m), given_(given) {
  if (given_ && !given_.IsMap() && !given_.IsNull())
    throw SimError(who_ + ".params: must be a map");
  if (given_ && given_.IsMap())
    for (auto kv : given_) {
      const std::string k = kv.first.as<std::string>();
      if (m_ && !m_->params.count(k)) {
        std::ostringstream os;
        os << who_ << ".params." << k << ": unknown parameter for type '" << m_->name << "' (known:";
        for (auto& p : m_->params) os << ' ' << p.first;
        os << ')';
        throw SimError(os.str());
      }
    }
}

YAML::Node Params::get(const std::string& k) const {
  if (given_ && given_.IsMap() && given_[k]) return given_[k];
  if (m_) {
    auto it = m_->params.find(k);
    if (it != m_->params.end()) return it->second.def;
  }
  return YAML::Node();
}

bool Params::has(const std::string& k) const {
  YAML::Node n = get(k);
  return n && !n.IsNull();
}

YAML::Node Params::node(const std::string& k) const { return get(k); }

template <typename T>
static T conv(const std::string& who, const std::string& k, const YAML::Node& n) {
  try {
    return n.as<T>();
  } catch (const std::exception&) {
    throw SimError(who + ".params." + k + ": bad value '" + (n.IsScalar() ? n.Scalar() : std::string("?")) + "'");
  }
}

bool Params::b(const std::string& k) const {
  YAML::Node n = get(k);
  return n && !n.IsNull() ? conv<bool>(who_, k, n) : false;
}
int64_t Params::i(const std::string& k) const {
  YAML::Node n = get(k);
  if (!n || n.IsNull()) return 0;
  const int64_t v = conv<int64_t>(who_, k, n);
  if (m_) {
    auto it = m_->params.find(k);
    if (it != m_->params.end()) {
      if (it->second.min && v < it->second.min.as<double>())
        throw SimError(who_ + ".params." + k + ": " + std::to_string(v) + " below min " + it->second.min.Scalar());
      if (it->second.max && v > it->second.max.as<double>())
        throw SimError(who_ + ".params." + k + ": " + std::to_string(v) + " above max " + it->second.max.Scalar());
    }
  }
  return v;
}
double Params::d(const std::string& k) const {
  YAML::Node n = get(k);
  if (!n || n.IsNull()) return 0.0;
  const double v = conv<double>(who_, k, n);
  if (m_) {
    auto it = m_->params.find(k);
    if (it != m_->params.end()) {
      if (it->second.min && v < it->second.min.as<double>())
        throw SimError(who_ + ".params." + k + ": " + n.Scalar() + " below min " + it->second.min.Scalar());
      if (it->second.max && v > it->second.max.as<double>())
        throw SimError(who_ + ".params." + k + ": " + n.Scalar() + " above max " + it->second.max.Scalar());
    }
  }
  return v;
}
std::string Params::s(const std::string& k) const {
  YAML::Node n = get(k);
  if (!n || n.IsNull()) return std::string();
  const std::string v = conv<std::string>(who_, k, n);
  if (m_) {
    auto it = m_->params.find(k);
    if (it != m_->params.end() && it->second.enumv && it->second.enumv.IsSequence()) {
      bool ok = false;
      for (auto e : it->second.enumv) ok |= e.as<std::string>() == v;
      if (!ok) throw SimError(who_ + ".params." + k + ": '" + v + "' not in enum");
    }
  }
  return v;
}

}  // namespace dt::sim
