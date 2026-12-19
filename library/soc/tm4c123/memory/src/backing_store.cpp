// SPDX-License-Identifier: Apache-2.0
#include "dt/soc/tm4c123/memory/backing_store.hpp"

#include <filesystem>

namespace dt::soc::tm4c123::memory {

bool BackingStore::attach(const std::string& path, bool load_existing) {
  detach();
  namespace fs = std::filesystem;
  std::error_code ec;
  const bool exists = fs::exists(path, ec);
  if (exists && load_existing && fs::file_size(path, ec) == data_.size()) {
    std::ifstream in(path, std::ios::binary);
    in.read(reinterpret_cast<char*>(data_.data()), static_cast<std::streamsize>(data_.size()));
    if (!in) return false;
  } else {
    if (fs::path(path).has_parent_path()) fs::create_directories(fs::path(path).parent_path(), ec);
    std::ofstream out(path, std::ios::binary | std::ios::trunc);
    out.write(reinterpret_cast<const char*>(data_.data()), static_cast<std::streamsize>(data_.size()));
    if (!out) return false;
  }
  file_.open(path, std::ios::binary | std::ios::in | std::ios::out);
  path_ = path;
  return file_.is_open();
}

void BackingStore::detach() {
  if (file_.is_open()) file_.close();
  path_.clear();
}

void BackingStore::write_through(std::size_t off, std::size_t len) {
  if (!file_.is_open() || off >= data_.size()) return;
  if (off + len > data_.size()) len = data_.size() - off;
  file_.seekp(static_cast<std::streamoff>(off));
  file_.write(reinterpret_cast<const char*>(data_.data() + off), static_cast<std::streamsize>(len));
  file_.flush();
}

}  // namespace dt::soc::tm4c123::memory
