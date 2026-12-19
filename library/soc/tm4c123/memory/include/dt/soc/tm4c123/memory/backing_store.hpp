// SPDX-License-Identifier: Apache-2.0
// A byte array that can be mirrored to a file on disk (write-through).
// Used for the flash array and the EEPROM so that what firmware programs at
// run time is still there at the next power-on (architecture doc section 6,
// "Kalıcılık").
#pragma once

#include <cstddef>
#include <cstdint>
#include <fstream>
#include <string>
#include <vector>

namespace dt::soc::tm4c123::memory {

class BackingStore {
 public:
  BackingStore(std::size_t size, uint8_t fill) : data_(size, fill) {}

  std::vector<uint8_t>& bytes() { return data_; }
  const std::vector<uint8_t>& bytes() const { return data_; }
  std::size_t size() const { return data_.size(); }

  // Attach to a file. If the file exists and has exactly size() bytes and
  // load_existing is true, its content replaces the array. Otherwise the file
  // is (re)created from the current array. Returns false on I/O error.
  bool attach(const std::string& path, bool load_existing);
  void detach();
  bool attached() const { return file_.is_open(); }
  const std::string& path() const { return path_; }

  // Write bytes [off, off+len) to the file (no-op when not attached).
  void write_through(std::size_t off, std::size_t len);
  void write_all() { write_through(0, data_.size()); }

 private:
  std::vector<uint8_t> data_;
  std::fstream file_;
  std::string path_;
};

}  // namespace dt::soc::tm4c123::memory
