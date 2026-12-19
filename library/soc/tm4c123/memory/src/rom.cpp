// SPDX-License-Identifier: Apache-2.0
#include "dt/soc/tm4c123/memory/rom.hpp"

#include <cstring>
#include <fstream>
#include <iterator>

#include "dt/soc/tm4c123/memory/flash.hpp"  // hex32
#include "dt/soc/tm4c123/memory/memory_map.hpp"

namespace dt::soc::tm4c123::memory {

const char* Rom::table_name(unsigned t) {
  // Index -> name from TivaWare rom.h (ROM_xxxTABLE = ROM_APITABLE[index]) [TIH]
  switch (t) {
    case 1: return "ROM_UARTTABLE"; case 2: return "ROM_SSITABLE"; case 3: return "ROM_I2CTABLE";
    case 4: return "ROM_GPIOTABLE"; case 5: return "ROM_ADCTABLE"; case 6: return "ROM_COMPARATORTABLE";
    case 7: return "ROM_FLASHTABLE"; case 8: return "ROM_PWMTABLE"; case 9: return "ROM_QEITABLE";
    case 10: return "ROM_SYSTICKTABLE"; case 11: return "ROM_TIMERTABLE"; case 12: return "ROM_WATCHDOGTABLE";
    case 13: return "ROM_SYSCTLTABLE"; case 14: return "ROM_INTERRUPTTABLE"; case 16: return "ROM_USBTABLE";
    case 17: return "ROM_UDMATABLE"; case 18: return "ROM_CANTABLE"; case 19: return "ROM_HIBERNATETABLE";
    case 20: return "ROM_MPUTABLE"; case 21: return "ROM_SOFTWARETABLE"; case 23: return "ROM_EPITABLE";
    case 24: return "ROM_EEPROMTABLE"; case 26: return "ROM_FPUTABLE"; case 29: return "ROM_SMBUSTABLE";
    case 30: return "ROM_SYSEXCTABLE"; case 34: return "ROM_ONEWIRETABLE"; case 38: return "ROM_SPIFLASHTABLE";
    case 41: return "ROM_LCDTABLE"; case 42: return "ROM_EMACTABLE"; case 43: return "ROM_AESTABLE";
    case 44: return "ROM_CRCTABLE"; case 45: return "ROM_DESTABLE"; case 46: return "ROM_SHAMD5TABLE";
    default: return "ROM_TABLE?";
  }
}

static void put32(std::vector<uint8_t>& b, uint32_t off, uint32_t v) {
  for (int i = 0; i < 4; ++i) b[off + i] = static_cast<uint8_t>(v >> (8 * i));
}

void Rom::set_trap() {
  mode_ = RomMode::Trap;
  const uint32_t stubs = stub_area();
  const uint32_t total = stubs + kTables * kEntriesPerTable * 2;
  bytes_.assign(total, 0);
  // Vector table seen through the boot alias (only used if the ROM boot loader
  // would run): SP = top of SRAM, reset -> boot stub (Thumb). [A-19]
  put32(bytes_, 0, kSramBase + kSramSize);
  put32(bytes_, 4, kRomBase + kBootStub + 1);
  bytes_[kBootStub] = kTrapInsn & 0xFF;
  bytes_[kBootStub + 1] = kTrapInsn >> 8;
  // ROM_APITABLE at +0x10. Entry 0 = ROM_VERSION: 0 (unknown; A-20).
  const uint32_t api = kRomApiTable - kRomBase;
  put32(bytes_, api, 0);
  for (unsigned t = 1; t < kTables; ++t) {
    const uint32_t tbl = kTableArea + t * kEntriesPerTable * 4;
    put32(bytes_, api + 4 * t, kRomBase + tbl);
    for (unsigned i = 0; i < kEntriesPerTable; ++i) {
      const uint32_t s = stubs + (t * kEntriesPerTable + i) * 2;
      put32(bytes_, tbl + 4 * i, kRomBase + s + 1);  // Thumb bit
      bytes_[s] = kTrapInsn & 0xFF;
      bytes_[s + 1] = kTrapInsn >> 8;
    }
  }
  reported_.assign(kTables * kEntriesPerTable + 1, 0);
}

bool Rom::set_image(const std::string& path, std::string* err) {
  std::ifstream in(path, std::ios::binary);
  if (!in) { if (err) *err = "ROM image not found: " + path; return false; }
  bytes_.assign(std::istreambuf_iterator<char>(in), {});
  if (bytes_.empty()) { if (err) *err = "ROM image is empty: " + path; return false; }
  mode_ = RomMode::Image;
  reported_.clear();
  return true;
}

std::optional<Rom::StubInfo> Rom::decode_stub(uint32_t off) const {
  if (mode_ != RomMode::Trap) return std::nullopt;
  off &= ~1u;
  if (off == kBootStub) return StubInfo{0, 0, "ROM boot loader", true};
  const uint32_t s = stub_area();
  if (off < s || off >= s + kTables * kEntriesPerTable * 2) return std::nullopt;
  const unsigned n = (off - s) / 2;
  const unsigned t = n / kEntriesPerTable;
  return StubInfo{t, n % kEntriesPerTable, table_name(t), false};
}

Status Rom::read(uint32_t off, uint8_t* dst, unsigned len, double now_s, bool debug) {
  if (mode_ == RomMode::None || off + len > bytes_.size()) return Status::AddressError;
  std::memcpy(dst, bytes_.data() + off, len);
  if (!debug && mode_ == RomMode::Trap && len <= 4) {
    if (auto st = decode_stub(off)) {
      const unsigned key = st->boot_loader ? kTables * kEntriesPerTable : st->table * kEntriesPerTable + st->index;
      const bool first = !reported_[key];
      reported_[key] = 1;
      if (st->boot_loader)
        pub_.emit(now_s, "rom_bootloader_not_emulated", {{"addr", hex32(kRomBase + off)}},
                  first ? dt::obs::Level::Error : dt::obs::Level::Debug);
      else
        pub_.emit(now_s, "rom_api_call",
                  {{"table", st->table_name}, {"table_index", std::to_string(st->table)},
                   {"function_index", std::to_string(st->index)}, {"addr", hex32(kRomBase + off)},
                   {"emulated", "0"}},
                  first ? dt::obs::Level::Warn : dt::obs::Level::Debug);
    }
  }
  return Status::Ok;
}

Status Rom::write(uint32_t off, double now_s) {
  pub_.emit(now_s, "rom_write_refused", {{"addr", hex32(kRomBase + off)}}, dt::obs::Level::Warn);
  return mode_ == RomMode::None ? Status::AddressError : Status::CommandError;
}

}  // namespace dt::soc::tm4c123::memory
