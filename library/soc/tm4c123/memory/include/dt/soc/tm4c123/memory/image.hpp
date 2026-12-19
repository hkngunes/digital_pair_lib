// SPDX-License-Identifier: Apache-2.0
// Firmware image loader: reads the files a TM4C123 toolchain produces, without
// changing them, and gives back memory segments + symbols.
//
// Formats (auto-detected from the content, not from the extension):
//   elf   ELF32 little-endian ARM: CCS/TI-ARM ".out" (EABI), GCC ".elf"/".axf",
//         Keil ".axf". PT_LOAD segments are placed at their LOAD address
//         (p_paddr), so .data initialisers land in flash exactly as a flash
//         programmer would put them. .symtab is kept for observability.
//   ihex  Intel HEX (records 00,01,02,03,04,05), checksums verified.
//   srec  Motorola S-record (S1/S2/S3 data, S7/S8/S9 start).
//   titxt TI-TXT ("@ADDR" lines, hex bytes, "q").
//   bin   raw binary, placed at a base address (default 0x00000000).
// TI COFF ".out" (old TIABI) is detected and reported as unsupported.
#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace dt::soc::tm4c123::memory {

enum class ImageFormat { Unknown, Elf, IntelHex, SRecord, TiTxt, Binary, TiCoff };
const char* format_name(ImageFormat f);

struct Segment {
  uint32_t addr = 0;
  std::vector<uint8_t> data;
  std::string name;  // section/segment name if known
};

struct Symbol {
  std::string name;
  uint32_t addr = 0;   // Thumb bit cleared for functions
  uint32_t size = 0;
  enum Type { Other, Func, Object, Section, File } type = Other;
  bool global = false;
};

class SymbolTable {
 public:
  void add(Symbol s);
  void finalize();  // sort for lookups
  const std::vector<Symbol>& all() const { return syms_; }
  std::optional<Symbol> by_name(const std::string& name) const;
  // Function/object containing addr (or the closest preceding one when size is 0).
  // Returns e.g. "main+0x1a" in describe().
  const Symbol* containing(uint32_t addr) const;
  std::string describe(uint32_t addr) const;
  bool empty() const { return syms_.empty(); }

 private:
  std::vector<Symbol> syms_;      // all symbols, file order
  std::vector<std::size_t> by_addr_;  // indices of Func/Object, sorted by address
};

struct Image {
  ImageFormat format = ImageFormat::Unknown;
  std::string path;
  std::vector<Segment> segments;
  std::optional<uint32_t> entry;  // ELF e_entry / start record
  SymbolTable symbols;
  uint32_t total_bytes() const;
};

ImageFormat detect_format(const std::vector<uint8_t>& content);
// Load a file. bin_base is used for raw binaries. Returns false and sets err.
bool load_image(const std::string& path, Image& out, std::string* err, uint32_t bin_base = 0);
bool load_image_from_memory(const std::vector<uint8_t>& content, Image& out, std::string* err,
                            uint32_t bin_base = 0);

}  // namespace dt::soc::tm4c123::memory
