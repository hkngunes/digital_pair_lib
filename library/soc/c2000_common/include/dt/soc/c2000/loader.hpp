// SPDX-License-Identifier: Apache-2.0
// Program image loader for C28x devices, shared by every C2000 device model: TI ELF
// (.out, EABI), TI COFF (.out, COFF ABI), Intel HEX / Motorola S-record / TI-TXT
// (hex2000 output) and raw .bin.
//
// C28x memory is 16-bit word addressed. All addresses in an Image are WORD
// addresses and every chunk holds 16-bit words.
//  - ELF : load address = p_paddr of PT_LOAD segments (word address), data = p_filesz
//          octets, little-endian words. Section headers are used only for symbols.
//  - COFF: TI COFF2 (version id 0x00C2, target id 0x009D). Section load address =
//          s_paddr (words), size in words, raw data little-endian words. Sections with
//          BSS/DSECT/NOLOAD/COPY flags are not loaded.
//  - HEX : address unit and byte order of hex2000 output depend on its options
//          (--romwidth/--memwidth/--order); `HexOptions` chooses, `Auto` guesses from
//          the image (see detect rules in loader.cpp and README).
#pragma once

#include <cstdint>
#include <map>
#include <string>
#include <vector>

namespace dt::soc::c2000 {

struct Chunk {
  uint32_t addr = 0;              // word address
  std::vector<uint16_t> words;
  std::string name;               // section name if known
};

struct Symbol {
  std::string name;
  uint32_t addr = 0;              // word address
  uint32_t size = 0;              // words (0 = unknown)
  bool is_func = false;
};

enum class ImageFormat { Unknown, Elf, Coff, IntelHex, SRecord, TiTxt, Binary };

struct Image {
  ImageFormat format = ImageFormat::Unknown;
  std::vector<Chunk> chunks;
  std::vector<Symbol> symbols;
  uint32_t entry = 0;             // e_entry / COFF entry (word address)
  bool has_entry = false;
  std::string note;               // decisions taken (hex addressing, byte order...)

  // name -> symbol, address -> function name (for traces)
  const Symbol* find(const std::string& name) const;
  std::string symbolize(uint32_t addr) const;
  uint32_t lowest() const;
  uint32_t highest() const;   // exclusive
};

struct HexOptions {
  enum class Addr { Auto, Word, Byte } addressing = Addr::Auto;
  enum class Order { Auto, LsFirst, MsFirst } order = Order::Auto;
  uint32_t bin_load_addr = 0x080000;   // raw .bin: word address of the first word
};

ImageFormat detect_format(const std::vector<uint8_t>& data);
const char* format_name(ImageFormat f);
// Returns false and sets err on failure.
bool load_image(const std::vector<uint8_t>& data, Image& out, std::string& err, const HexOptions& hex = {});
bool load_image_file(const std::string& path, Image& out, std::string& err, const HexOptions& hex = {});

// Writers (used by tests and tools): little-endian TI ELF executable and Intel HEX.
std::vector<uint8_t> write_elf(const Image& img);
std::string write_intel_hex(const Image& img, bool byte_addresses, bool ms_first);

}  // namespace dt::soc::c2000
