// SPDX-License-Identifier: Apache-2.0
#include "dt/soc/tm4c123/memory/image.hpp"

#include <algorithm>
#include <cctype>
#include <cstdio>
#include <fstream>
#include <iterator>
#include <map>
#include <sstream>

namespace dt::soc::tm4c123::memory {

const char* format_name(ImageFormat f) {
  switch (f) {
    case ImageFormat::Elf: return "elf";
    case ImageFormat::IntelHex: return "ihex";
    case ImageFormat::SRecord: return "srec";
    case ImageFormat::TiTxt: return "titxt";
    case ImageFormat::Binary: return "bin";
    case ImageFormat::TiCoff: return "ti_coff";
    case ImageFormat::Unknown: break;
  }
  return "unknown";
}

uint32_t Image::total_bytes() const {
  uint32_t n = 0;
  for (auto& s : segments) n += static_cast<uint32_t>(s.data.size());
  return n;
}

// ------------------------------------------------------------ SymbolTable --
void SymbolTable::add(Symbol s) { syms_.push_back(std::move(s)); }

void SymbolTable::finalize() {
  by_addr_.clear();
  for (std::size_t i = 0; i < syms_.size(); ++i)
    if ((syms_[i].type == Symbol::Func || syms_[i].type == Symbol::Object) && !syms_[i].name.empty())
      by_addr_.push_back(i);
  std::stable_sort(by_addr_.begin(), by_addr_.end(), [&](std::size_t a, std::size_t b) {
    if (syms_[a].addr != syms_[b].addr) return syms_[a].addr < syms_[b].addr;
    return syms_[a].global > syms_[b].global;  // prefer global names at the same address
  });
}

std::optional<Symbol> SymbolTable::by_name(const std::string& name) const {
  const Symbol* best = nullptr;
  for (auto& s : syms_)
    if (s.name == name && (!best || (s.global && !best->global))) best = &s;
  if (best) return *best;
  return std::nullopt;
}

const Symbol* SymbolTable::containing(uint32_t addr) const {
  auto it = std::upper_bound(by_addr_.begin(), by_addr_.end(), addr,
                             [&](uint32_t a, std::size_t i) { return a < syms_[i].addr; });
  while (it != by_addr_.begin()) {
    --it;
    const Symbol& s = syms_[*it];
    if (s.size == 0 || addr < s.addr + s.size) return &s;
    // sized symbol that does not cover addr: keep looking only at the same address
    if (it == by_addr_.begin() || syms_[*(it - 1)].addr != s.addr) break;
  }
  return nullptr;
}

std::string SymbolTable::describe(uint32_t addr) const {
  char b[32];
  const Symbol* s = containing(addr);
  if (!s) { std::snprintf(b, sizeof b, "0x%08X", addr); return b; }
  if (addr == s->addr) return s->name;
  std::snprintf(b, sizeof b, "+0x%X", addr - s->addr);
  return s->name + b;
}

// -------------------------------------------------------------- detection --
ImageFormat detect_format(const std::vector<uint8_t>& c) {
  if (c.size() >= 4 && c[0] == 0x7F && c[1] == 'E' && c[2] == 'L' && c[3] == 'F') return ImageFormat::Elf;
  // TI COFF: version id 0x00C1/0x00C2 little-endian at offset 0 [A-22]
  if (c.size() >= 22 && (c[0] == 0xC1 || c[0] == 0xC2) && c[1] == 0x00) return ImageFormat::TiCoff;
  std::size_t i = 0;
  while (i < c.size() && (c[i] == ' ' || c[i] == '\t' || c[i] == '\r' || c[i] == '\n')) ++i;
  if (i < c.size()) {
    bool text = true;
    for (std::size_t k = i; k < c.size() && k < i + 4096; ++k)
      if (!(std::isprint(c[k]) || c[k] == '\r' || c[k] == '\n' || c[k] == '\t')) { text = false; break; }
    if (text) {
      if (c[i] == ':') return ImageFormat::IntelHex;
      if (c[i] == 'S' && i + 1 < c.size() && std::isdigit(c[i + 1])) return ImageFormat::SRecord;
      if (c[i] == '@') return ImageFormat::TiTxt;
    }
  }
  return c.empty() ? ImageFormat::Unknown : ImageFormat::Binary;
}

// ---------------------------------------------------------- segment builder --
namespace {

// Collects bytes by address and merges contiguous runs into segments.
class ByteMap {
 public:
  bool put(uint32_t addr, uint8_t v, std::string* err) {
    auto [it, inserted] = m_.emplace(addr, v);
    if (!inserted && it->second != v) {
      char b[96];
      std::snprintf(b, sizeof b, "address 0x%08X is defined twice with different data", addr);
      if (err) *err = b;
      return false;
    }
    return true;
  }
  std::vector<Segment> segments() const {
    std::vector<Segment> out;
    for (auto& [a, v] : m_) {
      if (out.empty() || out.back().addr + out.back().data.size() != a) out.push_back({a, {}, {}});
      out.back().data.push_back(v);
    }
    return out;
  }

 private:
  std::map<uint32_t, uint8_t> m_;
};

int hexval(char ch) {
  if (ch >= '0' && ch <= '9') return ch - '0';
  ch = static_cast<char>(std::toupper(static_cast<unsigned char>(ch)));
  if (ch >= 'A' && ch <= 'F') return ch - 'A' + 10;
  return -1;
}
bool hexbytes(const std::string& s, std::size_t pos, std::size_t n, std::vector<uint8_t>& out) {
  if (pos + 2 * n > s.size()) return false;
  for (std::size_t i = 0; i < n; ++i) {
    const int h = hexval(s[pos + 2 * i]), l = hexval(s[pos + 2 * i + 1]);
    if (h < 0 || l < 0) return false;
    out.push_back(static_cast<uint8_t>(h * 16 + l));
  }
  return true;
}
std::string trim(const std::string& s) {
  std::size_t a = 0, b = s.size();
  while (a < b && std::isspace(static_cast<unsigned char>(s[a]))) ++a;
  while (b > a && std::isspace(static_cast<unsigned char>(s[b - 1]))) --b;
  return s.substr(a, b - a);
}
std::string lineerr(const char* fmt, unsigned line) {
  char b[128];
  std::snprintf(b, sizeof b, fmt, line);
  return b;
}

bool parse_ihex(const std::string& text, Image& img, std::string* err) {
  std::istringstream in(text);
  std::string line;
  unsigned ln = 0;
  uint32_t upper = 0;
  bool eof = false;
  ByteMap bm;
  while (std::getline(in, line)) {
    ++ln;
    line = trim(line);
    if (line.empty()) continue;
    if (eof) break;
    if (line[0] != ':') { if (err) *err = lineerr("ihex line %u: missing ':'", ln); return false; }
    std::vector<uint8_t> r;
    if (!hexbytes(line, 1, (line.size() - 1) / 2, r) || r.size() < 5 || (line.size() - 1) % 2) {
      if (err) *err = lineerr("ihex line %u: bad hex digits", ln);
      return false;
    }
    const unsigned n = r[0];
    if (r.size() != n + 5u) { if (err) *err = lineerr("ihex line %u: length mismatch", ln); return false; }
    uint8_t sum = 0;
    for (auto b : r) sum = static_cast<uint8_t>(sum + b);
    if (sum != 0) { if (err) *err = lineerr("ihex line %u: checksum error", ln); return false; }
    const uint32_t off = (r[1] << 8) | r[2];
    switch (r[3]) {
      case 0x00:
        for (unsigned i = 0; i < n; ++i)
          if (!bm.put(upper + ((off + i) & 0xFFFF) + (((off + i) >> 16) << 16), r[4 + i], err)) return false;
        break;
      case 0x01: eof = true; break;
      case 0x02: upper = ((r[4] << 8) | r[5]) << 4; break;
      case 0x04: upper = ((r[4] << 8) | r[5]) << 16; break;
      case 0x03: img.entry = (((r[4] << 8) | r[5]) << 4) + ((r[6] << 8) | r[7]); break;
      case 0x05: img.entry = (r[4] << 24) | (r[5] << 16) | (r[6] << 8) | r[7]; break;
      default: if (err) *err = lineerr("ihex line %u: unknown record type", ln); return false;
    }
  }
  img.segments = bm.segments();
  return true;
}

bool parse_srec(const std::string& text, Image& img, std::string* err) {
  std::istringstream in(text);
  std::string line;
  unsigned ln = 0;
  ByteMap bm;
  while (std::getline(in, line)) {
    ++ln;
    line = trim(line);
    if (line.empty()) continue;
    if (line.size() < 4 || line[0] != 'S') { if (err) *err = lineerr("srec line %u: bad record", ln); return false; }
    const char t = line[1];
    std::vector<uint8_t> r;
    if (!hexbytes(line, 2, (line.size() - 2) / 2, r) || r.empty() || r[0] + 1u != r.size()) {
      if (err) *err = lineerr("srec line %u: length mismatch", ln);
      return false;
    }
    uint8_t sum = 0;
    for (auto b : r) sum = static_cast<uint8_t>(sum + b);
    if (sum != 0xFF) { if (err) *err = lineerr("srec line %u: checksum error", ln); return false; }
    unsigned alen = 0;
    bool data = false, start = false;
    switch (t) {
      case '0': case '5': case '6': continue;
      case '1': alen = 2; data = true; break;
      case '2': alen = 3; data = true; break;
      case '3': alen = 4; data = true; break;
      case '9': alen = 2; start = true; break;
      case '8': alen = 3; start = true; break;
      case '7': alen = 4; start = true; break;
      default: if (err) *err = lineerr("srec line %u: unknown type", ln); return false;
    }
    if (r.size() < 1 + alen + 1) { if (err) *err = lineerr("srec line %u: too short", ln); return false; }
    uint32_t a = 0;
    for (unsigned i = 0; i < alen; ++i) a = (a << 8) | r[1 + i];
    if (start) { img.entry = a; continue; }
    if (data)
      for (std::size_t i = 1 + alen; i + 1 < r.size(); ++i)
        if (!bm.put(a + static_cast<uint32_t>(i - 1 - alen), r[i], err)) return false;
  }
  img.segments = bm.segments();
  return true;
}

bool parse_titxt(const std::string& text, Image& img, std::string* err) {
  std::istringstream in(text);
  std::string tok;
  uint32_t addr = 0;
  bool have_addr = false;
  ByteMap bm;
  while (in >> tok) {
    if (tok == "q" || tok == "Q") break;
    if (tok[0] == '@') {
      try { addr = static_cast<uint32_t>(std::stoul(tok.substr(1), nullptr, 16)); }
      catch (...) { if (err) *err = "titxt: bad address " + tok; return false; }
      have_addr = true;
      continue;
    }
    std::vector<uint8_t> b;
    if (!have_addr || tok.size() != 2 || !hexbytes(tok, 0, 1, b)) { if (err) *err = "titxt: bad token " + tok; return false; }
    if (!bm.put(addr++, b[0], err)) return false;
  }
  img.segments = bm.segments();
  return true;
}

// ------------------------------------------------------------------- ELF --
uint16_t rd16(const std::vector<uint8_t>& c, std::size_t o) { return static_cast<uint16_t>(c[o] | (c[o + 1] << 8)); }
uint32_t rd32(const std::vector<uint8_t>& c, std::size_t o) {
  return c[o] | (c[o + 1] << 8) | (c[o + 2] << 16) | (static_cast<uint32_t>(c[o + 3]) << 24);
}

bool parse_elf(const std::vector<uint8_t>& c, Image& img, std::string* err) {
  auto fail = [&](const std::string& m) { if (err) *err = "elf: " + m; return false; };
  if (c.size() < 52) return fail("file too short");
  if (c[4] != 1) return fail("only ELF32 is supported (this is ELF64)");
  if (c[5] != 1) return fail("only little-endian ELF is supported");
  if (rd16(c, 18) != 40) return fail("e_machine is not ARM (40); file was built for another CPU");
  if (rd16(c, 16) != 2) return fail("not an executable (ET_EXEC); link the program first");
  img.entry = rd32(c, 24);
  const uint32_t phoff = rd32(c, 28), shoff = rd32(c, 32);
  const uint16_t phentsize = rd16(c, 42), phnum = rd16(c, 44);
  const uint16_t shentsize = rd16(c, 46), shnum = rd16(c, 48), shstrndx = rd16(c, 50);
  if (phnum == 0) return fail("no program headers");
  if (static_cast<uint64_t>(phoff) + static_cast<uint64_t>(phnum) * phentsize > c.size()) return fail("program headers beyond end of file");
  for (unsigned i = 0; i < phnum; ++i) {
    const std::size_t p = phoff + i * phentsize;
    const uint32_t type = rd32(c, p), off = rd32(c, p + 4), paddr = rd32(c, p + 12), filesz = rd32(c, p + 16);
    if (type != 1 /*PT_LOAD*/ || filesz == 0) continue;
    if (static_cast<uint64_t>(off) + filesz > c.size()) return fail("segment data beyond end of file");
    Segment s;
    s.addr = paddr;
    s.data.assign(c.begin() + off, c.begin() + off + filesz);
    s.name = "PT_LOAD" + std::to_string(i);
    img.segments.push_back(std::move(s));
  }
  // Section headers: names for segments (best effort) and the symbol table.
  if (shoff && shnum && static_cast<uint64_t>(shoff) + static_cast<uint64_t>(shnum) * shentsize <= c.size()) {
    auto sh = [&](unsigned i, unsigned field) { return rd32(c, shoff + i * shentsize + field * 4); };
    const uint32_t shstr_off = shstrndx < shnum ? sh(shstrndx, 4) : 0;
    auto cstr = [&](uint32_t base, uint32_t o) {
      std::string s;
      for (std::size_t k = base + o; k < c.size() && c[k]; ++k) s.push_back(static_cast<char>(c[k]));
      return s;
    };
    for (unsigned i = 0; i < shnum; ++i) {
      if (sh(i, 1) != 2 /*SHT_SYMTAB*/) continue;
      const uint32_t off = sh(i, 4), size = sh(i, 5), link = sh(i, 6), ent = sh(i, 9) ? sh(i, 9) : 16;
      if (link >= shnum || static_cast<uint64_t>(off) + size > c.size()) continue;
      const uint32_t stroff = sh(link, 4);
      for (uint32_t o = off + ent; o + 16 <= off + size; o += ent) {  // skip null symbol
        Symbol s;
        s.name = cstr(stroff, rd32(c, o));
        s.addr = rd32(c, o + 4);
        s.size = rd32(c, o + 8);
        const uint8_t info = c[o + 12];
        const unsigned t = info & 0xF, bind = info >> 4;
        s.type = t == 2 ? Symbol::Func : t == 1 ? Symbol::Object : t == 3 ? Symbol::Section
               : t == 4 ? Symbol::File : Symbol::Other;
        if (s.type == Symbol::Func) s.addr &= ~1u;  // Thumb bit
        s.global = bind == 1 || bind == 2;
        if (s.name.empty() || s.name[0] == '$') continue;  // ARM mapping symbols $t/$d/$a
        img.symbols.add(std::move(s));
      }
    }
    // Name segments after the first allocated section they contain (cosmetic).
    for (auto& seg : img.segments)
      for (unsigned i = 0; i < shnum; ++i)
        if ((sh(i, 2) & 2 /*SHF_ALLOC*/) && sh(i, 1) == 1 /*PROGBITS*/ && sh(i, 5) && shstr_off) {
          const uint32_t sa = sh(i, 3);
          if (sa == seg.addr) { seg.name = cstr(shstr_off, sh(i, 0)); break; }
        }
  }
  img.symbols.finalize();
  return true;
}

}  // namespace

bool load_image_from_memory(const std::vector<uint8_t>& c, Image& img, std::string* err, uint32_t bin_base) {
  img.format = detect_format(c);
  const std::string text(c.begin(), c.end());
  switch (img.format) {
    case ImageFormat::Elf: return parse_elf(c, img, err);
    case ImageFormat::IntelHex: return parse_ihex(text, img, err);
    case ImageFormat::SRecord: return parse_srec(text, img, err);
    case ImageFormat::TiTxt: return parse_titxt(text, img, err);
    case ImageFormat::Binary:
      img.segments.push_back({bin_base, c, "bin"});
      return true;
    case ImageFormat::TiCoff:
      if (err) *err = "TI COFF .out is not supported; build with --abi=eabi (ELF, the CCS default for Tiva) "
                      "or convert with armhex/tiobj2bin to .hex/.bin";
      return false;
    case ImageFormat::Unknown: break;
  }
  if (err) *err = "empty or unrecognised file";
  return false;
}

bool load_image(const std::string& path, Image& img, std::string* err, uint32_t bin_base) {
  std::ifstream in(path, std::ios::binary);
  if (!in) { if (err) *err = "cannot open " + path; return false; }
  std::vector<uint8_t> c((std::istreambuf_iterator<char>(in)), {});
  img = Image{};
  img.path = path;
  const bool ok = load_image_from_memory(c, img, err, bin_base);
  if (!ok && err) *err = path + ": " + *err;
  return ok;
}

}  // namespace dt::soc::tm4c123::memory
