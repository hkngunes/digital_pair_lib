// SPDX-License-Identifier: Apache-2.0
#include "dt/soc/c2000/loader.hpp"

#include <algorithm>
#include <cctype>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <iterator>
#include <sstream>

namespace dt::soc::c2000 {

namespace {

uint16_t rd16(const std::vector<uint8_t>& d, size_t o) { return o + 2 <= d.size() ? uint16_t(d[o] | (d[o + 1] << 8)) : 0; }
uint32_t rd32(const std::vector<uint8_t>& d, size_t o) {
  return o + 4 <= d.size() ? uint32_t(d[o] | (d[o + 1] << 8) | (d[o + 2] << 16) | (uint32_t(d[o + 3]) << 24)) : 0;
}
std::string cstr(const std::vector<uint8_t>& d, size_t o) {
  std::string s;
  while (o < d.size() && d[o]) s += char(d[o++]);
  return s;
}

constexpr uint16_t EM_TI_C2000 = 141;

// ---------------------------------------------------------------- ELF
bool load_elf(const std::vector<uint8_t>& d, Image& img, std::string& err) {
  if (d.size() < 52 || d[4] != 1 || d[5] != 1) { err = "only 32-bit little-endian ELF is supported"; return false; }
  const uint16_t type = rd16(d, 16), machine = rd16(d, 18);
  if (machine != EM_TI_C2000) { err = "ELF machine is " + std::to_string(machine) + ", expected 141 (TI C2000)"; return false; }
  if (type != 2) { err = "ELF file is not an executable (e_type=" + std::to_string(type) + "); link it first"; return false; }
  img.entry = rd32(d, 24);
  img.has_entry = true;
  const uint32_t phoff = rd32(d, 28), shoff = rd32(d, 32);
  const uint16_t phentsize = rd16(d, 42), phnum = rd16(d, 44), shentsize = rd16(d, 46), shnum = rd16(d, 48),
                 shstrndx = rd16(d, 50);
  // Program headers: PT_LOAD at p_paddr (load address, words), p_filesz octets.
  for (unsigned i = 0; i < phnum; ++i) {
    const size_t o = phoff + size_t(i) * phentsize;
    if (o + 32 > d.size()) { err = "truncated ELF (program headers)"; return false; }
    if (rd32(d, o) != 1) continue;   // PT_LOAD
    const uint32_t off = rd32(d, o + 4), paddr = rd32(d, o + 12), filesz = rd32(d, o + 16);
    if (!filesz) continue;
    if (size_t(off) + filesz > d.size()) { err = "ELF segment outside the file"; return false; }
    Chunk c;
    c.addr = paddr;
    c.words.resize((filesz + 1) / 2);
    for (uint32_t k = 0; k < filesz; ++k) c.words[k / 2] |= uint16_t(d[off + k] << (8 * (k & 1)));
    img.chunks.push_back(std::move(c));
  }
  // Section names for chunks + symbol table
  if (shoff && shnum && shentsize >= 40 && shoff + size_t(shnum) * shentsize <= d.size()) {
    auto sh = [&](unsigned i, unsigned field) { return rd32(d, shoff + size_t(i) * shentsize + field * 4); };
    const uint32_t shstr_off = shstrndx < shnum ? sh(shstrndx, 4) : 0;
    for (unsigned i = 0; i < shnum; ++i) {
      const uint32_t stype = sh(i, 1), flags = sh(i, 2), addr = sh(i, 3);
      const std::string nm = cstr(d, shstr_off + sh(i, 0));
      if (stype == 1 && (flags & 2))   // PROGBITS + ALLOC: label chunks that start at the same address
        for (auto& c : img.chunks)
          if (c.addr == addr && c.name.empty()) c.name = nm;
      if (stype == 2) {   // SYMTAB
        const uint32_t off = sh(i, 4), size = sh(i, 5), link = sh(i, 6), entsz = sh(i, 9) ? sh(i, 9) : 16;
        const uint32_t stroff = link < shnum ? sh(link, 4) : 0;
        for (uint32_t k = 0; k + entsz <= size; k += entsz) {
          const size_t so = off + k;
          if (so + 16 > d.size()) break;
          const uint32_t name = rd32(d, so), value = rd32(d, so + 4), ssize = rd32(d, so + 8);
          const uint8_t info = d[so + 12];
          const uint16_t shndx = rd16(d, so + 14);
          const unsigned st = info & 15;
          if (!name || (st != 1 && st != 2 && st != 0) || shndx == 0 || shndx >= 0xFF00) continue;
          Symbol s;
          s.name = cstr(d, stroff + name);
          if (s.name.empty() || s.name[0] == '$') continue;
          s.addr = value;
          s.size = ssize / 2;
          s.is_func = st == 2;
          img.symbols.push_back(std::move(s));
        }
      }
    }
  }
  return true;
}

// ---------------------------------------------------------------- COFF
bool load_coff(const std::vector<uint8_t>& d, Image& img, std::string& err) {
  if (d.size() < 22) { err = "COFF file too short"; return false; }
  const uint16_t nsec = rd16(d, 2), opt = rd16(d, 16), target = rd16(d, 20);
  const uint32_t symptr = rd32(d, 8), nsyms = rd32(d, 12);
  if (target != 0x009D) { err = "COFF target id is not C28x (0x009D)"; return false; }
  if (opt >= 28) {   // optional header: entry at offset 16
    img.entry = rd32(d, 22 + 16);
    img.has_entry = true;
  }
  const size_t strtab = size_t(symptr) + size_t(nsyms) * 18;
  auto name_at = [&](size_t o) {
    if (rd32(d, o) == 0) return cstr(d, strtab + rd32(d, o + 4));
    std::string s;
    for (int i = 0; i < 8 && d[o + i]; ++i) s += char(d[o + i]);
    return s;
  };
  const size_t shbase = 22 + opt;
  for (unsigned i = 0; i < nsec; ++i) {
    const size_t o = shbase + size_t(i) * 48;
    if (o + 48 > d.size()) { err = "COFF section header outside the file"; return false; }
    const std::string nm = name_at(o);
    const uint32_t paddr = rd32(d, o + 8), size = rd32(d, o + 16), scnptr = rd32(d, o + 20), flags = rd32(d, o + 40);
    // STYP_DSECT 0x01, NOLOAD 0x02, COPY 0x10, BSS 0x80
    if (!size || !scnptr || (flags & (0x01 | 0x02 | 0x10 | 0x80))) continue;
    if (!(flags & (0x20 | 0x40))) continue;   // TEXT or DATA
    if (scnptr + size_t(size) * 2 > d.size()) { err = "COFF section " + nm + " outside the file"; return false; }
    Chunk c;
    c.addr = paddr;
    c.name = nm;
    c.words.resize(size);
    for (uint32_t k = 0; k < size; ++k) c.words[k] = rd16(d, scnptr + size_t(k) * 2);
    img.chunks.push_back(std::move(c));
  }
  for (uint32_t k = 0; k < nsyms; ++k) {
    const size_t o = size_t(symptr) + size_t(k) * 18;
    if (o + 18 > d.size()) break;
    const int16_t scn = int16_t(rd16(d, o + 12));
    const uint8_t sclass = d[o + 16], naux = d[o + 17];
    if (scn > 0 && (sclass == 2 || sclass == 3)) {   // C_EXT / C_STAT
      Symbol s;
      s.name = name_at(o);
      if (!s.name.empty() && s.name[0] == '_') s.name.erase(0, 1);   // COFF ABI prefixes C names
      s.addr = rd32(d, o + 8);
      s.is_func = (rd16(d, o + 14) & 0x30) == 0x20;
      if (!s.name.empty() && s.name[0] != '.' && s.name[0] != '$') img.symbols.push_back(std::move(s));
    }
    k += naux;
  }
  return true;
}

// ---------------------------------------------------------------- hex formats
struct ByteRec { uint32_t addr; std::vector<uint8_t> bytes; };

bool parse_intel(const std::string& t, std::vector<ByteRec>& recs, uint32_t& entry, bool& has_entry, std::string& err) {
  std::istringstream in(t);
  std::string line;
  uint32_t base = 0;
  unsigned lineno = 0;
  while (std::getline(in, line)) {
    ++lineno;
    while (!line.empty() && std::isspace(uint8_t(line.back()))) line.pop_back();
    if (line.empty()) continue;
    if (line[0] != ':') { err = "line " + std::to_string(lineno) + ": not an Intel HEX record"; return false; }
    std::vector<uint8_t> b;
    for (size_t i = 1; i + 1 < line.size(); i += 2) b.push_back(uint8_t(std::stoul(line.substr(i, 2), nullptr, 16)));
    if (b.size() < 5 || b.size() != size_t(b[0]) + 5u) { err = "line " + std::to_string(lineno) + ": bad record length"; return false; }
    uint8_t sum = 0;
    for (uint8_t x : b) sum = uint8_t(sum + x);
    if (sum) { err = "line " + std::to_string(lineno) + ": checksum error"; return false; }
    const uint32_t a = (uint32_t(b[1]) << 8) | b[2];
    switch (b[3]) {
      case 0: recs.push_back({base + a, std::vector<uint8_t>(b.begin() + 4, b.end() - 1)}); break;
      case 1: return true;
      case 2: base = ((uint32_t(b[4]) << 8) | b[5]) << 4; break;
      case 4: base = ((uint32_t(b[4]) << 8) | b[5]) << 16; break;
      case 3: case 5:
        entry = (uint32_t(b[4]) << 24) | (uint32_t(b[5]) << 16) | (uint32_t(b[6]) << 8) | b[7];
        has_entry = true;
        break;
      default: break;
    }
  }
  return true;
}

bool parse_srec(const std::string& t, std::vector<ByteRec>& recs, uint32_t& entry, bool& has_entry, std::string& err) {
  std::istringstream in(t);
  std::string line;
  unsigned lineno = 0;
  while (std::getline(in, line)) {
    ++lineno;
    while (!line.empty() && std::isspace(uint8_t(line.back()))) line.pop_back();
    if (line.size() < 4) continue;
    if (line[0] != 'S') { err = "line " + std::to_string(lineno) + ": not an S-record"; return false; }
    const char ty = line[1];
    std::vector<uint8_t> b;
    for (size_t i = 2; i + 1 < line.size(); i += 2) b.push_back(uint8_t(std::stoul(line.substr(i, 2), nullptr, 16)));
    if (b.empty() || b.size() != size_t(b[0]) + 1u) { err = "line " + std::to_string(lineno) + ": bad S-record length"; return false; }
    const unsigned alen = (ty == '1' || ty == '9') ? 2 : (ty == '2' || ty == '8') ? 3 : (ty == '3' || ty == '7') ? 4 : 0;
    if (!alen) continue;
    uint32_t a = 0;
    for (unsigned i = 0; i < alen; ++i) a = (a << 8) | b[1 + i];
    if (ty >= '1' && ty <= '3') recs.push_back({a, std::vector<uint8_t>(b.begin() + 1 + alen, b.end() - 1)});
    else { entry = a; has_entry = true; }
  }
  return true;
}

bool parse_titxt(const std::string& t, std::vector<ByteRec>& recs, std::string& err) {
  std::istringstream in(t);
  std::string tok;
  uint32_t addr = 0;
  bool have = false;
  while (in >> tok) {
    if (tok == "q" || tok == "Q") break;
    if (tok[0] == '@') { addr = uint32_t(std::stoul(tok.substr(1), nullptr, 16)); recs.push_back({addr, {}}); have = true; continue; }
    if (!have) { err = "TI-TXT data before an @address line"; return false; }
    recs.back().bytes.push_back(uint8_t(std::stoul(tok, nullptr, 16)));
  }
  return true;
}

// Turn byte records into word chunks with the chosen addressing and byte order.
void bytes_to_words(const std::vector<ByteRec>& recs, bool byte_addr, bool ms_first, Image& img) {
  std::map<uint32_t, uint16_t> words;   // word address -> value
  std::map<uint32_t, uint8_t> have;     // which halves were written
  for (const auto& r : recs) {
    for (size_t i = 0; i < r.bytes.size(); ++i) {
      const uint64_t byte_index = byte_addr ? uint64_t(r.addr) + i : uint64_t(r.addr) * 2 + i;
      const uint32_t wa = uint32_t(byte_index / 2);
      const unsigned lane = unsigned(byte_index & 1);
      const unsigned shift = ms_first ? (lane ? 0 : 8) : (lane ? 8 : 0);
      words[wa] = uint16_t((words[wa] & ~(0xFF << shift)) | (r.bytes[i] << shift));
      have[wa] |= uint8_t(1 << lane);
    }
  }
  Chunk cur;
  bool open = false;
  for (auto& [a, v] : words) {
    if (!open || a != cur.addr + cur.words.size()) {
      if (open) img.chunks.push_back(std::move(cur));
      cur = Chunk{};
      cur.addr = a;
      open = true;
    }
    cur.words.push_back(v);
  }
  if (open) img.chunks.push_back(std::move(cur));
}

bool looks_like_codestart(uint16_t w) { return (w & 0xFFC0) == 0x0040; }   // LB #22bit (opcode 0000 0000 01..)

bool finish_hex(const std::vector<ByteRec>& recs, Image& img, const HexOptions& o, std::string& err) {
  if (recs.empty()) { err = "no data records"; return false; }
  // Address unit: CPU1 flash (F2837xD, F2838x) is words 0x080000..0x0BFFFF = bytes 0x100000..0x17FFFF.
  bool byte_addr = false;
  if (o.addressing == HexOptions::Addr::Byte) byte_addr = true;
  else if (o.addressing == HexOptions::Addr::Auto) {
    uint32_t lo = ~0u, hi = 0;
    for (const auto& r : recs) { lo = std::min(lo, r.addr); hi = std::max<uint32_t>(hi, r.addr + uint32_t(r.bytes.size())); }
    byte_addr = lo >= 0x100000 && hi <= 0x180000;
  }
  bool ms = false;
  if (o.order == HexOptions::Order::MsFirst) ms = true;
  else if (o.order == HexOptions::Order::Auto) {
    // Look at the flash entry (BEGIN, word 0x080000): TI's codestart is "LB _c_int00".
    Image a, b;
    bytes_to_words(recs, byte_addr, false, a);
    bytes_to_words(recs, byte_addr, true, b);
    auto word_at = [](const Image& im, uint32_t addr, bool& found) -> uint16_t {
      for (const auto& c : im.chunks)
        if (addr >= c.addr && addr < c.addr + c.words.size()) { found = true; return c.words[addr - c.addr]; }
      found = false;
      return 0;
    };
    bool fa = false, fb = false;
    const uint16_t wa = word_at(a, 0x080000, fa), wb = word_at(b, 0x080000, fb);
    if (fa && !looks_like_codestart(wa) && fb && looks_like_codestart(wb)) ms = true;
  }
  bytes_to_words(recs, byte_addr, ms, img);
  img.note = std::string("hex: ") + (byte_addr ? "byte" : "word") + " addresses, " + (ms ? "MS" : "LS") + " byte first";
  return true;
}

}  // namespace

const Symbol* Image::find(const std::string& name) const {
  for (const auto& s : symbols)
    if (s.name == name) return &s;
  return nullptr;
}

std::string Image::symbolize(uint32_t addr) const {
  const Symbol* best = nullptr;
  for (const auto& s : symbols) {
    if (!s.is_func || s.addr > addr) continue;
    if (s.size && addr >= s.addr + s.size) continue;
    if (!best || s.addr > best->addr) best = &s;
  }
  if (!best) return {};
  if (best->addr == addr) return best->name;
  char b[16];
  std::snprintf(b, sizeof b, "+0x%x", addr - best->addr);
  return best->name + b;
}

uint32_t Image::lowest() const {
  uint32_t lo = ~0u;
  for (const auto& c : chunks) lo = std::min(lo, c.addr);
  return lo;
}
uint32_t Image::highest() const {
  uint32_t hi = 0;
  for (const auto& c : chunks) hi = std::max<uint32_t>(hi, c.addr + uint32_t(c.words.size()));
  return hi;
}

ImageFormat detect_format(const std::vector<uint8_t>& d) {
  if (d.size() >= 4 && d[0] == 0x7F && d[1] == 'E' && d[2] == 'L' && d[3] == 'F') return ImageFormat::Elf;
  if (d.size() >= 22 && rd16(d, 0) == 0x00C2 && rd16(d, 20) == 0x009D) return ImageFormat::Coff;
  size_t i = 0;
  while (i < d.size() && std::isspace(d[i])) ++i;
  if (i < d.size()) {
    if (d[i] == ':') return ImageFormat::IntelHex;
    if (d[i] == 'S' && i + 1 < d.size() && std::isdigit(d[i + 1])) return ImageFormat::SRecord;
    if (d[i] == '@') return ImageFormat::TiTxt;
  }
  return ImageFormat::Binary;
}

const char* format_name(ImageFormat f) {
  switch (f) {
    case ImageFormat::Elf: return "TI ELF";
    case ImageFormat::Coff: return "TI COFF";
    case ImageFormat::IntelHex: return "Intel HEX";
    case ImageFormat::SRecord: return "Motorola S-record";
    case ImageFormat::TiTxt: return "TI-TXT";
    case ImageFormat::Binary: return "raw binary";
    default: return "unknown";
  }
}

bool load_image(const std::vector<uint8_t>& data, Image& out, std::string& err, const HexOptions& hex) {
  out = Image{};
  out.format = detect_format(data);
  switch (out.format) {
    case ImageFormat::Elf: return load_elf(data, out, err);
    case ImageFormat::Coff: return load_coff(data, out, err);
    case ImageFormat::IntelHex: case ImageFormat::SRecord: case ImageFormat::TiTxt: {
      const std::string t(data.begin(), data.end());
      std::vector<ByteRec> recs;
      uint32_t entry = 0;
      bool has_entry = false;
      bool ok = out.format == ImageFormat::IntelHex ? parse_intel(t, recs, entry, has_entry, err)
              : out.format == ImageFormat::SRecord ? parse_srec(t, recs, entry, has_entry, err)
              : parse_titxt(t, recs, err);
      if (!ok || !finish_hex(recs, out, hex, err)) return false;
      return true;
    }
    case ImageFormat::Binary: {
      Chunk c;
      c.addr = hex.bin_load_addr;
      c.words.resize((data.size() + 1) / 2);
      for (size_t k = 0; k < data.size(); ++k) c.words[k / 2] |= uint16_t(data[k] << (8 * (k & 1)));
      out.chunks.push_back(std::move(c));
      out.note = "raw binary: little-endian words loaded at word address " + std::to_string(hex.bin_load_addr);
      return true;
    }
    default: err = "unknown format"; return false;
  }
}

bool load_image_file(const std::string& path, Image& out, std::string& err, const HexOptions& hex) {
  std::ifstream in(path, std::ios::binary);
  if (!in) { err = "cannot open " + path; return false; }
  std::vector<uint8_t> d((std::istreambuf_iterator<char>(in)), {});
  if (!load_image(d, out, err, hex)) { err = path + ": " + err; return false; }
  return true;
}

// ---------------------------------------------------------------- writers
std::vector<uint8_t> write_elf(const Image& img) {
  // Minimal ELF32 executable: header, one PT_LOAD per chunk, section headers
  // (.shstrtab, one PROGBITS per chunk, .symtab, .strtab).
  std::vector<uint8_t> o(52, 0);
  auto put16 = [&](size_t at, uint16_t v) { o[at] = uint8_t(v); o[at + 1] = uint8_t(v >> 8); };
  auto put32 = [&](size_t at, uint32_t v) { for (int i = 0; i < 4; ++i) o[at + i] = uint8_t(v >> (8 * i)); };
  const uint8_t ident[16] = {0x7F, 'E', 'L', 'F', 1, 1, 1, 0};
  std::memcpy(o.data(), ident, 16);
  put16(16, 2);
  put16(18, EM_TI_C2000);
  put32(20, 1);
  put32(24, img.entry);
  const size_t n = img.chunks.size();
  const size_t phoff = o.size();
  o.resize(phoff + n * 32, 0);
  std::vector<size_t> data_off(n);
  for (size_t i = 0; i < n; ++i) {
    data_off[i] = o.size();
    for (uint16_t w : img.chunks[i].words) { o.push_back(uint8_t(w)); o.push_back(uint8_t(w >> 8)); }
  }
  for (size_t i = 0; i < n; ++i) {
    const size_t p = phoff + i * 32;
    put32(p, 1);
    put32(p + 4, uint32_t(data_off[i]));
    put32(p + 8, img.chunks[i].addr);
    put32(p + 12, img.chunks[i].addr);
    put32(p + 16, uint32_t(img.chunks[i].words.size() * 2));
    put32(p + 20, uint32_t(img.chunks[i].words.size() * 2));
    put32(p + 24, 5);
  }
  // string tables
  std::string shstr("\0.shstrtab\0.symtab\0.strtab\0", 27);
  std::vector<uint32_t> sec_name(n);
  for (size_t i = 0; i < n; ++i) {
    sec_name[i] = uint32_t(shstr.size());
    shstr += img.chunks[i].name.empty() ? ".sec" + std::to_string(i) : img.chunks[i].name;
    shstr.push_back('\0');
  }
  std::string strtab(1, '\0');
  std::vector<uint8_t> symtab(16, 0);
  for (const auto& s : img.symbols) {
    uint8_t e[16] = {};
    const uint32_t nm = uint32_t(strtab.size());
    strtab += s.name;
    strtab.push_back('\0');
    for (int i = 0; i < 4; ++i) { e[i] = uint8_t(nm >> (8 * i)); e[4 + i] = uint8_t(s.addr >> (8 * i)); e[8 + i] = uint8_t((s.size * 2) >> (8 * i)); }
    e[12] = uint8_t((1 << 4) | (s.is_func ? 2 : 1));
    e[14] = 1;
    symtab.insert(symtab.end(), e, e + 16);
  }
  const size_t shstr_off = o.size();
  o.insert(o.end(), shstr.begin(), shstr.end());
  const size_t symtab_off = o.size();
  o.insert(o.end(), symtab.begin(), symtab.end());
  const size_t strtab_off = o.size();
  o.insert(o.end(), strtab.begin(), strtab.end());
  while (o.size() % 4) o.push_back(0);
  const size_t shoff = o.size();
  const size_t nsec = 1 + 1 + n + 2;   // null, shstrtab, chunks, symtab, strtab
  o.resize(shoff + nsec * 40, 0);
  auto sec = [&](size_t idx, uint32_t name, uint32_t type, uint32_t flags, uint32_t addr, uint32_t off, uint32_t size,
                 uint32_t link, uint32_t entsize) {
    const size_t p = shoff + idx * 40;
    put32(p, name); put32(p + 4, type); put32(p + 8, flags); put32(p + 12, addr);
    put32(p + 16, off); put32(p + 20, size); put32(p + 24, link); put32(p + 36, entsize);
  };
  sec(1, 1, 3, 0, 0, uint32_t(shstr_off), uint32_t(shstr.size()), 0, 0);
  for (size_t i = 0; i < n; ++i)
    sec(2 + i, sec_name[i], 1, 2 | 4, img.chunks[i].addr, uint32_t(data_off[i]), uint32_t(img.chunks[i].words.size() * 2), 0, 0);
  sec(2 + n, 11, 2, 0, 0, uint32_t(symtab_off), uint32_t(symtab.size()), uint32_t(3 + n), 16);
  sec(3 + n, 19, 3, 0, 0, uint32_t(strtab_off), uint32_t(strtab.size()), 0, 0);
  put32(28, uint32_t(phoff));
  put32(32, uint32_t(shoff));
  put16(40, 52);
  put16(42, 32);
  put16(44, uint16_t(n));
  put16(46, 40);
  put16(48, uint16_t(nsec));
  put16(50, 1);
  return o;
}

std::string write_intel_hex(const Image& img, bool byte_addresses, bool ms_first) {
  std::string out;
  auto rec = [&](uint8_t type, uint16_t addr, const std::vector<uint8_t>& data) {
    char b[16];
    uint8_t sum = uint8_t(data.size() + (addr >> 8) + addr + type);
    std::snprintf(b, sizeof b, ":%02X%04X%02X", unsigned(data.size()), addr, type);
    out += b;
    for (uint8_t x : data) { std::snprintf(b, sizeof b, "%02X", x); out += b; sum = uint8_t(sum + x); }
    std::snprintf(b, sizeof b, "%02X\n", uint8_t(-sum));
    out += b;
  };
  uint32_t cur_hi = ~0u;
  for (const auto& c : img.chunks) {
    std::vector<uint8_t> bytes;
    for (uint16_t w : c.words) {
      if (ms_first) { bytes.push_back(uint8_t(w >> 8)); bytes.push_back(uint8_t(w)); }
      else { bytes.push_back(uint8_t(w)); bytes.push_back(uint8_t(w >> 8)); }
    }
    for (size_t i = 0; i < bytes.size(); i += 16) {
      const uint32_t a = byte_addresses ? c.addr * 2 + uint32_t(i) : c.addr + uint32_t(i / 2);
      if ((a >> 16) != cur_hi) { cur_hi = a >> 16; rec(4, 0, {uint8_t(cur_hi >> 8), uint8_t(cur_hi)}); }
      rec(0, uint16_t(a), std::vector<uint8_t>(bytes.begin() + i, bytes.begin() + std::min(bytes.size(), i + 16)));
    }
  }
  rec(1, 0, {});
  return out;
}

}  // namespace dt::soc::c2000
