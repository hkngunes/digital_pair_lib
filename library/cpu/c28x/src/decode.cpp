// SPDX-License-Identifier: Apache-2.0
// C28x decoder and disassembler (table driven, see opcodes.def and fpu_opcodes.def).
#include <algorithm>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <string>
#include <vector>

#include "core_internal.hpp"

namespace dt::cpu::c28x {

namespace {

struct RawEntry {
  const char* key;
  const char* w1;
  const char* w2;
  const char* syntax;
  int flags;
  bool fpu;     // FPU32/TMU0 or FPU64 row (Config::fpu32)
  bool fpu64;   // FPU64 row (Config::fpu64)
};

const RawEntry kRaw[] = {
#define X(key, w1, w2, syn, fl) {#key, w1, w2, syn, fl, false, false},
#include "opcodes.def"
#undef X
#define X(key, w1, w2, syn, fl) {#key, w1, w2, syn, fl, true, false},
#include "fpu_opcodes.def"
#undef X
#define X(key, w1, w2, syn, fl) {#key, w1, w2, syn, fl, true, true},
#include "fpu64_opcodes.def"
#undef X
};

struct Field {        // one letter: list of (word, bit) positions msb first
  char letter;
  std::vector<std::pair<uint8_t, uint8_t>> bits;
};

struct Entry {
  const RawEntry* raw;
  uint16_t mask1 = 0, val1 = 0, mask2 = 0, val2 = 0;
  uint8_t len = 1;
  int fixed_bits = 0;
  std::vector<Field> fields;
};

struct Table {
  std::vector<Entry> entries;
  // candidates for each first word, most specific first
  std::vector<std::vector<uint16_t>> by_w1;
};

void parse_word(const char* pat, int word, Entry& e, uint16_t& mask, uint16_t& val) {
  int bit = 15;
  for (const char* p = pat; *p; ++p) {
    char c = *p;
    if (c == ' ') continue;
    if (bit < 0) break;
    if (c == '0' || c == '1') {
      mask |= uint16_t(1u << bit);
      if (c == '1') val |= uint16_t(1u << bit);
      ++e.fixed_bits;
    } else if (c != 'x') {
      auto it = std::find_if(e.fields.begin(), e.fields.end(), [c](const Field& f) { return f.letter == c; });
      if (it == e.fields.end()) { e.fields.push_back({c, {}}); it = e.fields.end() - 1; }
      it->bits.push_back({uint8_t(word), uint8_t(bit)});
    }
    --bit;
  }
}

const Table& table() {
  static Table t;
  static std::once_flag once;
  std::call_once(once, [] {
    for (const auto& r : kRaw) {
      Entry e;
      e.raw = &r;
      parse_word(r.w1, 0, e, e.mask1, e.val1);
      if (r.w2) { parse_word(r.w2, 1, e, e.mask2, e.val2); e.len = 2; }
      t.entries.push_back(std::move(e));
    }
    t.by_w1.resize(65536);
    for (uint32_t w = 0; w < 65536; ++w) {
      auto& v = t.by_w1[w];
      for (uint16_t i = 0; i < t.entries.size(); ++i) {
        const Entry& e = t.entries[i];
        if ((w & e.mask1) == e.val1) v.push_back(i);
      }
      std::stable_sort(v.begin(), v.end(), [&](uint16_t a, uint16_t b) {
        return t.entries[a].fixed_bits > t.entries[b].fixed_bits;
      });
    }
  });
  return t;
}

uint32_t field_value(const Field& f, uint16_t w1, uint16_t w2) {
  uint32_t v = 0;
  for (auto [w, b] : f.bits) v = (v << 1) | (((w == 0 ? w1 : w2) >> b) & 1u);
  return v;
}

const char* kCond[16] = {"NEQ", "EQ", "GT", "GEQ", "LT", "LEQ", "HI", "HIS", "LO", "LOS", "NOV", "OV", "NTC", "TC",
                         "NBIO", "UNC"};

std::string hex(uint32_t v) {
  char b[16];
  std::snprintf(b, sizeof b, "0x%x", v);
  return b;
}

}  // namespace

size_t opcode_count() { return table().entries.size(); }
const char* opcode_key(uint16_t op) { return table().entries[op].raw->key; }
int opcode_flags(uint16_t op) { return table().entries[op].raw->flags; }
bool opcode_is_fpu(uint16_t op) { return table().entries[op].raw->fpu; }
bool opcode_is_fpu64(uint16_t op) { return table().entries[op].raw->fpu64; }

uint16_t opcode_index(const char* key) {
  const auto& t = table();
  for (uint16_t i = 0; i < t.entries.size(); ++i)
    if (std::strcmp(t.entries[i].raw->key, key) == 0) return i;
  return 0xFFFF;
}

Decoded decode(uint16_t w1, uint16_t w2, bool fpu32, bool fpu64) {
  const auto& t = table();
  Decoded d;
  d.w1 = w1;
  d.w2 = w2;
  for (uint16_t idx : t.by_w1[w1]) {
    const Entry& e = t.entries[idx];
    if (e.raw->fpu && !fpu32 && !fpu64) continue;
    if (e.raw->fpu64 && !fpu64) continue;
    if (e.len == 2 && (w2 & e.mask2) != e.val2) continue;
    // register-number range restrictions that the patterns cannot express
    d.op = idx;
    d.len = e.len;
    for (const Field& f : e.fields) {
      const uint32_t v = field_value(f, w1, w2);
      switch (f.letter) {
        case 'L': d.loc = uint8_t(v); break;
        case 'A': d.ax = uint8_t(v); break;
        case 'n': d.n = uint8_t(v); break;
        case 'm': d.m = uint8_t(v); break;
        case 'S': d.shift = uint8_t(v); break;
        case 'B': d.shift = uint8_t(v); break;
        case 'K': d.cond = uint8_t(v); break;
        case 'C': d.imm = v; break;
        default: break;   // FPU fields use the generic letters below
        case 'a': d.fa = uint8_t(v); break;
        case 'b': d.fb = uint8_t(v); break;
        case 'c': d.fc = uint8_t(v); break;
        case 'd': d.fd = uint8_t(v); break;
        case 'e': d.fe = uint8_t(v); break;
        case 'f': d.ff = uint8_t(v); break;
      }
    }
    return d;
  }
  d.len = 0;   // undefined
  d.op = 0xFFFF;
  return d;
}

const char* mnemonic_key(const Decoded& d) { return d.len ? opcode_key(d.op) : "UNDEFINED"; }

std::string loc_text(uint8_t L, bool loc32) {
  char b[32];
  const unsigned n = L & 7;
  if ((L & 0xC0) == 0x00) { std::snprintf(b, sizeof b, "@0x%x", L & 0x3F); return b; }
  if ((L & 0xC0) == 0x40) { std::snprintf(b, sizeof b, "*-SP[%u]", L & 0x3F); return b; }
  if ((L & 0xC0) == 0xC0) { std::snprintf(b, sizeof b, "*+XAR%u[%u]", n, (L >> 3) & 7); return b; }
  switch (L & 0xF8) {
    case 0x80: std::snprintf(b, sizeof b, "*XAR%u++", n); return b;
    case 0x88: std::snprintf(b, sizeof b, "*--XAR%u", n); return b;
    case 0x90: std::snprintf(b, sizeof b, "*+XAR%u[AR0]", n); return b;
    case 0x98: std::snprintf(b, sizeof b, "*+XAR%u[AR1]", n); return b;
    case 0xA0: std::snprintf(b, sizeof b, loc32 ? "@XAR%u" : "@AR%u", n); return b;
    case 0xB0: std::snprintf(b, sizeof b, "*,ARP%u", n); return b;
    default: break;
  }
  switch (L) {
    case 0xA8: return loc32 ? "@?A8" : "@AH";
    case 0xA9: return loc32 ? "@ACC" : "@AL";
    case 0xAA: return loc32 ? "@?AA" : "@PH";
    case 0xAB: return loc32 ? "@P" : "@PL";
    case 0xAC: return loc32 ? "@XT" : "@TH";
    case 0xAD: return loc32 ? "@?AD" : "@SP";
    case 0xAE: return "*BR0++";
    case 0xAF: return "*BR0--";
    case 0xB8: return "*";
    case 0xB9: return "*++";
    case 0xBA: return "*--";
    case 0xBB: return "*0++";
    case 0xBC: return "*0--";
    case 0xBD: return "*SP++";
    case 0xBE: return "*--SP";
    case 0xBF: return "*AR6%++";
    default: return "?";
  }
}

std::string mode_text(uint32_t bits) {
  static const char* names[8] = {"SXM", "OVM", "TC", "C", "INTM", "DBGM", "PAGE0", "VMAP"};
  std::string s;
  for (int i = 0; i < 8; ++i)
    if (bits & (1u << i)) { if (!s.empty()) s += ","; s += names[i]; }
  return s.empty() ? "#0" : s;
}

std::string format(const Decoded& d, uint32_t addr) {
  if (!d.len) {
    char b[32];
    std::snprintf(b, sizeof b, ".word 0x%04x", d.w1);
    return b;
  }
  const char* syn = table().entries[d.op].raw->syntax;
  std::string out;
  for (const char* p = syn; *p;) {
    if (*p != '{') { out += *p++; continue; }
    const char* e = std::strchr(p, '}');
    std::string k(p + 1, e);
    p = e + 1;
    char b[48];
    if (k == "L16") out += loc_text(d.loc, false);
    else if (k == "L32") out += loc_text(d.loc, true);
    else if (k == "A") out += d.ax ? "AH" : "AL";
    else if (k == "A67") out += d.ax ? "7" : "6";
    else if (k == "n45") out += d.n ? "5" : "4";
    else if (k == "C") out += hex(d.imm);
    else if (k == "Cs") { std::snprintf(b, sizeof b, "%d", int16_t(d.imm)); out += b; }
    else if (k == "C8s") { std::snprintf(b, sizeof b, "%d", int8_t(d.imm)); out += b; }
    else if (k == "S") out += std::to_string(d.shift);
    else if (k == "S1") out += std::to_string(d.shift + 1);
    else if (k == "B") out += std::to_string(d.shift);
    else if (k == "n") out += std::to_string(d.n);
    else if (k == "m") out += std::to_string(d.m);
    else if (k == "K") out += kCond[d.cond & 15];
    else if (k == "T16") out += hex((addr + uint32_t(int32_t(int16_t(d.imm)))) & kAddrMask);
    else if (k == "T8") out += hex((addr + uint32_t(int32_t(int8_t(d.imm)))) & kAddrMask);
    else if (k == "T22") out += hex(d.imm & kAddrMask);
    else if (k == "X7") out += d.ax ? "*XAR7" : "*XAR7++";
    else if (k == "MODE") out += mode_text(d.imm);
    else if (k == "BAR") out += d.ax ? "NEQ" : "EQ";
    else if (k == "pma") out += hex(d.imm & 0xFFFF);
    else if (k == "pma3f") out += hex(0x3F0000u | (d.imm & 0xFFFF));
    else if (k == "PA") out += hex(d.imm & 0xFFFF);
    else if (k == "PM") {
      static const char* pm[8] = {"+1", "0", "-1", "-2", "-3", "-4", "-5", "-6"};
      out += pm[d.shift & 7];
    } else if (k == "INTR") {
      const unsigned c = d.imm & 15;
      if (c < 14) out += "INT" + std::to_string(c + 1);
      else out += c == 14 ? "DLOGINT" : "RTOSINT";
    } else out += fpu_format_field(k, d);
  }
  return out;
}

std::string disassemble(MemoryPort& mem, uint32_t waddr, unsigned* len_out, bool fpu32, bool fpu64) {
  uint16_t w1 = 0, w2 = 0;
  Access dbg{AccessKind::Debug, 0};
  mem.read16(waddr & kAddrMask, w1, dbg);
  mem.read16((waddr + 1) & kAddrMask, w2, dbg);
  Decoded d = decode(w1, w2, fpu32, fpu64);
  if (len_out) *len_out = d.len ? d.len : 1;
  return format(d, waddr);
}

}  // namespace dt::cpu::c28x
