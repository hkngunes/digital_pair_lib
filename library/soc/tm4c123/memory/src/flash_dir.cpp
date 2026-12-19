// SPDX-License-Identifier: Apache-2.0
#include "dt/soc/tm4c123/memory/flash_dir.hpp"

#include <algorithm>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <set>
#include <sstream>

namespace dt::soc::tm4c123::memory {

namespace fs = std::filesystem;

uint64_t fnv1a64(const std::vector<uint8_t>& data) {
  uint64_t h = 1469598103934665603ull;
  for (auto b : data) { h ^= b; h *= 1099511628211ull; }
  return h;
}

std::string serialize_eeprom_nv(const EepromNv& nv) {
  std::ostringstream o;
  o << "# TM4C123 EEPROM protection/passwords (written by the memory model)\n";
  for (unsigned b = 0; b < kEepromBlocks; ++b) {
    if (nv.prot[b]) o << "prot" << b << "=" << hex32(nv.prot[b]) << "\n";
    for (unsigned k = 0; k < 3; ++k)
      if (nv.pass[b][k]) o << "pass" << b << "_" << k << "=" << hex32(nv.pass[b][k]) << "\n";
  }
  return o.str();
}

bool parse_eeprom_nv(const std::string& text, EepromNv& nv) {
  std::istringstream in(text);
  std::string line;
  nv = EepromNv{};
  while (std::getline(in, line)) {
    if (line.empty() || line[0] == '#') continue;
    unsigned b = 0, k = 0, v = 0;
    if (std::sscanf(line.c_str(), "prot%u=%x", &b, &v) == 2 && b < kEepromBlocks) nv.prot[b] = v;
    else if (std::sscanf(line.c_str(), "pass%u_%u=%x", &b, &k, &v) == 3 && b < kEepromBlocks && k < 3) nv.pass[b][k] = v;
    else return false;
  }
  return true;
}

static std::string read_text(const fs::path& p) {
  std::ifstream in(p);
  return std::string((std::istreambuf_iterator<char>(in)), {});
}
static void write_text(const fs::path& p, const std::string& s) {
  std::ofstream out(p, std::ios::trunc);
  out << s;
}

std::string pick_firmware_file(const FlashDirConfig& cfg, std::string* err) {
  if (err) err->clear();
  std::error_code ec;
  if (!cfg.file.empty()) {
    fs::path p = fs::path(cfg.dir) / cfg.file;
    if (!fs::is_regular_file(p, ec)) { if (err) *err = "flash.file '" + p.string() + "' not found"; return {}; }
    return p.string();
  }
  if (!fs::is_directory(cfg.dir, ec)) { if (err) *err = "flash.dir '" + cfg.dir + "' does not exist"; return {}; }
  static const std::set<std::string> elf_ext{".out", ".elf", ".axf"};
  static const std::set<std::string> other_ext{".bin", ".hex", ".ihex", ".s19", ".srec", ".s28", ".s37", ".txt"};
  std::vector<std::string> elf, other;
  for (auto& e : fs::directory_iterator(cfg.dir, ec)) {
    if (!e.is_regular_file()) continue;
    const std::string name = e.path().filename().string();
    if (name.empty() || name[0] == '.') continue;
    std::string ext = e.path().extension().string();
    std::transform(ext.begin(), ext.end(), ext.begin(), ::tolower);
    if (elf_ext.count(ext)) elf.push_back(e.path().string());
    else if (other_ext.count(ext)) other.push_back(e.path().string());
  }
  std::sort(elf.begin(), elf.end());
  std::sort(other.begin(), other.end());
  auto list = [](const std::vector<std::string>& v) {
    std::string s;
    for (auto& x : v) s += (s.empty() ? "" : ", ") + fs::path(x).filename().string();
    return s;
  };
  if (elf.size() == 1) return elf[0];
  if (elf.size() > 1) {
    if (err) *err = "several ELF files in '" + cfg.dir + "' (" + list(elf) + "); set flash.file";
    return {};
  }
  if (other.size() == 1) return other[0];
  if (other.size() > 1) {
    if (err) *err = "several firmware files in '" + cfg.dir + "' (" + list(other) + "); set flash.file";
    return {};
  }
  return {};  // no file, err empty
}

bool program_image(Flash& flash, const Image& img, const std::string& mode, bool persist,
                   std::vector<Segment>* sram_out, std::string* err) {
  std::vector<const Segment*> fl;
  for (auto& s : img.segments) {
    const uint64_t end = static_cast<uint64_t>(s.addr) + s.data.size();
    if (end <= kFlashBase + static_cast<uint64_t>(kFlashSize)) { fl.push_back(&s); continue; }
    if (s.addr >= kSramBase && end <= static_cast<uint64_t>(kSramBase) + kSramSize) {
      if (sram_out) sram_out->push_back(s);
      continue;
    }
    if (err) {
      char b[200];
      std::snprintf(b, sizeof b,
                    "segment '%s' at 0x%08X..0x%08llX is outside flash (0x00000000..0x0003FFFF) and SRAM "
                    "(0x20000000..0x20007FFF); is the binary built for TM4C123GH6PM?",
                    s.name.c_str(), s.addr, static_cast<unsigned long long>(end - 1));
      *err = b;
    }
    return false;
  }
  if (mode == "all") flash.program_erase_all(false);
  else
    for (auto* s : fl)
      for (uint32_t o = s->addr & ~(kFlashEraseBlock - 1); o < s->addr + s->data.size(); o += kFlashEraseBlock)
        flash.program_erase_block(o, false);
  for (auto* s : fl) flash.poke(s->addr, s->data.data(), static_cast<unsigned>(s->data.size()), false);
  if (persist) flash.store().write_all();
  return true;
}

PowerOnResult flash_power_on(Flash& flash, Eeprom& eeprom, const FlashDirConfig& cfg) {
  PowerOnResult r;
  const fs::path state = cfg.state_dir.empty() ? fs::path(cfg.dir) / ".dt_state" : fs::path(cfg.state_dir);
  std::error_code ec;
  if (cfg.persist) {
    fs::create_directories(state, ec);
    if (ec) { r.error = "cannot create state folder '" + state.string() + "': " + ec.message(); return r; }
    // Non-volatile registers first: they decide the flash key at reset.
    if (fs::exists(state / "flash_nv.txt") && !flash.nv().parse(read_text(state / "flash_nv.txt")))
      r.warnings.push_back("flash_nv.txt has a syntax error; using defaults");
    EepromNv env;
    if (fs::exists(state / "eeprom_nv.txt")) {
      if (parse_eeprom_nv(read_text(state / "eeprom_nv.txt"), env)) eeprom.nv() = env;
      else r.warnings.push_back("eeprom_nv.txt has a syntax error; using defaults");
    }
    if (!flash.store().attach((state / "flash.bin").string(), true)) { r.error = "cannot open " + (state / "flash.bin").string(); return r; }
    if (!eeprom.store().attach((state / "eeprom.bin").string(), true)) { r.error = "cannot open " + (state / "eeprom.bin").string(); return r; }
    // Keep the non-volatile register files in step with COMT / EEPROT / EEPASS.
    const fs::path fnv = state / "flash_nv.txt", env_path = state / "eeprom_nv.txt";
    flash.on_nv_committed = [&flash, fnv] { write_text(fnv, flash.nv().serialize()); };
    eeprom.on_nv_changed = [&eeprom, env_path] { write_text(env_path, serialize_eeprom_nv(eeprom.nv())); };
    if (!fs::exists(fnv)) write_text(fnv, flash.nv().serialize());
  }

  std::string err;
  r.file = pick_firmware_file(cfg, &err);
  if (r.file.empty()) {
    if (!err.empty()) { r.error = err; return r; }
    r.warnings.push_back("no firmware file in '" + cfg.dir + "'; flash keeps its saved content (erased if new)");
    r.ok = true;
    return r;
  }
  std::ifstream in(r.file, std::ios::binary);
  std::vector<uint8_t> content((std::istreambuf_iterator<char>(in)), {});
  if (!load_image_from_memory(content, r.image, &err, cfg.bin_base)) { r.error = r.file + ": " + err; return r; }
  r.image.path = r.file;

  char stamp[96];
  std::snprintf(stamp, sizeof stamp, "%s size=%zu fnv1a64=%016llx", fs::path(r.file).filename().string().c_str(),
                content.size(), static_cast<unsigned long long>(fnv1a64(content)));
  const std::string old_stamp = cfg.persist ? read_text(state / "source.txt") : std::string();
  // SRAM segments are needed at every power-on; flash only when the file changed.
  std::vector<Segment> sram;
  if (!cfg.persist || old_stamp != std::string(stamp) + "\n") {
    if (!program_image(flash, r.image, cfg.reprogram, cfg.persist, &sram, &err)) { r.error = r.file + ": " + err; return r; }
    r.reprogrammed = true;
    if (cfg.persist) write_text(state / "source.txt", std::string(stamp) + "\n");
  } else {
    for (auto& s : r.image.segments)
      if (s.addr >= kSramBase) sram.push_back(s);
  }
  if (!sram.empty())
    r.warnings.push_back("image has " + std::to_string(sram.size()) +
                         " segment(s) in SRAM; loaded like a debugger, not kept after a real power cycle");
  r.sram_segments = std::move(sram);
  r.ok = true;
  return r;
}

}  // namespace dt::soc::tm4c123::memory
