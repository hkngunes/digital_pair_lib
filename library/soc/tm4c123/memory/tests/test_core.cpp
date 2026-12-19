// SPDX-License-Identifier: Apache-2.0
// Unit tests for the plain-C++ TM4C123 memory cores and the loader.
#include <cstring>
#include <filesystem>
#include <fstream>

#include "dt/soc/tm4c123/memory/bitband.hpp"
#include "dt/soc/tm4c123/memory/eeprom.hpp"
#include "dt/soc/tm4c123/memory/flash.hpp"
#include "dt/soc/tm4c123/memory/flash_dir.hpp"
#include "dt/soc/tm4c123/memory/image.hpp"
#include "dt/soc/tm4c123/memory/rom.hpp"
#include "mini_test.hpp"

using namespace dt::soc::tm4c123::memory;
namespace fs = std::filesystem;

static uint32_t rd(Flash& f, uint32_t off, double t) { uint32_t v = 0; f.reg_read(off, v, t); return v; }
static uint32_t word(Flash& f, uint32_t off) { uint32_t v; f.peek(off, reinterpret_cast<uint8_t*>(&v), 4); return v; }
static uint32_t eerd(Eeprom& e, uint32_t off, double t) { uint32_t v = 0; e.reg_read(off, v, t); return v; }
static const std::string kData = DT_TEST_DATA;

static void program(Flash& f, uint32_t addr, uint32_t val, double& t, uint32_t key = 0xA4420000u) {
  f.reg_write(fc::FMD, val, t);
  f.reg_write(fc::FMA, addr, t);
  f.reg_write(fc::FMC, key | fc::FMC_WRITE, t);
  t += 1e-3;  // longer than a word program
  f.advance(t);
}

// ------------------------------------------------------------------- flash --
TEST(flash_program_word_and_busy_flag) {
  Flash f;
  double t = 0;
  f.reg_write(fc::FMD, 0x12345678, t);
  f.reg_write(fc::FMA, 0x1000, t);
  f.reg_write(fc::FMC, 0xA4420000u | fc::FMC_WRITE, t);
  CHECK_EQ(rd(f, fc::FMC, 10e-6), fc::FMC_WRITE);       // still programming
  CHECK_EQ(word(f, 0x1000), 0xFFFFFFFFu);
  CHECK_EQ(rd(f, fc::FMC, 40e-6), 0u);                  // done after 30 us
  CHECK_EQ(word(f, 0x1000), 0x12345678u);
  CHECK(rd(f, fc::FCRIS, 40e-6) & fc::PRIS);
}

TEST(flash_wrong_key_is_ignored) {
  Flash f;
  double t = 0;
  program(f, 0x2000, 0, t, 0x71D50000u);                // default BOOTCFG.KEY=1 -> 0xA442 needed
  CHECK_EQ(word(f, 0x2000), 0xFFFFFFFFu);
  CHECK_EQ(rd(f, fc::FCRIS, t), 0u);
}

TEST(flash_program_only_clears_bits_and_flags_invalid_data) {
  Flash f;
  double t = 0;
  program(f, 0x100, 0xFFFF0000u, t);
  program(f, 0x100, 0x0000FFFFu, t);                    // asks 0->1 on the upper half
  CHECK_EQ(word(f, 0x100), 0x00000000u);
  CHECK(rd(f, fc::FCRIS, t) & fc::INVDRIS);
}

TEST(flash_erase_1kb_block_only) {
  Flash f;
  double t = 0;
  program(f, 0x03FC, 0, t);   // last word of block 0
  program(f, 0x0400, 0, t);   // first word of block 1
  f.reg_write(fc::FMA, 0x0400, t);
  f.reg_write(fc::FMC, 0xA4420000u | fc::FMC_ERASE, t);
  CHECK_EQ(rd(f, fc::FMC, t + 1e-3), fc::FMC_ERASE);   // erase takes ms
  t += 20e-3;
  CHECK_EQ(rd(f, fc::FMC, t), 0u);
  CHECK_EQ(word(f, 0x0400), 0xFFFFFFFFu);
  CHECK_EQ(word(f, 0x03FC), 0u);
}

TEST(flash_buffered_write) {
  Flash f;
  double t = 0;
  for (unsigned i = 0; i < 32; i += 2) f.reg_write(fc::FWB0 + 4 * i, 0xA0000000u + i, t);
  CHECK_EQ(rd(f, fc::FWBVAL, t), 0x55555555u);
  f.reg_write(fc::FMA, 0x3080, t);
  f.reg_write(fc::FMC2, 0xA4420000u | fc::FMC2_WRBUF, t);
  CHECK_EQ(rd(f, fc::FMC2, t), fc::FMC2_WRBUF);
  t += 10e-3;
  CHECK_EQ(rd(f, fc::FMC2, t), 0u);
  CHECK_EQ(word(f, 0x3080), 0xA0000000u);
  CHECK_EQ(word(f, 0x3084), 0xFFFFFFFFu);
  CHECK_EQ(word(f, 0x30F8), 0xA000001Eu);
  CHECK_EQ(rd(f, fc::FWBVAL, t), 0u);
}

TEST(flash_protection_refuses_program_and_sets_aris) {
  Flash f;
  double t = 0;
  f.nv_write(nv::FMPPE0, ~(1u << 2), t);   // protect 2 KB block 2 (0x1000..0x17FF)
  program(f, 0x1000, 0, t);
  CHECK_EQ(word(f, 0x1000), 0xFFFFFFFFu);
  CHECK(rd(f, fc::FCRIS, t) & fc::ARIS);
  program(f, 0x1800, 0, t);                // block 3 still writable
  CHECK_EQ(word(f, 0x1800), 0u);
  f.nv_write(nv::FMPPE0, 0xFFFFFFFFu, t);  // bits cannot be set back before reset
  uint32_t v = 0; f.nv_read(nv::FMPPE0, v);
  CHECK_EQ(v, ~(1u << 2));
  f.reset(false);                          // not committed -> back to 1
  f.nv_read(nv::FMPPE0, v);
  CHECK_EQ(v, 0xFFFFFFFFu);
}

TEST(flash_commit_persists_protection_and_bootcfg_key) {
  Flash f;
  double t = 0;
  int commits = 0;
  f.on_nv_committed = [&] { ++commits; };
  f.nv_write(nv::FMPPE0 + 4, 0xFFFFFFFEu, t);
  f.reg_write(fc::FMA, 0x3, t);            // FMPPE1
  f.reg_write(fc::FMC, 0xA4420000u | fc::FMC_COMT, t);
  t += 1e-3; f.advance(t);
  CHECK_EQ(f.nv().fmppe[1], 0xFFFFFFFEu);
  // BOOTCFG: clear KEY -> after reset the key is 0x71D5
  f.reg_write(fc::FMD, nv::BOOTCFG_RESET & ~nv::BOOTCFG_KEY, t);
  f.reg_write(fc::FMA, fc::COMT_BOOTCFG, t);
  f.reg_write(fc::FMC, 0xA4420000u | fc::FMC_COMT, t);
  t += 1e-3; f.advance(t);
  CHECK_EQ(commits, 2);
  CHECK_EQ(f.active_key(), 0xA442u);       // takes effect at reset
  f.reset(false);
  CHECK_EQ(f.active_key(), 0x71D5u);
  CHECK(!(f.bootcfg() & nv::BOOTCFG_NW));
  program(f, 0x4000, 0x11, t, 0x71D50000u);
  CHECK_EQ(word(f, 0x4000), 0x11u);
  FlashNv n2;
  CHECK(n2.parse(f.nv().serialize()));
  CHECK_EQ(n2.bootcfg, f.nv().bootcfg);
  CHECK_EQ(n2.fmppe[1], 0xFFFFFFFEu);
}

TEST(flash_interrupt_mask_and_clear) {
  Flash f;
  int changes = 0;
  f.on_irq_changed = [&] { ++changes; };
  double t = 0;
  f.reg_write(fc::FCIM, fc::PRIS, t);
  program(f, 0x10, 0x1, t);
  CHECK(f.irq());
  CHECK_EQ(rd(f, fc::FCMISC, t), fc::PRIS);
  f.reg_write(fc::FCMISC, fc::PRIS, t);
  CHECK(!f.irq());
  CHECK_EQ(rd(f, fc::FCRIS, t), 0u);
  CHECK_EQ(changes, 2);
}

TEST(flash_mass_erase_and_size_registers) {
  Flash f;
  double t = 0;
  program(f, 0x0, 0, t);
  program(f, 0x3FFFC, 0, t);
  f.reg_write(fc::FMC, 0xA4420000u | fc::FMC_MERASE, t);
  t += 0.1;
  CHECK_EQ(rd(f, fc::FMC, t), 0u);
  CHECK_EQ(word(f, 0x0), 0xFFFFFFFFu);
  CHECK_EQ(word(f, 0x3FFFC), 0xFFFFFFFFu);
  CHECK_EQ(rd(f, fc::FSIZE, t), 0x7Fu);   // 256 KB
  CHECK_EQ(rd(f, fc::SSIZE, t), 0x7Fu);   // 32 KB
  uint32_t v; CHECK(f.reg_read(0x040, v, t) == Status::AddressError);
}

TEST(flash_rmctl_boot_alias_w1c) {
  Flash f;
  f.reset(true);
  CHECK(f.boot_alias());
  f.nv_write(nv::RMCTL, 0, 0);
  CHECK(f.boot_alias());
  f.nv_write(nv::RMCTL, 1, 0);
  CHECK(!f.boot_alias());
}

// ------------------------------------------------------------------ eeprom --
TEST(eeprom_size_and_basic_rw) {
  Eeprom e;
  double t = 0;
  CHECK_EQ(eerd(e, ee::EESIZE, t), 0x00200200u);
  e.reg_write(ee::EEBLOCK, 3, t);
  e.reg_write(ee::EEOFFSET, 15, t);
  e.reg_write(ee::EERDWR, 0xCAFEBABE, t);
  CHECK_EQ(eerd(e, ee::EEDONE, t + 10e-6), ee::EEDONE_WORKING);
  CHECK_EQ(eerd(e, ee::EEDONE, t + 100e-6), 0u);
  CHECK_EQ(e.word(3 * 16 + 15), 0xCAFEBABEu);
  CHECK_EQ(eerd(e, ee::EERDWR, t), 0xCAFEBABEu);
}

TEST(eeprom_rdwrinc_wraps_inside_block) {
  Eeprom e;
  double t = 0;
  e.reg_write(ee::EEBLOCK, 2, t);
  e.reg_write(ee::EEOFFSET, 14, t);
  for (uint32_t i = 0; i < 3; ++i) { e.reg_write(ee::EERDWRINC, 100 + i, t); t += 1e-3; }
  CHECK_EQ(e.word(2 * 16 + 14), 100u);
  CHECK_EQ(e.word(2 * 16 + 15), 101u);
  CHECK_EQ(e.word(2 * 16 + 0), 102u);    // wrapped, block unchanged
  CHECK_EQ(eerd(e, ee::EEBLOCK, t), 2u);
  CHECK_EQ(eerd(e, ee::EEOFFSET, t), 1u);
}

TEST(eeprom_write_while_working_sets_wrbusy) {
  Eeprom e;
  e.reg_write(ee::EERDWR, 1, 0);
  e.reg_write(ee::EERDWRINC, 2, 1e-6);
  CHECK(eerd(e, ee::EEDONE, 2e-6) & ee::EEDONE_WRBUSY);
  CHECK_EQ(e.word(0), 1u);
}

TEST(eeprom_password_protection) {
  Eeprom e;
  double t = 0;
  e.reg_write(ee::EEBLOCK, 5, t);
  e.reg_write(ee::EEPROT, ee::EEPROT_RWPW, t);
  e.reg_write(ee::EEPASS0, 0x1234, t);
  e.reg_write(ee::EERDWR, 0x55, t); t += 1e-3;
  CHECK_EQ(e.word(5 * 16), 0x55u);       // still unlocked right after setting the password
  e.reset();                              // locked after reset
  e.reg_write(ee::EEBLOCK, 5, t);
  CHECK_EQ(eerd(e, ee::EEUNLOCK, t), 0u);
  CHECK_EQ(eerd(e, ee::EERDWR, t), 0u);  // RWPW: not readable while locked
  e.reg_write(ee::EERDWR, 0x66, t);
  CHECK(eerd(e, ee::EEDONE, t) & ee::EEDONE_NOPERM);
  e.reg_write(ee::EEUNLOCK, 0x1234, t);
  CHECK_EQ(eerd(e, ee::EEUNLOCK, t), 1u);
  CHECK_EQ(eerd(e, ee::EERDWR, t), 0x55u);
  e.reg_write(ee::EEUNLOCK, 0xFFFFFFFFu, t);  // lock again
  CHECK_EQ(eerd(e, ee::EEUNLOCK, t), 0u);
}

TEST(eeprom_hide_irq_and_mass_erase) {
  Eeprom e;
  double t = 0;
  int irqs = 0;
  e.on_irq_changed = [&] { if (e.irq()) ++irqs; };
  e.reg_write(ee::EEINT, ee::EEINT_INT, t);
  e.reg_write(ee::EEBLOCK, 7, t);
  e.reg_write(ee::EERDWR, 0x77, t);
  e.advance(t + 1e-3);
  CHECK_EQ(irqs, 1);
  e.reg_write(ee::EEHIDE, 1u << 7, t);
  CHECK_EQ(eerd(e, ee::EERDWR, t), 0u);  // hidden
  e.reg_write(ee::EEDBGME, 0xE37B0001u, t);
  CHECK_EQ(e.word(7 * 16), 0xFFFFFFFFu);
  e.reset();
  e.reg_write(ee::EEBLOCK, 40, t);       // out of range, ignored
  CHECK_EQ(eerd(e, ee::EEBLOCK, t), 0u);
}

// --------------------------------------------------------------------- rom --
TEST(rom_trap_table_points_to_decodable_stubs) {
  Rom r;
  r.set_trap();
  auto w = [&](uint32_t off) { uint32_t v; r.read(off, reinterpret_cast<uint8_t*>(&v), 4, 0, true); return v; };
  const uint32_t gpio_table = w(kRomApiTable - kRomBase + 4 * 4);   // ROM_GPIOTABLE
  CHECK(gpio_table > kRomBase);
  const uint32_t fn = w(gpio_table - kRomBase + 4 * 0);              // ROM_GPIOPinWrite
  CHECK(fn & 1u);
  auto st = r.decode_stub(fn - kRomBase);
  CHECK(st.has_value());
  if (st) { CHECK_EQ(st->table, 4u); CHECK_EQ(st->index, 0u); CHECK(st->table_name == "ROM_GPIOTABLE"); }
  uint16_t insn; r.read((fn & ~1u) - kRomBase, reinterpret_cast<uint8_t*>(&insn), 2, 0, true);
  CHECK_EQ(insn, Rom::kTrapInsn);
  CHECK(r.write(0, 0) == Status::CommandError);
  CHECK_EQ(w(4), kRomBase + Rom::kBootStub + 1);
}

// ---------------------------------------------------------------- bit-band --
TEST(bitband_address_math) {
  // ARMv7-M ARM example style: byte 0x20000300 bit 2 -> alias 0x22006008
  CHECK_EQ(bitband_alias_address(kSramBitbandAlias, 0x300, 2), 0x22006008u);
  BitbandRef r = bitband_ref(0x6008, 4);
  CHECK_EQ(r.region_offset, 0x300u); CHECK_EQ(r.bit, 2u);
  r = bitband_ref(0x301 * 32 + 3 * 4, 4);
  CHECK_EQ(r.region_offset, 0x300u); CHECK_EQ(r.bit, 11u);
  r = bitband_ref(0x301 * 32 + 3 * 4, 1);
  CHECK_EQ(r.region_offset, 0x301u); CHECK_EQ(r.bit, 3u);
}

// ------------------------------------------------------------------ loader --
static std::vector<uint8_t> flash_bytes(const Image& img) {
  std::vector<uint8_t> f(0x400, 0xFF);
  for (auto& s : img.segments)
    for (size_t i = 0; i < s.data.size(); ++i)
      if (s.addr + i < f.size()) f[s.addr + i] = s.data[i];
  return f;
}

TEST(loader_elf_bin_hex_srec_give_same_flash) {
  Image elf, bin, hex, srec;
  std::string err;
  CHECK(load_image(kData + "/memtest.elf", elf, &err));
  CHECK(load_image(kData + "/memtest.bin", bin, &err));
  CHECK(load_image(kData + "/memtest.hex", hex, &err));
  CHECK(load_image(kData + "/memtest.s19", srec, &err));
  if (!err.empty()) std::printf("  err: %s\n", err.c_str());
  CHECK(elf.format == ImageFormat::Elf);
  CHECK(bin.format == ImageFormat::Binary);
  CHECK(hex.format == ImageFormat::IntelHex);
  CHECK(srec.format == ImageFormat::SRecord);
  CHECK(flash_bytes(elf) == flash_bytes(bin));
  CHECK(flash_bytes(elf) == flash_bytes(hex));
  CHECK(flash_bytes(elf) == flash_bytes(srec));
  // .data initialiser sits at its load address (after .text) in all four
  uint32_t marker = 0; std::memcpy(&marker, flash_bytes(elf).data() + 0x378, 4);
  CHECK_EQ(marker, 0xC0FFEE01u);
  CHECK(elf.entry.has_value());
  if (elf.entry) CHECK_EQ(*elf.entry, 0x319u);
}

TEST(loader_elf_symbols) {
  Image img;
  std::string err;
  CHECK(load_image(kData + "/memtest.elf", img, &err));
  auto m = img.symbols.by_name("main");
  CHECK(m.has_value());
  if (m) { CHECK_EQ(m->addr, 0x2ECu); CHECK(m->type == Symbol::Func); }
  auto g = img.symbols.by_name("g_marker");
  CHECK(g.has_value());
  if (g) CHECK_EQ(g->addr, 0x20000000u);
  CHECK(img.symbols.describe(0x2F0) == "main+0x4");
  CHECK(img.symbols.describe(0x20000004) == "g_result");
}

TEST(loader_titxt_and_errors) {
  Image img;
  std::string err;
  const std::string txt = "@0000\n00 80 00 20 09 00 00 00\n@0100\nAA BB\nq\n";
  CHECK(load_image_from_memory(std::vector<uint8_t>(txt.begin(), txt.end()), img, &err));
  CHECK(img.format == ImageFormat::TiTxt);
  CHECK_EQ(img.segments.size(), 2u);
  if (img.segments.size() == 2) { CHECK_EQ(img.segments[1].addr, 0x100u); CHECK_EQ(img.segments[1].data[1], 0xBBu); }
  Image bad;
  const std::string h = ":0400000001020304F1\n";  // wrong checksum (correct is F2)
  CHECK(!load_image_from_memory(std::vector<uint8_t>(h.begin(), h.end()), bad, &err));
  CHECK(err.find("checksum") != std::string::npos);
  std::vector<uint8_t> coff(64, 0); coff[0] = 0xC2;
  Image c;
  CHECK(!load_image_from_memory(coff, c, &err));
  CHECK(err.find("COFF") != std::string::npos);
  // segment outside flash/SRAM is rejected with a clear message
  Flash f;
  Image far; far.segments.push_back({0x08000000, {1, 2, 3, 4}, "text"});
  CHECK(!program_image(f, far, "sectors", false, nullptr, &err));
  CHECK(err.find("outside flash") != std::string::npos);
}

// ------------------------------------------------------- flash folder/state --
TEST(flash_dir_persistence_across_power_cycles) {
  const fs::path dir = fs::temp_directory_path() / "dt_tm4c123_flashdir_test";
  fs::remove_all(dir);
  fs::create_directories(dir);
  fs::copy_file(kData + "/memtest.elf", dir / "memtest.out");
  FlashDirConfig cfg;
  cfg.dir = dir.string();
  {
    Flash f; Eeprom e;
    PowerOnResult r = flash_power_on(f, e, cfg);
    CHECK(r.ok);
    CHECK(r.reprogrammed);
    CHECK(r.image.format == ImageFormat::Elf);
    CHECK_EQ(word(f, 4), 0x319u);                // reset vector
    double t = 0;
    program(f, 0x3FC00, 0x13579BDF, t);          // firmware writes flash at run time
    e.reg_write(ee::EERDWR, 0xFEED, t);          // and EEPROM
    f.reg_write(fc::FMD, 0xFFFFFFFE, t);         // and commits USER_REG0
    f.reg_write(fc::FMA, fc::COMT_USERREG0, t);
    f.reg_write(fc::FMC, 0xA4420000u | fc::FMC_COMT, t);
    f.advance(t + 1);
  }
  {
    Flash f; Eeprom e;
    PowerOnResult r = flash_power_on(f, e, cfg);
    CHECK(r.ok);
    CHECK(!r.reprogrammed);                      // same file: saved array used
    CHECK_EQ(word(f, 0x3FC00), 0x13579BDFu);
    CHECK_EQ(e.word(0), 0xFEEDu);
    f.reset(false);
    uint32_t u = 0; f.nv_read(nv::USERREG0, u);
    CHECK_EQ(u, 0xFFFFFFFEu);
  }
  {  // new firmware: only the touched 1 KB blocks are reprogrammed, EEPROM kept
    std::ifstream in(kData + "/memtest.elf", std::ios::binary);
    std::vector<char> c((std::istreambuf_iterator<char>(in)), {});
    c.push_back(0);                              // different file, same load content
    std::ofstream(dir / "memtest.out", std::ios::binary | std::ios::trunc).write(c.data(), c.size());
    Flash f; Eeprom e;
    PowerOnResult r = flash_power_on(f, e, cfg);
    CHECK(r.ok);
    CHECK(r.reprogrammed);
    CHECK_EQ(word(f, 0x3FC00), 0x13579BDFu);     // untouched block kept
    CHECK_EQ(e.word(0), 0xFEEDu);
  }
  {  // two firmware files of the same kind -> clear error
    fs::copy_file(kData + "/memtest.elf", dir / "other.elf");
    Flash f; Eeprom e;
    PowerOnResult r = flash_power_on(f, e, cfg);
    CHECK(!r.ok);
    CHECK(r.error.find("several ELF") != std::string::npos);
  }
  fs::remove_all(dir);
}

int main() { return mt::run_all(); }
