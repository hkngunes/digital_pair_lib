// SPDX-License-Identifier: Apache-2.0
// TMS320F28388D CM subsystem (see cm.hpp). Assumptions [A-CM*] in ../DOGRULAMA_NOTLARI.md.
#include "dt/soc/f28388d/cm.hpp"

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <filesystem>

#include "dt/soc/tm4c123/memory/image.hpp"

namespace dt::soc::f28388d {

namespace fs = std::filesystem;
namespace m4 = dt::cpu::cortex_m4f;
namespace img = dt::soc::tm4c123::memory;
using namespace cm_map;

struct Cm::ImageInfo {
  img::Image image;
};

namespace {
constexpr uint32_t kRomDefaultIsr = 0x200;   // boot ROM model: default handler "b ." [A-CMB4]
constexpr uint64_t kPsPerS = 1000000000000ull;

// Peripheral windows of hw_memmap.h that only keep what is written (name, base, size).
struct Win { const char* name; uint32_t base, size; };
const Win kStorage[] = {
    {"ssi0", 0x40008000, 0x1000},      {"i2c0", 0x40020000, 0x1000},     {"gcrc", 0x40040000, 0x1000},
    {"aes", 0x4004A000, 0xC00},        {"aesw", 0x4004AC00, 0x400},      {"usb0", 0x40050000, 0x1000},
    {"cana", 0x40070000, 0x4000},      {"canb", 0x40074000, 0x4000},     {"mcan", 0x40078000, 0x5000},
    {"wd", 0x40080000, 0x1000},        {"nmi", 0x40081000, 0x1000},      {"gpiodata", 0x40083000, 0x200},
    {"cputimer", 0x40084000, 0x100},   {"dcsm", 0x40085000, 0x1000},     {"esc_ss", 0x400AFC00, 0x400},
    {"emac", 0x400C0000, 0x2000},      {"emac_ss", 0x400C2000, 0x1000},  {"mpu_dma_eth", 0x400CC000, 0x2000},
    {"flash0ctrl", 0x400FA000, 0x600}, {"flash0ecc", 0x400FA600, 0xA00}, {"cmsysctl", 0x400FC000, 0x1000},
    {"ipc_cm_cpu2", 0x400FD080, 0xF80},{"cmmemcfg", 0x400FE000, 0x400},  {"cmmemoryerror", 0x400FE400, 0x400},
    {"cmmemdiagerror", 0x400FE800, 0x800}, {"udma", 0x400FF000, 0x1000}};

void put32(std::vector<uint8_t>& m, uint32_t off, uint32_t v) {
  for (unsigned i = 0; i < 4; ++i) m[off + i] = uint8_t(v >> (8 * i));
}
}  // namespace

std::string Cm::hex32(uint32_t v) {
  char b[16];
  std::snprintf(b, sizeof b, "0x%08x", v);
  return b;
}

Cm::Cm(CmConfig cfg) : cfg_(std::move(cfg)), image_(std::make_unique<ImageInfo>()) {
  sh_ = cfg_.shared;
  if (!sh_) {
    own_shared_ = std::make_unique<SharedC28x>();
    sh_ = own_shared_.get();
  }
  rom_.assign(kBootRomSize, 0xFF);
  flash_.assign(kFlashSize, 0xFF);          // erased flash
  cram_.assign(kCRamSize, 0);
  sram_.assign(kSRamSize, 0);
  cpu2_to_cm_.assign(kMsgBytes, 0);
  cm_to_cpu2_.assign(kMsgBytes, 0);
  build_map();
  init_rom();

  m4::Config c;
  c.cpuid = cfg_.cpuid;
  c.num_irq = kNumIrq;          // NUM_INTERRUPTS 80 (driverlib_cm hw_ints.h)
  c.prio_bits = 3;              // NUM_PRIORITY_BITS 3
  c.fpu = false;                // CM: no FPU (C2000Ware CM projects use float_support=none)
  c.mpu = true;
  c.mpu_regions = 8;            // [A-CMC1]
  c.systick_ref_hz = hz_;       // [A-CMC2]
  c.bitband = true;             // [A-CMM2]
  core_ = std::make_unique<m4::Core>(c, *this);
  core_->set_cpu_hz(hz_);
  core_->trace_instructions = cfg_.trace;
  core_->time_now_s = [this] { return double(cur_ps()) / double(kPsPerS); };
  core_->on_sysresetreq = [this] {
    // AIRCR.SYSRESETREQ: CM-only reset through the boot ROM again, after the instruction [A-CMR4]
    sysresetreq_ = true;
    core_->end_run();
  };

  dt::soc::tm4c123::uart::Config uc;
  uc.index = 0;
  uc.flow_control = false;
  uc.sysclk_hz = hz_;
  uart_ = std::make_unique<dt::soc::tm4c123::uart::Core>(uc);
  uart_->publisher().set_source("f28388d_cm_uart0");
  uart_->on_irq = [this](bool lv) { core_->set_irq(kIrqUart0, lv); };
  uart_->on_tx_frame = [this](const dt::serial::SerialFrame& f, uint64_t) {
    if (on_uart_tx) on_uart_tx(f);
  };

  ipc_view_ = std::make_unique<IpcCmView>(sh_->cm_ipc);
  ipc_view_->pump = &sh_->ipc.pump;      // one flash pump semaphore [A-CMI3]
  ipc_view_->on_denied_write = [this](const std::string& r) {
    if (reported_.insert("ipc_denied:" + r).second)
      emit("ipc_write_denied", {{"register", r}, {"pc", hex32(core_->r(15))}});
  };
  sh_->cm_ipc.on_flags = [this] { update_ipc_irqs(); };
  uart_->reset(0);
}

Cm::~Cm() {
  if (sh_ && sh_->cm_ipc.on_flags) sh_->cm_ipc.on_flags = nullptr;
}

void Cm::build_map() {
  auto add = [this](const char* n, uint32_t base, std::vector<uint8_t>& m, bool w) {
    regions_.push_back(Region{n, base, uint32_t(m.size()), m.data(), w});
  };
  add("boot_rom", kBootRom, rom_, false);
  add("flash", kFlash, flash_, false);
  add("c_ram", kCRam, cram_, true);
  add("s_ram", kSRam, sram_, true);
  // CPU1<->CM message RAMs: the C28x 16-bit words seen as bytes (little endian) [A-CMM1]
  regions_.push_back(Region{"cpu1_to_cm_msg", kCpu1ToCm, kMsgBytes,
                            reinterpret_cast<uint8_t*>(sh_->cpu1_to_cm.data()), false});
  regions_.push_back(Region{"cm_to_cpu1_msg", kCmToCpu1, kMsgBytes,
                            reinterpret_cast<uint8_t*>(sh_->cm_to_cpu1.data()), true});
  add("cpu2_to_cm_msg", kCpu2ToCm, cpu2_to_cm_, false);
  add("cm_to_cpu2_msg", kCmToCpu2, cm_to_cpu2_, true);
  for (const Win& w : kStorage) storage_.push_back(Storage{w.name, w.base, w.size, {}, false});
}

// Boot ROM model: a vector table at 0 (SP = top of BOOT_RSVD, reset = boot entry, every other
// vector -> "b ." at 0x200) [A-CMB4]. The boot itself is done in C++ (decode_boot).
void Cm::init_rom() {
  std::fill(rom_.begin(), rom_.end(), 0xFF);
  put32(rom_, 0, kBootSp);
  put32(rom_, 4, kRomDefaultIsr | 1);
  for (unsigned v = 2; v < 16 + kNumIrq; ++v) put32(rom_, 4 * v, kRomDefaultIsr | 1);
  rom_[kRomDefaultIsr] = 0xFE;           // b . (0xE7FE)
  rom_[kRomDefaultIsr + 1] = 0xE7;
}

void Cm::set_event_sink(dt::obs::EventSink s) {
  sink_ = s;
  if (!s) {
    core_->event_sink = nullptr;
    uart_->publisher().set_local_sink(nullptr);
    return;
  }
  core_->event_sink = [s](const dt::obs::Event& e) {
    dt::obs::Event x = e;
    x.source = "f28388d_cm_m4";
    s(x);
  };
  uart_->publisher().set_local_sink(s);
}

void Cm::emit(const std::string& type, std::map<std::string, std::string> data) {
  if (!sink_) return;
  sink_(dt::obs::Event{double(cur_ps()) / double(kPsPerS), "f28388d_cm", type, std::move(data)});
}

// ---------------------------------------------------------------- firmware
bool Cm::load_bytes(uint32_t addr, const std::vector<uint8_t>& bytes) {
  for (size_t i = 0; i < bytes.size();) {
    Region* r = find(uint32_t(addr + i), 1);
    if (!r) return false;
    const uint32_t off = uint32_t(addr + i - r->base);
    const size_t n = std::min<size_t>(bytes.size() - i, r->size - off);
    std::memcpy(r->mem + off, bytes.data() + i, n);
    i += n;
  }
  core_->invalidate_dmi();
  return true;
}

bool Cm::load_file(const std::string& path, std::string* err) {
  img::Image im;
  std::string e;
  if (!img::load_image(path, im, &e, kFlash)) {
    if (err) *err = e;
    return false;
  }
  for (const img::Segment& s : im.segments) {
    if (s.data.empty()) continue;
    Region* r = find(s.addr, 1);
    if (!r || (r->name != "flash" && !r->writable) || s.addr + s.data.size() > r->base + r->size) {
      if (err) *err = "segment " + (s.name.empty() ? std::string("?") : s.name) + " at " + hex32(s.addr) +
                      " is outside the CM flash and RAM";
      return false;
    }
    if (r->name != "flash")
      emit("ram_segment_loaded", {{"addr", hex32(s.addr)}, {"bytes", std::to_string(s.data.size())}});
    load_bytes(s.addr, s.data);
  }
  im.symbols.finalize();
  image_->image = std::move(im);
  emit("firmware_loaded", {{"file", path}, {"entry", image_->image.entry ? hex32(*image_->image.entry) : "-"}});
  return true;
}

bool Cm::power_on(std::string* err) {
  std::fill(flash_.begin(), flash_.end(), 0xFF);
  bool ok = true;
  std::string file = cfg_.firmware;
  if (file.empty() && !cfg_.flash_dir.empty()) {
    // Same choice as the TM4C flash folder: the only ELF (.out/.elf/.axf), else the only other
    // image file; several of a kind is an error [A-CMF1].
    std::error_code ec;
    std::vector<std::string> elf, other;
    if (fs::is_directory(cfg_.flash_dir, ec)) {
      for (auto& d : fs::directory_iterator(cfg_.flash_dir, ec)) {
        if (!d.is_regular_file()) continue;
        const std::string name = d.path().filename().string();
        if (name.empty() || name[0] == '.') continue;
        std::string ext = d.path().extension().string();
        std::transform(ext.begin(), ext.end(), ext.begin(), ::tolower);
        if (ext == ".out" || ext == ".elf" || ext == ".axf") elf.push_back(d.path().string());
        else if (ext == ".bin" || ext == ".hex" || ext == ".ihex" || ext == ".s19" || ext == ".srec" || ext == ".txt")
          other.push_back(d.path().string());
      }
    }
    std::vector<std::string>& pick = elf.empty() ? other : elf;
    if (pick.size() == 1) file = pick[0];
    else if (pick.size() > 1) {
      if (err) *err = "several firmware files in '" + cfg_.flash_dir + "'";
      ok = false;
    } else {
      if (err) *err = "no firmware in '" + cfg_.flash_dir + "'";
      ok = false;
    }
  } else if (file.empty()) {
    if (err) *err = "no CM flash folder";
    ok = false;
  }
  if (ok && !load_file(file, err)) ok = false;
  device_reset();
  emit("power_on", {{"firmware", ok ? file : "-"}});
  return ok;
}

std::string Cm::symbol_at(uint32_t addr) const { return image_->image.symbols.describe(addr); }

bool Cm::symbol_addr(const std::string& name, uint32_t& addr) const {
  auto s = image_->image.symbols.by_name(name);
  if (!s) return false;
  addr = s->addr;
  return true;
}

// ---------------------------------------------------------------- reset and boot
void Cm::reset_regs() {
  uart_->reset(now_);
  ipc_view_->reset();
  for (auto& s : storage_) s.regs.clear();
  irq_lines_ = 0;
  for (unsigned n = 0; n < 8; ++n) core_->set_irq(kIrqCpu1Ipc0 + n, false);
  update_ipc_irqs();
}

void Cm::device_reset() {
  hold();
  reset_regs();
}

void Cm::hold() {
  if (state_ != State::Held) emit("cm_reset", {{"state", "held"}});
  state_ = State::Held;
  boot_kind_ = "held";
}

void Cm::release() {
  if (state_ != State::Held) return;
  emit("cm_reset", {{"state", "released"}});
  reset_regs();   // CM peripherals to reset values; IPC registers stay (device reset only) [A-CMR4]
  if (cfg_.boot == "debugger") {
    const uint32_t e = image_->image.entry ? *image_->image.entry : kFlash;
    boot_kind_ = "debugger";
    start_core(e, "debugger");
    return;
  }
  state_ = State::BootWait;
  boot_kind_ = "wait";
  poll_boot();
}

bool Cm::decode_boot(uint32_t& entry) {
  const uint32_t m = sh_->cm_ipc.bootmode;
  if ((m >> 24) != 0x5A || !(sh_->cm_ipc.flags(0) & 1)) return false;   // BOOT_KEY, flag 0 [A-CMB1]
  const uint32_t mode = m & 0xFF;
  switch (mode) {
    case 0x03: case 0x0A: entry = kSector[0]; boot_kind_ = "flash"; break;    // sector 0
    case 0x23: case 0x2A: entry = kSector[4]; boot_kind_ = "flash"; break;    // sector 4
    case 0x43: case 0x4A: entry = kSector[8]; boot_kind_ = "flash"; break;    // sector 8
    case 0x63: case 0x6A: entry = kSector[13]; boot_kind_ = "flash"; break;   // sector 13
    case 0x05: entry = kS0Entry; boot_kind_ = "s0ram"; break;
    case 0x0C: {   // copy N x 100 16-bit words of the CPU1->CM message RAM to S0RAM [A-CMB3]
      const uint32_t words = std::min<uint32_t>(((m >> 16) & 0xF) * 100, kMsgBytes / 2);
      std::memcpy(&sram_[kS0Entry - kSRam], sh_->cpu1_to_cm.data(), words * 2);
      core_->invalidate_dmi();
      entry = kS0Entry;
      boot_kind_ = "msgram_copy";
      break;
    }
    default:
      if (boot_kind_ != "unknown")
        emit("boot_mode_not_modelled", {{"mode", hex32(mode)}, {"note", "CM boot ROM waits"}});
      boot_kind_ = "unknown";
      return false;
  }
  sh_->cm_ipc.ack_flags(1, 1);   // the boot ROM acknowledges IPC flag 0 [A-CMB2]
  emit("cm_boot", {{"bootmode", hex32(m)}, {"kind", boot_kind_}, {"entry", hex32(entry)},
                   {"freq_mhz", std::to_string((m >> 8) & 0xFF)}});
  return true;
}

bool Cm::poll_boot() {
  if (state_ != State::BootWait) return false;
  uint32_t entry = 0;
  if (!decode_boot(entry)) return false;
  start_core(entry, "ipc");
  return true;
}

void Cm::start_core(uint32_t entry, const std::string& why) {
  put32(rom_, 4, entry | 1);     // the boot ROM model "jumps": reset vector = entry (Thumb)
  core_->invalidate_dmi();
  core_->reset();                // SP = 0x20000800, PC = entry, VTOR = 0 (boot ROM table)
  put32(rom_, 4, kRomDefaultIsr | 1);
  state_ = State::Running;
  emit("boot", {{"mode", why}, {"entry", hex32(entry)}});
}

// ---------------------------------------------------------------- clock and time
void Cm::set_clock_hz(double hz) {
  if (hz <= 0) hz = 1;
  if (hz == hz_) return;
  hz_ = hz;
  cycle_ps_ = double(kPsPerS) / hz;
  core_->set_cpu_hz(hz);
  uart_->set_sysclk_hz(hz, cur_ps());   // UART clock = CMCLK (driverlib_cm UART_CLK_FREQ)
  emit("cmclk", {{"hz", std::to_string(hz)}});
}

uint64_t Cm::cur_ps() const {
  if (!in_run_) return now_;
  return run_t0_ + uint64_t(double(core_->cycle_count() - run_c0_) * cycle_ps_);
}

void Cm::uart_advance(uint64_t t) {
  for (int guard = 0; guard < 100000; ++guard) {
    const uint64_t d = uart_->next_deadline();
    if (d > t) return;
    uart_->advance(d);
  }
}

void Cm::skip_to(uint64_t ps) {
  if (ps <= now_) return;
  uart_advance(ps);
  now_ = ps;
}

uint64_t Cm::run_for(uint64_t ps) {
  const uint64_t start = now_, end = now_ + ps;
  while (now_ < end) {
    if (state_ == State::BootWait) poll_boot();
    if (state_ != State::Running) {
      uart_advance(end);
      now_ = end;
      break;
    }
    uint64_t lim = end;
    const uint64_t dl = uart_->next_deadline();
    if (dl <= now_) { uart_advance(now_); continue; }
    if (dl < lim) lim = dl;
    const uint64_t cycles = std::max<uint64_t>(1, uint64_t(double(lim - now_) / cycle_ps_ + 0.999999));
    run_t0_ = now_;
    run_c0_ = core_->cycle_count();
    in_run_ = true;
    uint64_t used = 0;
    const bool was_halted = core_->debug_halted();
    switch (core_->state()) {
      case m4::State::Running:
        used = core_->run(cycles);
        break;
      case m4::State::Sleeping: {
        if (core_->debug_take_halt()) break;
        used = std::min(cycles, core_->cycles_until_timer_event());
        core_->advance_idle(used);
        break;
      }
      case m4::State::Lockup:
      case m4::State::Halted:
        in_run_ = false;
        state_ = State::Stopped;
        emit("cm_stopped", {{"pc", hex32(core_->r(15))}, {"reason", core_->state() == m4::State::Lockup ? "lockup" : "halted"}});
        continue;
    }
    in_run_ = false;
    const bool halts = !was_halted && core_->debug_halted();   // the debugger halted it now
    now_ = used || halts ? run_t0_ + uint64_t(double(used) * cycle_ps_) : lim;   // halted: time passes
    uart_advance(now_);
    if (sysresetreq_) {
      sysresetreq_ = false;
      emit("cm_sysresetreq", {});
      hold();
      release();
    }
    if (halts) break;   // return at that instruction (F28388d::on_debug_halt); the next call goes on
  }
  return now_ - start;
}

// ---------------------------------------------------------------- interrupts
// CPU1 -> CM IPC flags 0-7: interrupt lines at the flag level [A-CMI1]
void Cm::update_ipc_irqs() {
  const uint32_t lv = sh_->cm_ipc.flags(0) & 0xFF;
  const uint32_t ch = lv ^ irq_lines_;
  irq_lines_ = lv;
  for (unsigned n = 0; n < 8; ++n)
    if (ch >> n & 1) core_->set_irq(kIrqCpu1Ipc0 + n, lv >> n & 1);
}

// ---------------------------------------------------------------- UART line
void Cm::uart_receive(const dt::serial::SerialFrame& f) {
  uart_advance(cur_ps());
  uart_->receive_frame(f, cur_ps());
}

void Cm::uart_receive_char(uint8_t c) {
  dt::serial::SerialFrame f;
  f.data = c;
  f.data_bits = uint8_t(uart_->word_bits());
  f.stop_bits = 1;
  f.bit_time_s = uart_->bit_time_s();
  uart_receive(f);
}

// ---------------------------------------------------------------- bus
Cm::Region* Cm::find(uint32_t addr, unsigned size) {
  for (Region& r : regions_)
    if (addr >= r.base && uint64_t(addr) + size <= uint64_t(r.base) + r.size) return &r;
  return nullptr;
}

Cm::Storage* Cm::find_storage(uint32_t addr) {
  for (Storage& s : storage_)
    if (addr >= s.base && addr < s.base + s.size) return &s;
  return nullptr;
}

uint8_t* Cm::direct(uint32_t addr, bool for_write, uint32_t& start, uint32_t& end) {
  Region* r = find(addr, 1);
  if (!r || (for_write && !r->writable)) return nullptr;
  start = r->base;
  end = r->base + r->size - 1;
  return r->mem;
}

bool Cm::periph_read(uint32_t addr, unsigned size, uint32_t& v, bool debug) {
  const uint32_t al = addr & ~3u, sh = 8 * (addr & 3);
  uint32_t w = 0;
  if (al >= kUart0 && al < kUart0 + 0x1000) {
    const uint32_t off = al - kUart0;
    if (off == 0xFC8) w = 0;                       // no UARTCC on the CM [A-CMU1]
    else if (debug) w = uart_->peek(off);
    else {
      uart_advance(cur_ps());
      w = uart_->read(off, cur_ps());
    }
  } else if (al >= kIpcCpu1 && al < kIpcCpu1 + kIpcCpu1Size) {
    w = ipc_view_->read(al - kIpcCpu1, debug);
  } else if (Storage* s = find_storage(al)) {
    if (!cfg_.unmodelled_as_storage && !debug) return false;
    if (!s->reported && !debug) {
      s->reported = true;
      emit("unmodelled_peripheral", {{"name", s->name}, {"addr", hex32(addr)}, {"pc", hex32(core_->r(15))}});
    }
    auto it = s->regs.find(al - s->base);
    w = it == s->regs.end() ? 0 : it->second;
  } else {
    return false;
  }
  v = w >> sh;
  if (size < 4) v &= (1u << (8 * size)) - 1;
  return true;
}

bool Cm::periph_write(uint32_t addr, unsigned size, uint32_t v, bool debug) {
  const uint32_t al = addr & ~3u, sh = 8 * (addr & 3);
  uint32_t w = v << sh;
  if (size < 4) {   // sub-word write: merge into the current value (storage) / as is (registers)
    const uint32_t mask = ((size == 1 ? 0xFFu : 0xFFFFu) << sh);
    uint32_t old = 0;
    if (Storage* s = find_storage(al)) {
      auto it = s->regs.find(al - s->base);
      old = it == s->regs.end() ? 0 : it->second;
    }
    w = (old & ~mask) | (w & mask);
  }
  if (al >= kUart0 && al < kUart0 + 0x1000) {
    const uint32_t off = al - kUart0;
    if (off == 0xFC8) return true;                 // [A-CMU1]
    uart_advance(cur_ps());
    uart_->write(off, w, cur_ps());
    core_->end_run();                              // new UART deadline: let run_for see it
    return true;
  }
  if (al >= kIpcCpu1 && al < kIpcCpu1 + kIpcCpu1Size) {
    ipc_view_->write(al - kIpcCpu1, w, debug);
    core_->end_run();                              // CPU1 may be waiting for this
    return true;
  }
  if (Storage* s = find_storage(al)) {
    if (!cfg_.unmodelled_as_storage && !debug) return false;
    if (!s->reported && !debug) {
      s->reported = true;
      emit("unmodelled_peripheral", {{"name", s->name}, {"addr", hex32(addr)}, {"pc", hex32(core_->r(15))}});
    }
    s->regs[al - s->base] = w;
    return true;
  }
  return false;
}

bool Cm::read(uint32_t addr, unsigned size, uint32_t& value, const m4::MemAttrs& a) {
  if (Region* r = find(addr, size)) {
    const uint8_t* p = r->mem + (addr - r->base);
    value = 0;
    for (unsigned i = 0; i < size; ++i) value |= uint32_t(p[i]) << (8 * i);
    return true;
  }
  if (periph_read(addr, size, value, a.debug)) return true;
  if (!a.debug && reported_.insert("bus_error:" + hex32(addr & ~0xFFFu)).second)
    emit("bus_error", {{"addr", hex32(addr)}, {"access", "read"}, {"pc", hex32(core_->r(15))}});
  return false;
}

bool Cm::write(uint32_t addr, unsigned size, uint32_t value, const m4::MemAttrs& a) {
  if (Region* r = find(addr, size)) {
    if (!r->writable && !a.debug) {
      // ROM, flash (no flash API in the model), CPU1->CM / CPU2->CM message RAM: no effect [A-CMF2]
      if (reported_.insert("ro:" + r->name).second)
        emit("ram_write_denied", {{"region", r->name}, {"addr", hex32(addr)}, {"pc", hex32(core_->r(15))}});
      return true;
    }
    uint8_t* p = r->mem + (addr - r->base);
    for (unsigned i = 0; i < size; ++i) p[i] = uint8_t(value >> (8 * i));
    return true;
  }
  if (periph_write(addr, size, value, a.debug)) return true;
  if (!a.debug && reported_.insert("bus_error:" + hex32(addr & ~0xFFFu)).second)
    emit("bus_error", {{"addr", hex32(addr)}, {"access", "write"}, {"pc", hex32(core_->r(15))}});
  return false;
}

bool Cm::peek32(uint32_t addr, uint32_t& v) { return core_->debug_read(addr, 4, v); }
bool Cm::poke32(uint32_t addr, uint32_t v) {
  const bool ok = core_->debug_write(addr, 4, v);
  core_->invalidate_dmi();
  return ok;
}

}  // namespace dt::soc::f28388d
