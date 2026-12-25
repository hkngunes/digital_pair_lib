// SPDX-License-Identifier: Apache-2.0
// Shared C2000 device frame: CPU bus, frame table, flash folder, boot ROM frame, time loop.
#include "dt/soc/c2000/device_base.hpp"

#include <algorithm>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iterator>

namespace dt::soc::c2000 {

namespace fs = std::filesystem;
using dt::cpu::c28x::Access;
using dt::cpu::c28x::AccessKind;
using dt::cpu::c28x::StopReason;

std::string DeviceBase::hex32(uint32_t v) {
  char b[16];
  std::snprintf(b, sizeof b, "0x%06x", v);
  return b;
}

static uint64_t fnv1a(const std::vector<uint8_t>& d) {
  uint64_t h = 1469598103934665603ull;
  for (uint8_t c : d) { h ^= c; h *= 1099511628211ull; }
  return h;
}

DeviceBase::DeviceBase(const CommonConfig& cfg, DeviceInfo info)
    : ccfg_(cfg), info_(std::move(info)), flash_(info_.flash_size, 0xFFFF) {
  dt::cpu::c28x::Config cc;
  cc.fpu32 = ccfg_.fpu32;
  cc.fpu64 = ccfg_.fpu64;
  cc.trace = ccfg_.trace;
  cpu_ = std::make_unique<dt::cpu::c28x::Core>(*this, cc);
  cpu_->set_time_source([this] { return now_s(); });
  cpu_->set_symbolizer([this](uint32_t a) { return has_image_ ? image_.symbolize(a) : std::string(); });
  cpu_->set_estop_handler([this](dt::cpu::c28x::Core& c) {
    if (ccfg_.stop_on_estop) c.halt();
  });
}

DeviceBase::~DeviceBase() {
  if (flash_dirty_ && ccfg_.persist_flash && !ccfg_.flash_dir.empty()) save_flash_state(nullptr);
}

void DeviceBase::set_event_sink(dt::obs::EventSink s) {
  sink_ = s;
  cpu_->set_event_sink(std::move(s));
}

void DeviceBase::emit(const std::string& type, std::map<std::string, std::string> data) {
  if (!sink_) return;
  sink_(dt::obs::Event{now_s(), info_.event_source, type, std::move(data)});
}

void DeviceBase::protected_write(const std::string& reg) {
  if (reported_.insert("eallow:" + reg).second)
    emit("eallow_violation", {{"register", reg}, {"pc", hex32(cpu_->regs().pc)}});
}

// ---------------------------------------------------------------- building the map
std::vector<uint16_t>& DeviceBase::add_ram(std::string name, uint32_t base, uint32_t size) {
  auto r = std::make_unique<MemRegion>();
  r->name = std::move(name);
  r->base = base;
  r->size = size;
  r->data.assign(size, 0);
  rams_.push_back(std::move(r));
  return rams_.back()->data;
}

std::vector<uint16_t>& DeviceBase::add_rom(std::string name, uint32_t base, uint32_t size, bool debug_write) {
  auto r = std::make_unique<MemRegion>();
  r->name = std::move(name);
  r->base = base;
  r->size = size;
  r->rom = true;
  r->debug_write = debug_write;
  r->data.assign(size, 0xFFFF);
  roms_.push_back(std::move(r));
  return roms_.back()->data;
}

void DeviceBase::add_shared_ram(std::string name, uint32_t base, uint32_t size, uint16_t* mem,
                                std::function<bool(uint32_t)> writable) {
  auto r = std::make_unique<MemRegion>();
  r->name = std::move(name);
  r->base = base;
  r->size = size;
  r->ext = mem;
  r->writable = std::move(writable);
  rams_.push_back(std::move(r));
}

void DeviceBase::add_frame(uint32_t base, uint32_t size, Peripheral* p, bool notify) {
  frames_[base] = Frame{base, size, p, notify};
}

StorageFrame* DeviceBase::add_storage(uint32_t base, uint32_t size, const char* name) {
  storage_.push_back(std::make_unique<StorageFrame>(name, size));
  add_frame(base, size, storage_.back().get());
  return storage_.back().get();
}

void DeviceBase::add_ext_window(uint32_t lo, uint32_t hi, ExtMem* hook, const char* name) {
  ext_.push_back(ExtWindow{lo, hi, hook, name, nullptr});
}

void DeviceBase::add_ext_bus(uint32_t lo, uint32_t hi, ExtBus bus, const char* name) {
  ext_.push_back(ExtWindow{lo, hi, nullptr, name, std::move(bus)});
}

bool DeviceBase::ext_bus_access(ExtWindow& w, uint32_t a, uint16_t& v, const ExtAccess& x) {
  uint64_t t = 0;
  const bool ok = w.bus(a, v, x, t);
  if (!x.debug) stall_ += t;
  return ok;
}

DeviceBase::Frame* DeviceBase::find_frame(uint32_t a) {
  auto it = frames_.upper_bound(a);
  if (it == frames_.begin()) return nullptr;
  --it;
  if (a < it->second.base + it->second.size) return &it->second;
  return nullptr;
}

uint16_t* DeviceBase::ram_ptr(uint32_t a) {
  for (auto& r : rams_)
    if (r->contains(a)) return r->at(a);
  return nullptr;
}

// ---------------------------------------------------------------- CPU bus
bool DeviceBase::periph_read(Frame& f, uint32_t a, uint16_t& v, bool debug, bool eallow) {
  const uint32_t off = a - f.base;
  if (!debug) sync();
  BusCtx c{eallow, debug};
  if (auto* s = dynamic_cast<StorageFrame*>(f.p)) {
    if (!ccfg_.unmodelled_as_storage && !s->always_on) return false;
    if (!debug && !s->reported) {
      s->reported = true;
      emit("unmodelled_peripheral", {{"frame", s->kind()}, {"address", hex32(a)}, {"access", "read"}});
    }
  }
  v = f.p->read(off, c);
  return true;
}

bool DeviceBase::periph_write(Frame& f, uint32_t a, uint16_t v, bool eallow) {
  const uint32_t off = a - f.base;
  sync();
  BusCtx c{eallow, false};
  if (!f.notify) {
    f.p->write(off, v, c);
    return true;
  }
  if (auto* s = dynamic_cast<StorageFrame*>(f.p)) {
    if (storage_write_hook(*s, off, v, eallow)) return true;
    if (!ccfg_.unmodelled_as_storage && !s->always_on) return false;
    if (!s->reported) {
      s->reported = true;
      emit("unmodelled_peripheral", {{"frame", s->kind()}, {"address", hex32(a)}, {"access", "write"}});
    }
  }
  f.p->write(off, v, c);
  after_periph_write(f.p);
  schedule();
  return true;
}

bool DeviceBase::read16(uint32_t a, uint16_t& v, Access acc) {
  const bool debug = acc.kind == AccessKind::Debug;
  if (uint16_t* p = ram_ptr(a)) { v = *p; return true; }
  if (in_flash(a)) { v = flash_[a - info_.flash_base]; return true; }
  for (auto& r : roms_)
    if (r->contains(a)) { v = r->data[a - r->base]; return true; }
  if (Frame* f = find_frame(a)) return periph_read(*f, a, v, debug, acc.eallow);
  for (auto& w : ext_) {
    if (a < w.lo || a >= w.hi) continue;
    if (w.bus) return ext_bus_access(w, a, v, ExtAccess{false, acc.kind == AccessKind::Fetch, debug});
    ExtMem& h = *w.hook;
    if (debug && !h) { v = 0xFFFF; return true; }
    if (h) return h(a, v, false);
    if (reported_.insert(w.name).second) emit("emif_unconnected", {{"emif", w.name}, {"address", hex32(a)}});
    v = 0xFFFF;
    return true;
  }
  if (debug) { v = 0; return true; }
  return false;
}

bool DeviceBase::write16(uint32_t a, uint16_t v, Access acc) {
  if (acc.kind == AccessKind::Debug) { poke(a, v); return true; }
  for (auto& r : rams_) {
    if (!r->contains(a)) continue;
    if (r->writable && !r->writable(a)) {
      if (reported_.insert("ram_write_denied:" + r->name).second)
        emit("ram_write_denied", {{"region", r->name}, {"address", hex32(a)}, {"pc", hex32(cpu_->regs().pc)}});
      return true;
    }
    *r->at(a) = v;
    return true;
  }
  if (in_flash(a)) {
    // The flash array is not writable by CPU stores (only through the flash state machine).
    if (reported_.insert("flash_store").second)
      emit("flash_store_ignored", {{"address", hex32(a)}, {"pc", hex32(cpu_->regs().pc)}});
    return true;
  }
  for (auto& r : roms_)
    if (r->contains(a)) return true;   // ROM/OTP: writes have no effect
  if (Frame* f = find_frame(a)) return periph_write(*f, a, v, acc.eallow);
  for (auto& w : ext_) {
    if (a < w.lo || a >= w.hi) continue;
    if (w.bus) return ext_bus_access(w, a, v, ExtAccess{true, false, false});
    if (*w.hook) return (*w.hook)(a, v, true);
    if (reported_.insert(w.name).second) emit("emif_unconnected", {{"emif", w.name}, {"address", hex32(a)}});
    return true;
  }
  return false;
}

bool DeviceBase::read32(uint32_t a, uint32_t& v, Access acc) {
  if (acc.kind == AccessKind::Vector) {
    const unsigned vec = acc.vector;
    if (vec != 0 && vector_pie_ && vector_pie_->enabled()) {
      sync();
      v = vector_pie_->vector_fetch(vec);   // ENPIE=1: every vector but RESET comes from the PIE
      return true;
    }
    uint16_t lo = 0, hi = 0;
    read16(a, lo, acc);
    read16(a + 1, hi, acc);
    v = (uint32_t(hi) << 16) | lo;
    if (vec != 0 && v == info_.default_isr)
      emit("unhandled_interrupt", {{"vector", std::to_string(vec)}, {"note", "PIE disabled: boot ROM default ISR"}});
    return true;
  }
  uint16_t lo = 0, hi = 0;
  if (!read16(a, lo, acc) || !read16(a + 1, hi, acc)) return false;
  v = (uint32_t(hi) << 16) | lo;
  return true;
}

uint16_t DeviceBase::peek(uint32_t a) {
  uint16_t v = 0;
  read16(a, v, Access{AccessKind::Debug, 0, false});
  return v;
}

void DeviceBase::poke(uint32_t a, uint16_t v) {
  if (uint16_t* p = ram_ptr(a)) { *p = v; return; }
  if (in_flash(a)) { flash_[a - info_.flash_base] = v; flash_dirty_ = true; return; }
  for (auto& r : roms_) {
    if (!r->contains(a)) continue;
    if (r->debug_write) r->data[a - r->base] = v;
    return;
  }
  if (Frame* f = find_frame(a)) {
    BusCtx c{true, true};
    f->p->write(a - f->base, v, c);
    return;
  }
  for (auto& w : ext_)
    if (w.bus && a >= w.lo && a < w.hi) { ext_bus_access(w, a, v, ExtAccess{true, false, true}); return; }
}

// ---------------------------------------------------------------- flash
void DeviceBase::flash_program(uint32_t a, const uint16_t* w, size_t n) {
  for (size_t i = 0; i < n; ++i) {
    const uint32_t x = a + uint32_t(i);
    if (!in_flash(x)) continue;
    uint16_t& cell = flash_[x - info_.flash_base];
    if ((cell & w[i]) != w[i] && reported_.insert("flash_overprogram").second)
      emit("flash_program_without_erase", {{"address", hex32(x)}});
    cell &= w[i];   // NOR flash: programming only clears bits
  }
  flash_dirty_ = true;
}

bool DeviceBase::flash_erase_sector(uint32_t a) {
  for (const auto& s : info_.sectors) {
    if (a >= s.addr && a < s.addr + s.size) {
      const uint32_t o = s.addr - info_.flash_base;
      std::fill(flash_.begin() + o, flash_.begin() + (o + s.size), 0xFFFF);
      flash_dirty_ = true;
      emit("flash_erase", {{"sector", std::string(1, s.name)}});
      return true;
    }
  }
  return false;
}

void DeviceBase::flash_erase_all() {
  std::fill(flash_.begin(), flash_.end(), 0xFFFF);
  flash_dirty_ = true;
}

std::string DeviceBase::state_path(const std::string& leaf) const {
  fs::path d = ccfg_.state_dir.empty() ? fs::path(ccfg_.flash_dir) / ".dt_state" : fs::path(ccfg_.state_dir);
  return (d / leaf).string();
}

bool DeviceBase::save_flash_state(std::string* err) {
  if (ccfg_.flash_dir.empty() && ccfg_.state_dir.empty()) {
    if (err) *err = "no flash_dir/state_dir";
    return false;
  }
  std::error_code ec;
  fs::create_directories(fs::path(state_path("x")).parent_path(), ec);
  const std::string bin = state_path(info_.state_name + ".bin");
  std::ofstream f(bin, std::ios::binary);
  if (!f) {
    if (err) *err = "cannot write " + bin;
    return false;
  }
  for (uint16_t w : flash_) { const char b[2] = {char(w & 0xFF), char(w >> 8)}; f.write(b, 2); }
  std::ofstream m(state_path(info_.state_name + ".meta"));
  char h[32];
  std::snprintf(h, sizeof h, "%016llx", (unsigned long long)firmware_hash_);
  m << "format=" << info_.state_format << "\nfirmware=" << fs::path(firmware_path_).filename().string()
    << "\nhash=" << h << "\n";
  flash_dirty_ = false;
  return true;
}

// ---------------------------------------------------------------- firmware
bool DeviceBase::pick_firmware(std::string& path, std::string& err) const {
  if (!ccfg_.firmware.empty()) { path = ccfg_.firmware; return true; }
  if (ccfg_.flash_dir.empty()) { err = "flash_dir is not set"; return false; }
  std::error_code ec;
  if (!fs::is_directory(ccfg_.flash_dir, ec)) { err = "flash folder not found: " + ccfg_.flash_dir; return false; }
  static const char* exts[] = {".out", ".elf", ".hex", ".txt", ".s19", ".s28", ".s37", ".mot", ".srec", ".bin"};
  std::vector<fs::path> cands;
  for (const auto& e : fs::directory_iterator(ccfg_.flash_dir, ec)) {
    if (!e.is_regular_file()) continue;
    const std::string name = e.path().filename().string();
    if (name.empty() || name[0] == '.') continue;
    std::string ext = e.path().extension().string();
    std::transform(ext.begin(), ext.end(), ext.begin(), ::tolower);
    if (std::find_if(std::begin(exts), std::end(exts), [&](const char* x) { return ext == x; }) != std::end(exts))
      cands.push_back(e.path());
  }
  if (cands.empty()) { err = "no firmware file (.out/.hex/.txt/.s19/.bin) in " + ccfg_.flash_dir; return false; }
  // Newest file wins (the one just copied in).
  std::sort(cands.begin(), cands.end(), [](const fs::path& x, const fs::path& y) {
    std::error_code e1;
    return fs::last_write_time(x, e1) > fs::last_write_time(y, e1);
  });
  path = cands.front().string();
  return true;
}

bool DeviceBase::load_image(const Image& img, std::string* err) {
  image_ = img;
  has_image_ = true;
  const bool dbg = ccfg_.boot == "debugger";
  size_t flash_words = 0, ram_words = 0, skipped = 0;
  for (const auto& c : img.chunks) {
    for (size_t i = 0; i < c.words.size(); ++i) {
      const uint32_t a = c.addr + uint32_t(i);
      if (in_flash(a)) {
        flash_[a - info_.flash_base] = c.words[i];
        ++flash_words;
      } else if (dbg && ram_ptr(a)) {
        *ram_ptr(a) = c.words[i];
        ++ram_words;
      } else {
        ++skipped;
      }
    }
  }
  flash_dirty_ = true;
  emit("image_loaded", {{"format", format_name(img.format)}, {"flash_words", std::to_string(flash_words)},
                        {"ram_words", std::to_string(ram_words)}, {"skipped_words", std::to_string(skipped)},
                        {"note", img.note}});
  if (skipped)
    emit("image_sections_skipped", {{"words", std::to_string(skipped)},
                                    {"note", dbg ? "outside RAM/flash" : "not in flash: a real device does not load them at power on (use boot=debugger)"}});
  if (!dbg && flash_words == 0) {
    char range[40];
    std::snprintf(range, sizeof range, "0x%06X-0x%06X", info_.flash_base, info_.flash_base + info_.flash_size - 1);
    if (err) *err = std::string("image has nothing in flash (") + range + "); for a RAM build use boot=debugger";
    return false;
  }
  return true;
}

bool DeviceBase::power_on(std::string* err) {
  std::string path, e;
  if (!pick_firmware(path, e)) {
    if (err) *err = e;
    emit("firmware_missing", {{"error", e}});
    reset("power-on");
    return false;
  }
  std::ifstream f(path, std::ios::binary);
  std::vector<uint8_t> data((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
  if (!f && data.empty()) {
    if (err) *err = "cannot read " + path;
    return false;
  }
  firmware_path_ = path;
  firmware_hash_ = fnv1a(data);
  Image img;
  if (!dt::soc::c2000::load_image(data, img, e, ccfg_.hex)) {
    if (err) *err = path + ": " + e;
    emit("firmware_error", {{"file", path}, {"error", e}});
    return false;
  }
  flash_erase_all();
  if (!load_image(img, err)) return false;
  // Saved flash (writes made by an earlier run) is used while the firmware is unchanged.
  bool restored = false;
  if (ccfg_.persist_flash && ccfg_.boot != "debugger") {
    std::ifstream m(state_path(info_.state_name + ".meta"));
    std::string line, hash;
    while (std::getline(m, line))
      if (line.rfind("hash=", 0) == 0) hash = line.substr(5);
    char h[32];
    std::snprintf(h, sizeof h, "%016llx", (unsigned long long)firmware_hash_);
    if (!hash.empty() && hash == h) {
      std::ifstream b(state_path(info_.state_name + ".bin"), std::ios::binary);
      std::vector<uint8_t> raw((std::istreambuf_iterator<char>(b)), std::istreambuf_iterator<char>());
      if (raw.size() == flash_.size() * 2) {
        for (size_t i = 0; i < flash_.size(); ++i) flash_[i] = uint16_t(raw[2 * i] | (raw[2 * i + 1] << 8));
        restored = true;
      }
    }
    if (!restored) save_flash_state(nullptr);
  }
  flash_dirty_ = false;
  emit("power_on", {{"firmware", path}, {"format", format_name(img.format)}, {"flash_state", restored ? "restored" : "fresh"}});
  reset("power-on");
  return true;
}

// ---------------------------------------------------------------- reset / boot ROM
void DeviceBase::reset(const std::string& cause) {
  sync();
  stall_ = 0;
  reset_hw();
  for (auto& s : storage_) { s->reset(); s->reported = false; }
  pending_reset_ = false;
  emit("reset", {{"cause", cause}});
  boot_rom();
  schedule();
}

void DeviceBase::boot_rom() {
  auto& c = *cpu_;
  std::string mode = ccfg_.boot;
  if (mode == "pins") mode = boot_mode_from_pins();
  uint32_t entry = ccfg_.flash_entry;
  if (mode == "debugger") {
    entry = (has_image_ && image_.has_entry) ? image_.entry : ccfg_.flash_entry;
  } else if (mode != "flash" && !boot_entry(mode, entry)) {
    emit("boot_mode_not_modelled", {{"mode", mode}, {"note", "CPU waits in the boot ROM"}});
    entry = info_.default_isr;
  }
  // Boot ROM leaves the CPU in C28x object mode, AMODE = 0 (C28OBJ, C28ADDR) [A-B1];
  // registers otherwise keep their reset values (SP = 0x400, VMAP = 1, INTM = 1).
  c.reset_to(entry);
  c.regs().st1 = uint16_t((c.regs().st1 | dt::cpu::c28x::st1::OBJMODE) & ~dt::cpu::c28x::st1::AMODE);
  if (mode == "flash" && in_flash(ccfg_.flash_entry) && flash_[ccfg_.flash_entry - info_.flash_base] == 0xFFFF)
    emit("flash_entry_erased", {{"address", hex32(ccfg_.flash_entry)}, {"note", "no code at the flash entry point (codestart)"}});
  emit("boot", {{"mode", mode}, {"entry", hex32(entry)}});
}

// ---------------------------------------------------------------- time
void DeviceBase::sync() {
  if (now_ <= periph_now_) return;
  // Advance in steps no longer than the next event so that interrupts and reloads
  // happen at the right time even if several occur in one call.
  while (periph_now_ < now_) {
    uint64_t dt = now_ - periph_now_;
    for (Peripheral* p : timed_) dt = std::min(dt, std::max<uint64_t>(1, p->ps_to_event()));
    for (Peripheral* p : timed_) p->advance(dt);
    periph_now_ += dt;
    if (pending_reset_) break;
  }
  periph_now_ = now_;
}

void DeviceBase::schedule() {
  uint64_t m = ~uint64_t(0);
  for (Peripheral* p : timed_) m = std::min(m, p->ps_to_event());
  next_evt_ = m == ~uint64_t(0) ? ~uint64_t(0) : periph_now_ + m;
  if (break_req_) next_evt_ = 0;   // the run loop looks at once
}

void DeviceBase::skip_to(uint64_t ps) {
  if (ps <= now_) return;
  now_ = ps;
  sync();
  schedule();
}

inline bool DeviceBase::cpu_stopped() const {
  const StopReason r = cpu_->stop_reason();
  return r == StopReason::Halted || r == StopReason::Estop || r == StopReason::BusError;
}

bool DeviceBase::stopped() const { return cpu_stopped() || cpu_->debug_halted(); }

uint64_t DeviceBase::run_for(uint64_t ps) {
  if (cpu_->debug_active()) return run_debug(ps);   // changes only between run_for calls
  return run_loop<false>(ps);
}

// Out of line, so the normal loop compiles as it did without a debugger (no measurable cost).
#if defined(__GNUC__)
__attribute__((noinline, cold))
#endif
uint64_t DeviceBase::run_debug(uint64_t ps) { return run_loop<true>(ps); }

template <bool kDebug>
uint64_t DeviceBase::run_loop(uint64_t ps) {
  const uint64_t start = now_, end = now_ + ps;
  double frac = 0.0;
  while (now_ < end) {
    if (pending_reset_) { reset(pending_reset_cause_); continue; }
    if (now_ >= next_evt_) {
      if (break_req_) break;
      sync();
      schedule();
    }
    if (kDebug ? stopped() : cpu_stopped()) break;
    auto& c = *cpu_;
    if (c.idle() && !(c.regs().ifr & c.regs().ier) && !c.interrupt_pending()) {
      if (kDebug && c.debug_take_halt()) break;
      // IDLE: nothing to do until the next peripheral event.
      const uint64_t t = std::min(end, next_evt_);
      if (t <= now_) { now_ = end; break; }
      now_ = t;
      continue;
    }
    const unsigned cyc = kDebug ? c.debug_run_one() : c.step();
    if (!cyc && (kDebug ? stopped() : cpu_stopped())) break;
    frac += cyc * cycle_ps_;
    const uint64_t adv = uint64_t(frac);
    frac -= double(adv);
    now_ += adv + stall_;   // the CPU waited for its external bus cycles
    stall_ = 0;
  }
  break_req_ = false;
  sync();
  schedule();
  if (cpu_->stop_reason() == StopReason::BusError && reported_.insert("buserror").second)
    emit("cpu_stopped", {{"reason", "bus error"}});
  return now_ - start;
}

bool DeviceBase::run_until(const std::function<bool()>& pred, uint64_t max_ps) {
  const uint64_t end = now_ + max_ps;
  while (now_ < end) {
    if (pred()) return true;
    const uint64_t before = now_;
    run_for(std::min<uint64_t>(end - now_, uint64_t(cycle_ps_ * 64) + 1));
    if (stopped() || now_ == before) return pred();
  }
  return pred();
}

}  // namespace dt::soc::c2000
