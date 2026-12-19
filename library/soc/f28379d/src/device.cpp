// SPDX-License-Identifier: Apache-2.0
// TMS320F28379D CPU1 subsystem: memory map, boot ROM model, flash folder, peripherals.
#include "dt/soc/f28379d/device.hpp"

#include <sys/stat.h>

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <sstream>

namespace dt::soc::f28379d {

namespace fs = std::filesystem;
using dt::cpu::c28x::Access;
using dt::cpu::c28x::AccessKind;
using dt::cpu::c28x::StopReason;

const std::vector<FlashSector>& flash_sectors() {
  static const std::vector<FlashSector> s = {
      {'A', 0x080000, 0x2000}, {'B', 0x082000, 0x2000}, {'C', 0x084000, 0x2000}, {'D', 0x086000, 0x2000},
      {'E', 0x088000, 0x8000}, {'F', 0x090000, 0x8000}, {'G', 0x098000, 0x8000}, {'H', 0x0A0000, 0x8000},
      {'I', 0x0A8000, 0x8000}, {'J', 0x0B0000, 0x8000}, {'K', 0x0B8000, 0x2000}, {'L', 0x0BA000, 0x2000},
      {'M', 0x0BC000, 0x2000}, {'N', 0x0BE000, 0x2000}};
  return s;
}

static std::string hex32(uint32_t v) {
  char b[16];
  std::snprintf(b, sizeof b, "0x%06x", v);
  return b;
}

static uint64_t fnv1a(const std::vector<uint8_t>& d) {
  uint64_t h = 1469598103934665603ull;
  for (uint8_t c : d) { h ^= c; h *= 1099511628211ull; }
  return h;
}

// ============================================================================ GPIO
Gpio::Gpio() : ctrl_(0x300, 0) { reset(); }

void Gpio::reset() {
  std::fill(ctrl_.begin(), ctrl_.end(), 0);
  for (auto& l : latch_) l = 0;
}

uint32_t Gpio::dir(unsigned port) const {
  const uint32_t o = port * 0x40 + 0x0A;   // GPxDIR (hw_gpio.h GPIO_O_GPADIR = 0xA, ports 0x40 apart)
  return ctrl_[o] | (uint32_t(ctrl_[o + 1]) << 16);
}

bool Gpio::output_enabled(unsigned pin) const { return pin < kPins && (dir(pin / 32) >> (pin % 32) & 1); }

bool Gpio::level(unsigned pin) const {
  if (pin >= kPins) return false;
  const unsigned p = pin / 32, b = pin % 32;
  return output_enabled(pin) ? (latch_[p] >> b & 1) : (input_[p] >> b & 1);
}

void Gpio::set_input(unsigned pin, bool lv) {
  if (pin >= kPins) return;
  if (lv) input_[pin / 32] |= 1u << (pin % 32);
  else input_[pin / 32] &= ~(1u << (pin % 32));
}

uint16_t Gpio::data_read(uint32_t off) const {
  const unsigned port = off / 8, reg = off % 8;
  if (port >= 6) return 0;
  uint32_t v = 0;
  if (reg < 2) {   // GPxDAT: outputs read the latch, inputs the pin
    const uint32_t d = dir(port);
    v = (latch_[port] & d) | (input_[port] & ~d);
  }   // SET/CLEAR/TOGGLE read 0
  return reg & 1 ? uint16_t(v >> 16) : uint16_t(v);
}

void Gpio::update_latch(unsigned port, uint32_t nv) {
  const uint32_t old = latch_[port];
  latch_[port] = nv;
  if (!on_output) return;
  const uint32_t ch = (old ^ nv) & dir(port);
  for (unsigned b = 0; b < 32; ++b)
    if (ch >> b & 1) on_output(port * 32 + b, nv >> b & 1);
}

void Gpio::data_write(uint32_t off, uint16_t v) {
  const unsigned port = off / 8, reg = off % 8;
  if (port >= 6) return;
  const unsigned sh = (reg & 1) ? 16 : 0;
  const uint32_t m = uint32_t(v) << sh;
  const uint32_t keep = ~(uint32_t(0xFFFF) << sh);
  switch (reg / 2) {
    case 0: update_latch(port, (latch_[port] & keep) | m); break;   // DAT writes the latch
    case 1: update_latch(port, latch_[port] | m); break;           // SET
    case 2: update_latch(port, latch_[port] & ~m); break;          // CLEAR
    case 3: update_latch(port, latch_[port] ^ m); break;           // TOGGLE
  }
}

// ============================================================================ Device
Device::Device(DeviceConfig cfg)
    : cfg_(std::move(cfg)),
      ram_low_(0x800, 0), ram_cla_(0x100, 0), ram_lsd_(0x4000, 0), ram_gs_(0x10000, 0), ram_ipc_(0x800, 0),
      flash_(map::kFlashSize, 0xFFFF), otp_(map::kTiOtpSize, 0xFFFF), dcsm_otp_(map::kDcsmOtpSize, 0xFFFF),
      rom_(map::kBootRomSize, 0xFFFF) {
  dt::cpu::c28x::Config cc;
  cc.fpu32 = cfg_.fpu32;
  cc.trace = cfg_.trace;
  cpu_ = std::make_unique<dt::cpu::c28x::Core>(*this, cc);
  cpu_->set_time_source([this] { return now_s(); });
  cpu_->set_symbolizer([this](uint32_t a) { return has_image_ ? image_.symbolize(a) : std::string(); });
  cpu_->set_estop_handler([this](dt::cpu::c28x::Core& c) {
    if (cfg_.stop_on_estop) c.halt();
  });
  for (unsigned i = 0; i < 3; ++i) timer_[i] = std::make_unique<CpuTimer>(i);
  for (unsigned i = 0; i < 4; ++i) sci_[i] = std::make_unique<Sci>(char('A' + i));
  clk_.clocks_mut().xtal_hz = cfg_.xtal_hz;

  // ---- interrupt wiring (hw_ints.h)
  pie_.to_cpu = [this](unsigned n) { cpu_->raise_int(n); };
  timer_[0]->on_interrupt = [this] { pie_.raise(1, 7); };
  timer_[1]->on_interrupt = [this] { cpu_->raise_int(13); };
  timer_[2]->on_interrupt = [this] { cpu_->raise_int(14); };
  static const uint8_t sci_irq[4][3] = {{9, 1, 2}, {9, 3, 4}, {8, 5, 6}, {8, 7, 8}};
  for (unsigned i = 0; i < 4; ++i) {
    sci_[i]->on_rx_irq = [this, i] { pie_.raise(sci_irq[i][0], sci_irq[i][1]); };
    sci_[i]->on_tx_irq = [this, i] { pie_.raise(sci_irq[i][0], sci_irq[i][2]); };
    sci_[i]->on_tx = [this, i](const SciFrame& f) {
      char ch[8];
      std::snprintf(ch, sizeof ch, "0x%02x", f.data);
      emit("sci_tx", {{"sci", std::string(1, char('A' + i))}, {"data", ch}});
      if (on_sci_tx) on_sci_tx(i, f);
    };
  }
  wd_.on_reset_request = [this] {
    pending_reset_ = true;
    pending_reset_cause_ = "watchdog";
  };
  wd_.on_interrupt = [this] { pie_.raise(1, 8); };   // WAKEINT = INT1.8
  clk_.on_change = [this] { update_clocks(); };
  auto prot = [this](const std::string& r) { protected_write(r); };
  clk_.on_protected_write = prot;
  cpusys_.on_protected_write = prot;
  wd_.on_protected_write = prot;
  pie_.on_protected_write = prot;
  gpio_.on_output = [this](unsigned pin, bool lv) {
    emit("gpio_out", {{"pin", std::to_string(pin)}, {"level", lv ? "1" : "0"}});
  };

  build_map();
  init_rom_otp();
  timed_ = {timer_[0].get(), timer_[1].get(), timer_[2].get(), sci_[0].get(), sci_[1].get(),
            sci_[2].get(), sci_[3].get(), &wd_};
}

Device::~Device() {
  if (flash_dirty_ && cfg_.persist_flash && !cfg_.flash_dir.empty()) save_flash_state(nullptr);
}

void Device::set_event_sink(dt::obs::EventSink s) {
  sink_ = s;
  cpu_->set_event_sink(std::move(s));
}

void Device::emit(const std::string& type, std::map<std::string, std::string> data) {
  if (!sink_) return;
  sink_(dt::obs::Event{now_s(), "f28379d", type, std::move(data)});
}

void Device::protected_write(const std::string& reg) {
  if (reported_.insert("eallow:" + reg).second)
    emit("eallow_violation", {{"register", reg}, {"pc", hex32(cpu_->regs().pc)}});
}

void Device::add_frame(uint32_t base, uint32_t size, Peripheral* p, int special) {
  frames_[base] = Frame{base, size, p, special};
}

void Device::build_map() {
  auto stor = [this](uint32_t base, uint32_t size, const char* name) {
    storage_.push_back(std::make_unique<StorageFrame>(name, size));
    add_frame(base, size, storage_.back().get());
    return storage_.back().get();
  };
  stor(0x0B00, 0x80, "adc_result");
  add_frame(0x0C00, 8, timer_[0].get());
  add_frame(0x0C08, 8, timer_[1].get());
  add_frame(0x0C10, 8, timer_[2].get());
  add_frame(0x0CE0, 0x20, &pie_);
  add_frame(0x0D00, 0x200, &pie_, 1);
  stor(0x1000, 0x200, "dma");
  stor(0x1400, 0x80, "cla1");
  stor(0x3000, 0x1000, "clb");
  stor(0x4000, 0xC00, "epwm");
  stor(0x5000, 0xC0, "ecap");
  stor(0x5100, 0xC0, "eqep");
  stor(0x5C00, 0x30, "dac");
  stor(0x5C80, 0x100, "cmpss");
  stor(0x5E00, 0x100, "sdfm");
  stor(0x6000, 0x80, "mcbsp");
  stor(0x6100, 0x30, "spi");
  stor(0x6200, 0x100, "upp");
  stor(0x6C00, 0x400, "upp_msg_ram");
  add_frame(0x7000, 0x40, &wd_);
  stor(0x7060, 0x10, "nmi");
  stor(0x7070, 0x10, "xint");
  for (unsigned i = 0; i < 4; ++i) add_frame(0x7200 + 0x10 * i, 0x10, sci_[i].get());
  stor(0x7300, 0x80, "i2c");
  stor(0x7400, 0x200, "adc");
  stor(0x7900, 0x20, "inputxbar");
  stor(0x7920, 0x20, "xbar");
  stor(0x7940, 0x10, "syncsoc");
  stor(0x7980, 0x40, "dmaclasrcsel");
  stor(0x7A00, 0x40, "epwmxbar");
  stor(0x7A40, 0x40, "clbxbar");
  stor(0x7A80, 0x40, "outputxbar");
  add_frame(0x7C00, 0x300, nullptr, 2);
  add_frame(0x7F00, 0x30, nullptr, 3);
  stor(0x40000, 0x1000, "usb");
  stor(0x47000, 0x800, "emif1_regs");
  stor(0x47800, 0x800, "emif2_regs");
  stor(0x48000, 0x2000, "cana");
  stor(0x4A000, 0x2000, "canb");
  ipc_ = stor(0x50000, 0x40, "ipc");
  StorageFrame* devcfg = stor(0x5D000, 0x180, "devcfg");
  // PARTIDL: QUAL = 3 (production, so Device_init skips the TMX analog trim) [A-D1]
  devcfg->set_reset(0x08, 0x00C0);
  StorageFrame* ana = stor(0x5D180, 0x80, "analogsubsys");
  (void)ana;
  add_frame(0x5D200, 0x100, &clk_);
  add_frame(0x5D300, 0x100, &cpusys_);
  stor(0x5E600, 0x20, "romprefetch");
  stor(0x5F000, 0x100, "dcsm");
  memcfg_ = stor(0x5F400, 0x200, "memcfg");
  StorageFrame* fl = stor(0x5F800, 0x300, "flash0ctrl");
  fl->set_reset(0x22, 0x8001);   // FBPRDY: PUMPRDY | BANKRDY [A-FL1]
  stor(0x5FB00, 0x40, "flash0ecc");
}

Device::Frame* Device::find_frame(uint32_t a) {
  auto it = frames_.upper_bound(a);
  if (it == frames_.begin()) return nullptr;
  --it;
  if (a < it->second.base + it->second.size) return &it->second;
  return nullptr;
}

uint16_t* Device::ram_ptr(uint32_t a) {
  if (a < 0x800) return &ram_low_[a];
  if (a >= 0x1480 && a < 0x1580) return &ram_cla_[a - 0x1480];
  if (a >= 0x8000 && a < 0xC000) return &ram_lsd_[a - 0x8000];
  if (a >= 0xC000 && a < 0x1C000) return &ram_gs_[a - 0xC000];
  if (a >= map::kIpcMsg && a < map::kIpcMsg + map::kIpcMsgSize) return &ram_ipc_[a - map::kIpcMsg];
  return nullptr;
}

void Device::init_rom_otp() {
  std::fill(rom_.begin(), rom_.end(), 0xFFFF);
  // Boot ROM model: default ISR = "SB $,UNC" (endless loop, reported as an event when its
  // vector is fetched); every CPU vector in 0x3FFFC0.. points to it [A-B3].
  rom_[map::kBootRomDefaultIsr - map::kBootRom] = 0x6F00;
  for (unsigned v = 0; v < 32; ++v) {
    const uint32_t o = 0x3FFFC0 - map::kBootRom + 2 * v;
    rom_[o] = uint16_t(map::kBootRomDefaultIsr);
    rom_[o + 1] = uint16_t(map::kBootRomDefaultIsr >> 16);
  }
  // TI OTP: Device_cal (0x070260) is a TI trim routine; the model has no analog trims,
  // so it is just "LRETR" [A-B4]. UID_UNIQUE etc.: fixed pattern.
  std::fill(otp_.begin(), otp_.end(), 0xFFFF);
  otp_[map::kDeviceCal - map::kTiOtp] = 0x0006;
  for (unsigned i = 0; i < 16; ++i) otp_[map::kUid - map::kTiOtp + i] = uint16_t(0x2800 + i);
}

// ---------------------------------------------------------------- CPU bus
bool Device::periph_read(Frame& f, uint32_t a, uint16_t& v, bool debug, bool eallow) {
  const uint32_t off = a - f.base;
  if (!debug) sync();
  BusCtx c{eallow, debug};
  switch (f.special) {
    case 1: v = pie_.vec_read(off); return true;
    case 2: v = gpio_.ctrl_read(off); return true;
    case 3: v = gpio_.data_read(off); return true;
    default: break;
  }
  if (auto* s = dynamic_cast<StorageFrame*>(f.p)) {
    if (!cfg_.unmodelled_as_storage && f.p != ipc_ && f.p != memcfg_) return false;
    if (!debug && !s->reported) {
      s->reported = true;
      emit("unmodelled_peripheral", {{"frame", s->kind()}, {"address", hex32(a)}, {"access", "read"}});
    }
  }
  v = f.p->read(off, c);
  return true;
}

bool Device::periph_write(Frame& f, uint32_t a, uint16_t v, bool eallow) {
  const uint32_t off = a - f.base;
  sync();
  BusCtx c{eallow, false};
  switch (f.special) {
    case 1: pie_.vec_write(off, v, c); return true;
    case 2: gpio_.ctrl_write(off, v); return true;
    case 3: gpio_.data_write(off, v); return true;
    default: break;
  }
  if (auto* s = dynamic_cast<StorageFrame*>(f.p)) {
    if (s == ipc_ && (off == 0x24 || off == 0x25)) {
      // Flash pump semaphore (PUMPREQUEST, 32-bit): KEY 0x5A5A in 31:16 qualifies the write.
      if (off == 0x24) { pump_low_ = v; return true; }
      if (v == 0x5A5A) s->mem()[0x24] = pump_low_ & 3;
      return true;
    }
    if (s == memcfg_) {
      // xxINIT (0x12 Dx, 0x32 LSx, 0x52 GSx, 0x72 MSGx): RAM init completes at once,
      // INITDONE bits set, RAM cleared [A-M1].
      static const uint32_t init_regs[] = {0x12, 0x32, 0x52, 0x72};
      for (uint32_t r : init_regs) {
        if (off != r) continue;
        if (!eallow) { protected_write("MEMCFG INIT"); return true; }
        auto clear = [this](uint32_t base, uint32_t n) { for (uint32_t i = 0; i < n; ++i) *ram_ptr(base + i) = 0; };
        for (unsigned b = 0; b < 16; ++b) {
          if (!(v >> b & 1)) continue;
          if (r == 0x12) { static const uint32_t d[4] = {0x0, 0x400, 0xB000, 0xB800}; if (b < 4) clear(d[b], b < 2 ? 0x400 : 0x800); }
          if (r == 0x32 && b < 6) clear(0x8000 + 0x800 * b, 0x800);
          if (r == 0x52) clear(0xC000 + 0x1000 * b, 0x1000);
          if (r == 0x72 && b < 2) clear(map::kIpcMsg + 0x400 * b, 0x400);
        }
        s->mem()[r + 2] |= v;
        return true;
      }
    }
    if (!cfg_.unmodelled_as_storage && s != ipc_ && s != memcfg_) return false;
    if (!s->reported) {
      s->reported = true;
      emit("unmodelled_peripheral", {{"frame", s->kind()}, {"address", hex32(a)}, {"access", "write"}});
    }
  }
  f.p->write(off, v, c);
  if (f.p == &cpusys_ || f.p == &clk_) update_clocks();
  schedule();
  return true;
}

bool Device::read16(uint32_t a, uint16_t& v, Access acc) {
  const bool debug = acc.kind == AccessKind::Debug;
  if (uint16_t* p = ram_ptr(a)) { v = *p; return true; }
  if (a >= map::kFlash && a < map::kFlash + map::kFlashSize) { v = flash_[a - map::kFlash]; return true; }
  if (a >= map::kBootRom && a < map::kBootRom + map::kBootRomSize) { v = rom_[a - map::kBootRom]; return true; }
  if (a >= map::kTiOtp && a < map::kTiOtp + map::kTiOtpSize) { v = otp_[a - map::kTiOtp]; return true; }
  if (a >= map::kDcsmOtp && a < map::kDcsmOtp + map::kDcsmOtpSize) { v = dcsm_otp_[a - map::kDcsmOtp]; return true; }
  if (Frame* f = find_frame(a)) return periph_read(*f, a, v, debug, acc.eallow);
  auto ext = [&](ExtMem& h, const char* name) {
    if (debug && !h) { v = 0xFFFF; return true; }
    if (h) return h(a, v, false);
    if (reported_.insert(name).second) emit("emif_unconnected", {{"emif", name}, {"address", hex32(a)}});
    v = 0xFFFF;
    return true;
  };
  if ((a >= map::kEmif1Cs2 && a < map::kEmif1Cs4End) || (a >= map::kEmif1Cs0 && a < map::kEmif1Cs0End))
    return ext(emif1, "emif1");
  if ((a >= map::kEmif2Cs2 && a < map::kEmif2Cs2End) || (a >= map::kEmif2Cs0 && a < map::kEmif2Cs0End))
    return ext(emif2, "emif2");
  if (debug) { v = 0; return true; }
  return false;
}

bool Device::write16(uint32_t a, uint16_t v, Access acc) {
  if (acc.kind == AccessKind::Debug) { poke(a, v); return true; }
  if (uint16_t* p = ram_ptr(a)) { *p = v; return true; }
  if (a >= map::kFlash && a < map::kFlash + map::kFlashSize) {
    // The flash array is not writable by CPU stores (only through the flash state machine).
    if (reported_.insert("flash_store").second)
      emit("flash_store_ignored", {{"address", hex32(a)}, {"pc", hex32(cpu_->regs().pc)}});
    return true;
  }
  if ((a >= map::kBootRom && a < map::kBootRom + map::kBootRomSize) || (a >= map::kTiOtp && a < map::kTiOtp + map::kTiOtpSize) ||
      (a >= map::kDcsmOtp && a < map::kDcsmOtp + map::kDcsmOtpSize))
    return true;   // ROM/OTP: writes have no effect
  if (Frame* f = find_frame(a)) return periph_write(*f, a, v, acc.eallow);
  if ((a >= map::kEmif1Cs2 && a < map::kEmif1Cs4End) || (a >= map::kEmif1Cs0 && a < map::kEmif1Cs0End)) {
    if (emif1) return emif1(a, v, true);
    if (reported_.insert("emif1").second) emit("emif_unconnected", {{"emif", "emif1"}, {"address", hex32(a)}});
    return true;
  }
  if ((a >= map::kEmif2Cs2 && a < map::kEmif2Cs2End) || (a >= map::kEmif2Cs0 && a < map::kEmif2Cs0End)) {
    if (emif2) return emif2(a, v, true);
    if (reported_.insert("emif2").second) emit("emif_unconnected", {{"emif", "emif2"}, {"address", hex32(a)}});
    return true;
  }
  return false;
}

bool Device::read32(uint32_t a, uint32_t& v, Access acc) {
  if (acc.kind == AccessKind::Vector) {
    const unsigned vec = acc.vector;
    if (vec != 0 && pie_.enabled()) {
      sync();
      v = pie_.vector_fetch(vec);   // ENPIE=1: every vector but RESET comes from the PIE
      return true;
    }
    uint16_t lo = 0, hi = 0;
    read16(a, lo, acc);
    read16(a + 1, hi, acc);
    v = (uint32_t(hi) << 16) | lo;
    if (vec != 0 && v == map::kBootRomDefaultIsr)
      emit("unhandled_interrupt", {{"vector", std::to_string(vec)}, {"note", "PIE disabled: boot ROM default ISR"}});
    return true;
  }
  uint16_t lo = 0, hi = 0;
  if (!read16(a, lo, acc) || !read16(a + 1, hi, acc)) return false;
  v = (uint32_t(hi) << 16) | lo;
  return true;
}

uint16_t Device::peek(uint32_t a) {
  uint16_t v = 0;
  read16(a, v, Access{AccessKind::Debug, 0, false});
  return v;
}

void Device::poke(uint32_t a, uint16_t v) {
  if (uint16_t* p = ram_ptr(a)) { *p = v; return; }
  if (a >= map::kFlash && a < map::kFlash + map::kFlashSize) { flash_[a - map::kFlash] = v; flash_dirty_ = true; return; }
  if (a >= map::kBootRom && a < map::kBootRom + map::kBootRomSize) { rom_[a - map::kBootRom] = v; return; }
  if (a >= map::kTiOtp && a < map::kTiOtp + map::kTiOtpSize) { otp_[a - map::kTiOtp] = v; return; }
  if (Frame* f = find_frame(a)) {
    BusCtx c{true, true};
    if (f->special == 1) pie_.vec_write(a - f->base, v, c);
    else if (f->special == 2) gpio_.ctrl_write(a - f->base, v);
    else if (f->special == 3) gpio_.data_write(a - f->base, v);
    else f->p->write(a - f->base, v, c);
  }
}

// ---------------------------------------------------------------- flash
void Device::flash_program(uint32_t a, const uint16_t* w, size_t n) {
  for (size_t i = 0; i < n; ++i) {
    const uint32_t x = a + uint32_t(i);
    if (x < map::kFlash || x >= map::kFlash + map::kFlashSize) continue;
    uint16_t& cell = flash_[x - map::kFlash];
    if ((cell & w[i]) != w[i] && reported_.insert("flash_overprogram").second)
      emit("flash_program_without_erase", {{"address", hex32(x)}});
    cell &= w[i];   // NOR flash: programming only clears bits
  }
  flash_dirty_ = true;
}

bool Device::flash_erase_sector(uint32_t a) {
  for (const auto& s : flash_sectors()) {
    if (a >= s.addr && a < s.addr + s.size) {
      std::fill(flash_.begin() + (s.addr - map::kFlash), flash_.begin() + (s.addr - map::kFlash + s.size), 0xFFFF);
      flash_dirty_ = true;
      emit("flash_erase", {{"sector", std::string(1, s.name)}});
      return true;
    }
  }
  return false;
}

void Device::flash_erase_all() {
  std::fill(flash_.begin(), flash_.end(), 0xFFFF);
  flash_dirty_ = true;
}

std::string Device::state_path(const char* leaf) const {
  fs::path d = cfg_.state_dir.empty() ? fs::path(cfg_.flash_dir) / ".dt_state" : fs::path(cfg_.state_dir);
  return (d / leaf).string();
}

bool Device::save_flash_state(std::string* err) {
  if (cfg_.flash_dir.empty() && cfg_.state_dir.empty()) {
    if (err) *err = "no flash_dir/state_dir";
    return false;
  }
  std::error_code ec;
  fs::create_directories(fs::path(state_path("x")).parent_path(), ec);
  std::ofstream f(state_path("f28379d_cpu1_flash.bin"), std::ios::binary);
  if (!f) {
    if (err) *err = "cannot write " + state_path("f28379d_cpu1_flash.bin");
    return false;
  }
  for (uint16_t w : flash_) { const char b[2] = {char(w & 0xFF), char(w >> 8)}; f.write(b, 2); }
  std::ofstream m(state_path("f28379d_cpu1_flash.meta"));
  char h[32];
  std::snprintf(h, sizeof h, "%016llx", (unsigned long long)firmware_hash_);
  m << "format=dt-f28379d-flash-1\nfirmware=" << fs::path(firmware_path_).filename().string() << "\nhash=" << h << "\n";
  flash_dirty_ = false;
  return true;
}

// ---------------------------------------------------------------- firmware
bool Device::pick_firmware(std::string& path, std::string& err) const {
  if (!cfg_.firmware.empty()) { path = cfg_.firmware; return true; }
  if (cfg_.flash_dir.empty()) { err = "flash_dir is not set"; return false; }
  std::error_code ec;
  if (!fs::is_directory(cfg_.flash_dir, ec)) { err = "flash folder not found: " + cfg_.flash_dir; return false; }
  static const char* exts[] = {".out", ".elf", ".hex", ".txt", ".s19", ".s28", ".s37", ".mot", ".srec", ".bin"};
  std::vector<fs::path> cands;
  for (const auto& e : fs::directory_iterator(cfg_.flash_dir, ec)) {
    if (!e.is_regular_file()) continue;
    const std::string name = e.path().filename().string();
    if (name.empty() || name[0] == '.') continue;
    std::string ext = e.path().extension().string();
    std::transform(ext.begin(), ext.end(), ext.begin(), ::tolower);
    if (std::find_if(std::begin(exts), std::end(exts), [&](const char* x) { return ext == x; }) != std::end(exts))
      cands.push_back(e.path());
  }
  if (cands.empty()) { err = "no firmware file (.out/.hex/.txt/.s19/.bin) in " + cfg_.flash_dir; return false; }
  // Newest file wins (the one just copied in).
  std::sort(cands.begin(), cands.end(), [](const fs::path& x, const fs::path& y) {
    std::error_code e1;
    return fs::last_write_time(x, e1) > fs::last_write_time(y, e1);
  });
  path = cands.front().string();
  return true;
}

bool Device::load_image(const Image& img, std::string* err) {
  image_ = img;
  has_image_ = true;
  const bool dbg = cfg_.boot == "debugger";
  size_t flash_words = 0, ram_words = 0, skipped = 0;
  for (const auto& c : img.chunks) {
    for (size_t i = 0; i < c.words.size(); ++i) {
      const uint32_t a = c.addr + uint32_t(i);
      if (a >= map::kFlash && a < map::kFlash + map::kFlashSize) {
        flash_[a - map::kFlash] = c.words[i];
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
    if (err) *err = "image has nothing in flash (0x080000-0x0BFFFF); for a RAM build use boot=debugger";
    return false;
  }
  return true;
}

bool Device::power_on(std::string* err) {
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
  if (!dt::soc::f28379d::load_image(data, img, e, cfg_.hex)) {
    if (err) *err = path + ": " + e;
    emit("firmware_error", {{"file", path}, {"error", e}});
    return false;
  }
  flash_erase_all();
  if (!load_image(img, err)) return false;
  // Saved flash (writes made by an earlier run) is used while the firmware is unchanged.
  bool restored = false;
  if (cfg_.persist_flash && cfg_.boot != "debugger") {
    std::ifstream m(state_path("f28379d_cpu1_flash.meta"));
    std::string line, hash;
    while (std::getline(m, line))
      if (line.rfind("hash=", 0) == 0) hash = line.substr(5);
    char h[32];
    std::snprintf(h, sizeof h, "%016llx", (unsigned long long)firmware_hash_);
    if (!hash.empty() && hash == h) {
      std::ifstream b(state_path("f28379d_cpu1_flash.bin"), std::ios::binary);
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
void Device::reset(const std::string& cause) {
  sync();
  clk_.reset();
  clk_.clocks_mut().xtal_hz = cfg_.xtal_hz;
  clk_.recompute();
  cpusys_.reset();
  pie_.reset();
  for (auto& t : timer_) t->reset();
  for (auto& s : sci_) s->reset();
  wd_.reset();
  gpio_.reset();
  gpio_.set_input(72, cfg_.gpio72);
  gpio_.set_input(84, cfg_.gpio84);
  for (auto& s : storage_) { s->reset(); s->reported = false; }
  pump_low_ = 0;
  pending_reset_ = false;
  update_clocks();
  emit("reset", {{"cause", cause}});
  boot_rom();
  schedule();
}

void Device::boot_rom() {
  auto& c = *cpu_;
  std::string mode = cfg_.boot;
  if (mode == "pins") {
    // Boot mode pins GPIO72/GPIO84 [A-B2]: 1/1 Get mode (OTP unprogrammed -> flash),
    // 1/0 wait boot, 0/1 SCI boot, 0/0 parallel I/O boot.
    if (cfg_.gpio72 && cfg_.gpio84) mode = "flash";
    else if (cfg_.gpio72) mode = "wait";
    else if (cfg_.gpio84) mode = "sci";
    else mode = "parallel";
  }
  uint32_t entry = cfg_.flash_entry;
  if (mode == "debugger") {
    entry = (has_image_ && image_.has_entry) ? image_.entry : cfg_.flash_entry;
  } else if (mode != "flash") {
    emit("boot_mode_not_modelled", {{"mode", mode}, {"note", "CPU waits in the boot ROM"}});
    entry = map::kBootRomDefaultIsr;
  }
  // Boot ROM leaves the CPU in C28x object mode, AMODE = 0 (C28OBJ, C28ADDR) [A-B1];
  // registers otherwise keep their reset values (SP = 0x400, VMAP = 1, INTM = 1).
  c.reset_to(entry);
  c.regs().st1 = uint16_t((c.regs().st1 | dt::cpu::c28x::st1::OBJMODE) & ~dt::cpu::c28x::st1::AMODE);
  if (mode == "flash" && flash_[cfg_.flash_entry - map::kFlash] == 0xFFFF)
    emit("flash_entry_erased", {{"address", hex32(cfg_.flash_entry)}, {"note", "no code at the flash entry point (codestart)"}});
  emit("boot", {{"mode", mode}, {"entry", hex32(entry)}});
}

// ---------------------------------------------------------------- time
void Device::update_clocks() {
  const ClockState& s = clk_.clocks();
  cycle_ps_ = s.sysclk_hz > 0 ? double(kPsPerS) / s.sysclk_hz : 1e12;
  timer_[0]->set_clock_hz(s.sysclk_hz);
  timer_[1]->set_clock_hz(s.sysclk_hz);
  double t2 = s.sysclk_hz;
  switch (cpusys_.tmr2_src()) {   // TMR2CLKCTL.TMR2CLKSRCSEL
    case 1: t2 = s.intosc1_hz; break;
    case 2: t2 = s.intosc2_hz; break;
    case 3: t2 = s.xtal_hz; break;
    case 4: t2 = s.auxpllclk_hz; break;   // [A-C6]
    default: break;
  }
  timer_[2]->set_clock_hz(t2 / double(1u << cpusys_.tmr2_prescale()));
  for (auto& sc : sci_) sc->set_lspclk_hz(s.lspclk_hz);
  wd_.set_intosc1_hz(s.intosc1_hz);
}

void Device::sync() {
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

void Device::schedule() {
  uint64_t m = ~uint64_t(0);
  for (Peripheral* p : timed_) m = std::min(m, p->ps_to_event());
  next_evt_ = m == ~uint64_t(0) ? ~uint64_t(0) : periph_now_ + m;
}

bool Device::stopped() const {
  const StopReason r = cpu_->stop_reason();
  return r == StopReason::Halted || r == StopReason::Estop || r == StopReason::BusError;
}

uint64_t Device::run_for(uint64_t ps) {
  const uint64_t start = now_, end = now_ + ps;
  double frac = 0.0;
  while (now_ < end) {
    if (pending_reset_) { reset(pending_reset_cause_); continue; }
    if (now_ >= next_evt_) { sync(); schedule(); }
    if (stopped()) break;
    auto& c = *cpu_;
    if (c.idle() && !(c.regs().ifr & c.regs().ier) && !c.interrupt_pending()) {
      // IDLE: nothing to do until the next peripheral event.
      const uint64_t t = std::min(end, next_evt_);
      if (t <= now_) { now_ = end; break; }
      now_ = t;
      continue;
    }
    const unsigned cyc = c.step();
    if (!cyc && stopped()) break;
    frac += cyc * cycle_ps_;
    const uint64_t adv = uint64_t(frac);
    frac -= double(adv);
    now_ += adv;
  }
  sync();
  schedule();
  if (cpu_->stop_reason() == StopReason::BusError && reported_.insert("buserror").second)
    emit("cpu_stopped", {{"reason", "bus error"}});
  return now_ - start;
}

bool Device::run_until(const std::function<bool()>& pred, uint64_t max_ps) {
  const uint64_t end = now_ + max_ps;
  while (now_ < end) {
    if (pred()) return true;
    const uint64_t before = now_;
    run_for(std::min<uint64_t>(end - now_, uint64_t(cycle_ps_ * 64) + 1));
    if (stopped() || now_ == before) return pred();
  }
  return pred();
}

void Device::sci_receive(unsigned i, const SciFrame& f) {
  if (i >= 4) return;
  sync();
  sci_[i]->receive(f);
  schedule();
}

}  // namespace dt::soc::f28379d
