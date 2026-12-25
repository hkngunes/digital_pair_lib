// SPDX-License-Identifier: Apache-2.0
// TMS320F28388D CPU2 subsystem: memory map, local peripherals, boot ROM model (IPC boot mode).
#include "dt/soc/f28388d/cpu2.hpp"

#include <algorithm>
#include <cstdio>

namespace dt::soc::f28388d {

using c2000::StorageFrame;

namespace {
// Word addresses (2838x_FLASH_lnk_cpu2.cmd, f2838x hw_memmap.h: CPU2 sees CPU1's layout).
constexpr uint32_t kM0 = 0x000000, kMSize = 0x400;
constexpr uint32_t kM1 = 0x000400;
constexpr uint32_t kClaToCpu = 0x001480, kCpuToCla = 0x001500, kClaToDma = 0x001680, kDmaToCla = 0x001700;
constexpr uint32_t kClaMsgSize = 0x80;
constexpr uint32_t kLs0 = 0x008000, kLsSize = 0x800, kLsCount = 8;
constexpr uint32_t kD0 = 0x00C000, kD1 = 0x00C800, kDSize = 0x800;
constexpr uint32_t kCmToCpuMsg = 0x038000, kCpuToCmMsg = 0x039000, kCmMsgSize = 0x800;   // CPU2<->CM (M5)
constexpr uint32_t kFlash = 0x080000, kFlashSize = 0x040000;
constexpr uint32_t kTiOtp = 0x070000, kTiOtpSize = 0x800, kUid = 0x070200, kDeviceCal = 0x070260;
constexpr uint32_t kDcsmOtp = 0x078000, kDcsmOtpSize = 0x400;
constexpr uint32_t kBootRom = 0x3F8000, kBootRomSize = 0x8000, kDefaultIsr = 0x3FF000;
constexpr uint32_t kIpcCm = 0x05CE40;
}  // namespace

c2000::DeviceInfo Cpu2::make_info() {
  c2000::DeviceInfo i;
  i.event_source = "f28388d_cpu2";
  i.state_name = "f28388d_cpu2_flash";
  i.state_format = "dt-f28388d-cpu2-flash-1";
  i.flash_base = kFlash;
  i.flash_size = kFlashSize;
  i.sectors = c28x_flash_sectors();
  i.default_isr = kDefaultIsr;
  return i;
}

Cpu2::Cpu2(Cpu2Config cfg) : c2000::DeviceBase(cfg, make_info()), cfg_(std::move(cfg)) {
  sh_ = cfg_.shared;
  if (!sh_) {
    own_shared_ = std::make_unique<SharedC28x>();
    sh_ = own_shared_.get();
  }
  add_ram("m0m1", kM0, 2 * kMSize);
  add_ram("cla_msg", kClaToCpu, 0x100);
  add_ram("cla_dma_msg", kClaToDma, 0x100);
  add_ram("ls", kLs0, kLsSize * kLsCount);
  add_ram("d", kD0, 2 * kDSize);
  // Shared with CPU1: GS blocks CPU2 owns are writable [A-GS1]; message RAMs by direction.
  add_shared_ram("gs", shared_map::kGs0, shared_map::kGsSize * shared_map::kGsCount, sh_->gs.data(),
                 [this](uint32_t a) { return sh_->gs_owner(a) == 1; });
  add_shared_ram("cpu2_to_cpu1_msg", shared_map::kCpu2ToCpu1Msg, shared_map::kMsgSize, sh_->cpu2_to_cpu1.data());
  add_shared_ram("cpu1_to_cpu2_msg", shared_map::kCpu1ToCpu2Msg, shared_map::kMsgSize, sh_->cpu1_to_cpu2.data(),
                 [](uint32_t) { return false; });
  add_ram("cpu_to_cm_msg", kCpuToCmMsg, kCmMsgSize);            // CPU2 -> CM (M5)
  add_rom("cm_to_cpu_msg", kCmToCpuMsg, kCmMsgSize);            // CM -> CPU2 (M5)
  rom_ = &add_rom("boot_rom", kBootRom, kBootRomSize);
  otp_ = &add_rom("ti_otp", kTiOtp, kTiOtpSize);
  add_rom("dcsm_otp", kDcsmOtp, kDcsmOtpSize, /*debug_write*/ false);

  for (unsigned i = 0; i < 3; ++i) timer_[i] = std::make_unique<c2000::CpuTimer>(i);
  ipc_view_ = std::make_unique<Ipc28View>(sh_->ipc, 1);
  ipc_view_->on_denied_write = [this](const std::string& r) {
    if (report_once("ipc_denied:" + r)) emit("ipc_write_denied", {{"register", r}, {"pc", hex32(cpu().regs().pc)}});
  };
  // IPC flags 0-3 from CPU1 -> CPU2 PIE INT1.13-1.16 (INT_CIPC0..3, same lines as on CPU1)
  sh_->ipc.to_side[1] = [this](unsigned n) {
    if (n < 4) pie_.raise(1, 13 + n);
  };
  pie_.to_cpu = [this](unsigned n) { cpu().raise_int(n); };
  sh_->pie_raise[1] = [this](unsigned g, unsigned b) { pie_.raise(g, b); };   // owned SCI (M5)
  timer_[0]->on_interrupt = [this] { pie_.raise(1, 7); };
  timer_[1]->on_interrupt = [this] { cpu().raise_int(13); };
  timer_[2]->on_interrupt = [this] { cpu().raise_int(14); };
  // CPU2 timer TINT0-2 -> ADC triggers 29-31 (M6)
  for (unsigned i = 0; i < 3; ++i)
    timer_[i]->on_tint = [this, i] { if (sh_->control) sh_->control->cpu_timer_tint(2, i); };
  // CPU2 watchdog: resets CPU2 only [A-C2W1]
  wd_.on_reset_request = [this] { request_reset("watchdog"); };
  wd_.on_interrupt = [this] { pie_.raise(1, 8); };
  // XINT1-5: CPU2's own registers, the lines from CPU1's input X-BAR
  xint_.on_interrupt = [this](unsigned k) {
    const auto l = c2000::Xint::pie_line(k);
    emit("xint", {{"xint", std::to_string(k)}});
    pie_.raise(l.group, l.index);
  };
  sh_->xint_line[1] = [this](unsigned k, bool lv) { xint_.set_line(k, lv); };
  auto prot = [this](const std::string& r) { protected_write(r); };
  wd_.on_protected_write = prot;
  pie_.on_protected_write = prot;
  set_vector_pie(&pie_);

  build_map();
  init_rom_otp();
  for (auto& t : timer_) add_timed(t.get());
  add_timed(&wd_);
  add_timed(&xint_);
  set_sysclk_hz(sysclk_hz_);
}

Cpu2::~Cpu2() {
  if (!sh_) return;
  sh_->pie_raise[1] = nullptr;
  sh_->xint_line[1] = nullptr;
}

void Cpu2::build_map() {
  auto stor = [this](uint32_t base, uint32_t size, const char* name) { return add_storage(base, size, name); };
  add_frame(0x0C00, 8, timer_[0].get());
  add_frame(0x0C08, 8, timer_[1].get());
  add_frame(0x0C10, 8, timer_[2].get());
  add_frame(0x0CE0, 0x20, &pie_);
  add_frame(0x0D00, 0x200, &pie_vectors_, /*notify*/ false);
  stor(0x1000, 0x200, "dma");
  stor(0x1400, 0x80, "cla1");
  // Peripherals shared by CPUSELx (owner CPU1 after reset): SCI A-D, the control units
  // (ePWM, eQEP, CMPSS, ADC; M6), I2C A-B and SPI A-D (M8) are modelled (below); the others keep what is written on CPU2 [A-C2P1].
  if (sh_->control) {
    // the control units live in CPU1: CPU2 reaches the ones CPUSEL0/2/11/12 give it
    for (const auto& f : sh_->control->frames()) {
      if (f.base == 0x7900 || f.base == 0x7A00) continue;   // X-BARs: CPU1 only (in "xbar" below)
      c2000::Peripheral* p = f.p;
      const uint32_t base = f.base;
      auto fr = std::make_unique<OwnedFrame>([p] { return p; }, [this, base] { return sh_->control_owner(base) == 1; }, p->kind());
      fr->on_denied = [this, base, p](bool w) {
        const std::string name = std::string(p->kind()) + "@" + hex32(base);
        if (report_once("owner_denied:" + name))
          emit("periph_owner_denied", {{"peripheral", name}, {"owner", "cpu1"}, {"access", w ? "write" : "read"}});
      };
      add_frame(f.base, f.size, fr.get());
      control_frames_.push_back(std::move(fr));
    }
  } else {
    stor(0x0B00, 0x80, "adc_result");
    stor(0x4000, 0x1000, "epwm");
    stor(0x5100, 0xC0, "eqep");
    stor(0x5C80, 0x100, "cmpss");
    stor(0x7400, 0x200, "adc");
  }
  stor(0x3000, 0x1000, "clb");
  stor(0x5200, 0x200, "ecap_hrcap");
  stor(0x5C00, 0x30, "dac");
  stor(0x5E00, 0x100, "sdfm");
  stor(0x6000, 0x80, "mcbsp");
  if (sh_->spi[0]) {
    // SPI A-D live in CPU1: CPU2 reaches the ones CPUSEL6 gives it (M8)
    for (unsigned i = 0; i < 4; ++i) {
      spi_frame_[i] = std::make_unique<OwnedFrame>([this, i] { return sh_->spi[i]; },
                                                   [this, i] { return sh_->spi_owner(i) == 1; }, "spi");
      spi_frame_[i]->on_denied = [this, i](bool w) {
        const std::string name = std::string("SPI-") + char('A' + i);
        if (report_once("owner_denied:" + name))
          emit("periph_owner_denied", {{"peripheral", name}, {"owner", "cpu1"}, {"access", w ? "write" : "read"}});
      };
      add_frame(0x6100 + 0x10 * i, 0x10, spi_frame_[i].get());
    }
  } else {
    stor(0x6100, 0x40, "spi");
  }
  stor(0x6340, 0x80, "bgcrc");
  stor(0x6400, 0x20, "pmbus");
  stor(0x6600, 0x800, "fsi");
  add_frame(0x7000, 0x40, &wd_);
  stor(0x7060, 0x10, "nmi");
  add_frame(c2000::Xint::kBase, c2000::Xint::kFrameWords, &xint_);
  if (sh_->sci[0]) {
    // SCI A-D live in CPU1: CPU2 reaches the ones CPUSEL5 gives it [A-SEL1, A-SEL2]
    for (unsigned i = 0; i < 4; ++i) {
      sci_frame_[i] = std::make_unique<OwnedFrame>([this, i] { return sh_->sci[i]; },
                                                   [this, i] { return sh_->sci_owner(i) == 1; }, "sci");
      sci_frame_[i]->on_denied = [this, i](bool w) {
        const std::string name = std::string("SCI-") + char('A' + i);
        if (report_once("owner_denied:" + name))
          emit("periph_owner_denied", {{"peripheral", name}, {"owner", "cpu1"}, {"access", w ? "write" : "read"}});
      };
      add_frame(0x7200 + 0x10 * i, 0x10, sci_frame_[i].get());
    }
  } else {
    stor(0x7200, 0x40, "sci");
  }
  if (sh_->i2c[0]) {
    // I2C A-B live in CPU1: CPU2 reaches the ones CPUSEL7 gives it (M8)
    for (unsigned i = 0; i < 2; ++i) {
      i2c_frame_[i] = std::make_unique<OwnedFrame>([this, i] { return sh_->i2c[i]; },
                                                   [this, i] { return sh_->i2c_owner(i) == 1; }, "i2c");
      i2c_frame_[i]->on_denied = [this, i](bool w) {
        const std::string name = std::string("I2C-") + char('A' + i);
        if (report_once("owner_denied:" + name))
          emit("periph_owner_denied", {{"peripheral", name}, {"owner", "cpu1"}, {"access", w ? "write" : "read"}});
      };
      add_frame(0x7300 + 0x40 * i, 0x40, i2c_frame_[i].get());
    }
  } else {
    stor(0x7300, 0x80, "i2c");
  }
  stor(0x7900, 0x300, "xbar");
  stor(0x7C00, 0x300, "gpio_ctrl");     // CPU1 only: kept here, no effect [A-CSEL2]
  if (sh_->gpio) {
    // GPIO in CPU1: CPU2 drives the pins GPxCSEL gives it, reads every pin [A-CSEL1]
    gpio_data_ = std::make_unique<CselGpioDataFrame>(*sh_->gpio, 2);
    gpio_data_->on_denied = [this](unsigned pin) {
      if (report_once("csel_denied:" + std::to_string(pin / 16)))
        emit("gpio_csel_denied", {{"pins", std::to_string(pin) + "-" + std::to_string(pin + 15)}, {"core", "cpu2"}});
    };
    gpio_data_read_ = std::make_unique<c2000::GpioDataReadFrame>(*sh_->gpio);
    add_frame(0x7F00, 0x30, gpio_data_.get(), false);
    add_frame(0x7F80, 0x0C, gpio_data_read_.get(), false);
  } else {
    stor(0x7F00, 0x30, "gpio_data");
    stor(0x7F80, 0x0C, "gpio_data_read");
  }
  stor(0x40000, 0x1000, "usb");
  if (sh_->emif1) {
    // EMIF1 lives in CPU1: registers and windows readable, writable once CPU2 grabbed it [EM-8]
    emif1_regs_ = std::make_unique<emif::EmifRegsPort>(*sh_->emif1, emif::Master::Cpu2);
    emif1_regs_->on_denied = [this] {
      if (report_once("owner_denied:emif1"))
        emit("periph_owner_denied", {{"peripheral", "emif1"}, {"owner", "cpu1"}, {"access", "write"}});
    };
    add_frame(emif::kEmif1Base, emif::kFrameWords, emif1_regs_.get());
    stor(emif::kEmif2Base, emif::kFrameWords, "emif2_regs");
    ExtBus bus = [this](uint32_t a, uint16_t& v, const ExtAccess& x, uint64_t& stall_ps) {
      if (!sh_->emif1) { if (!x.write) v = 0xFFFF; return true; }
      if (x.debug) return sh_->emif1->debug_access(a, v, x.write);
      return sh_->emif1->cpu_access(a, v, x.write, emif::Master::Cpu2, x.fetch, &stall_ps);
    };
    for (const auto& w : emif::kEmif1Windows) add_ext_bus(w.base, w.base + w.words, bus, "emif1");
  } else {
    stor(0x47000, 0x1000, "emif_regs");
  }
  stor(0x48000, 0x4000, "can");
  stor(0x58000, 0x4A00, "mcan");
  add_frame(shared_map::kIpcCpu, 0x40, ipc_view_.get());
  stor(kIpcCm, 0x40, "ipc_cm");          // CPU2<->CM IPC (out of scope, plan)
  StorageFrame* devcfg = stor(0x5D000, 0x200, "devcfg");
  devcfg->set_reset(0x08, 0x07C0);      // PARTIDL as on CPU1 [A-D1]
  stor(0x5D200, 0x100, "clkcfg");       // CPU1's clock tree; CPU2 reads what it wrote [A-C2C1]
  stor(0x5D300, 0x100, "cpusys");       // CPU2's own PCLKCRx etc. (kept, clocks not gated)
  stor(0x5D400, 0x100, "sysstat");
  stor(0x5D500, 0x200, "periphac");
  stor(0x5E700, 0xC0, "dcc");
  stor(0x5E800, 0x300, "erad");
  stor(0x5F000, 0x100, "dcsm");
  memcfg_ = stor(0x5F400, 0xC0, "memcfg");
  memcfg_->always_on = true;
  if (sh_->emif1_config) {
    emif1_config_ = std::make_unique<emif::EmifConfigPort>(*sh_->emif1_config, emif::Master::Cpu2);
    emif1_config_->on_protected_write = [this](const std::string& r) { protected_write(r); };
    add_frame(emif::kEmif1ConfigBase, emif::kConfigWords, emif1_config_.get());
    stor(0x5F4E0, 0x120, "memcfg_prot")->always_on = true;
  } else {
    stor(0x5F4C0, 0x140, "memcfg_prot")->always_on = true;
  }
  StorageFrame* fl = stor(0x5F800, 0x300, "flash0ctrl");   // CPU2's own flash controller
  fl->set_reset(0x22, 0x8001);          // FBPRDY: PUMPRDY | BANKRDY [A-FL1]
  stor(0x5FB00, 0x40, "flash0ecc");
}

void Cpu2::init_rom_otp() {
  auto& rom = *rom_;
  auto& otp = *otp_;
  std::fill(rom.begin(), rom.end(), 0xFFFF);
  rom[kDefaultIsr - kBootRom] = 0x6F00;   // SB $,UNC: default ISR and boot ROM wait loop
  for (unsigned v = 0; v < 32; ++v) {
    const uint32_t o = 0x3FFFC0 - kBootRom + 2 * v;
    rom[o] = uint16_t(kDefaultIsr);
    rom[o + 1] = uint16_t(kDefaultIsr >> 16);
  }
  std::fill(otp.begin(), otp.end(), 0xFFFF);
  otp[kDeviceCal - kTiOtp] = 0x0006;      // LRETR [A-B4]
  for (unsigned i = 0; i < 16; ++i) otp[kUid - kTiOtp + i] = uint16_t(0x3800 + i);
}

void Cpu2::set_sysclk_hz(double hz) {
  sysclk_hz_ = hz > 0 ? hz : 10e6;
  sync();
  cycle_ps_ = double(c2000::kPsPerS) / sysclk_hz_;
  timer_[0]->set_clock_hz(sysclk_hz_);
  timer_[1]->set_clock_hz(sysclk_hz_);
  timer_[2]->set_clock_hz(sysclk_hz_);   // TMR2CLKSRCSEL not modelled on CPU2 [A-C2C1]
  ipc_view_->set_clock_hz(sysclk_hz_);
  xint_.set_sysclk_hz(sysclk_hz_);
  wd_.set_intosc1_hz(10e6);
  schedule();
}

void Cpu2::reset_hw() {
  pie_.reset();
  for (auto& t : timer_) t->reset();
  wd_.reset();
  xint_.reset();
  ipc_view_->reset();
  boot_waiting_ = false;
  set_sysclk_hz(sysclk_hz_);   // the clock tree belongs to CPU1: unchanged by a CPU2 reset
}

// ---------------------------------------------------------------- boot ROM model
bool Cpu2::decode_boot(uint32_t& entry) {
  const uint32_t m = sh_->ipc.bootmode;
  if ((m >> 24) != 0x5A || !(sh_->ipc.flags(0) & 1)) return false;   // BOOT_KEY and IPC flag 0 [A-C2B1]
  const unsigned mode = m & 0xFF;
  switch (mode) {
    case 0x03: case 0x0A: entry = 0x080000; boot_kind_ = "flash"; break;   // sector 0
    case 0x23: case 0x2A: entry = 0x088000; boot_kind_ = "flash"; break;   // sector 4
    case 0x43: case 0x4A: entry = 0x0A8000; boot_kind_ = "flash"; break;   // sector 8
    case 0x63: case 0x6A: entry = 0x0BE000; boot_kind_ = "flash"; break;   // sector 13
    case 0x05: entry = kM0; boot_kind_ = "m0"; break;
    case 0x0C: {   // IPC message RAM copy to M1: N*100 words [A-C2B3]
      const uint32_t n = std::min<uint32_t>(((m >> 16) & 0xF) * 100, kMSize);
      for (uint32_t i = 0; i < n; ++i) *ram_ptr(kM1 + i) = sh_->cpu1_to_cpu2[i];
      entry = kM1;
      boot_kind_ = "msgram_copy";
      break;
    }
    default:
      emit("boot_mode_not_modelled", {{"mode", hex32(mode)}, {"note", "CPU2 boot ROM waits"}});
      boot_kind_ = "unknown";
      return false;
  }
  sh_->ipc.ack_flags(1, 1);   // the boot ROM acknowledges IPC flag 0 [A-C2B2]
  emit("cpu2_boot", {{"bootmode", hex32(m)}, {"kind", boot_kind_}, {"entry", hex32(entry)},
                     {"freq_mhz", std::to_string((m >> 8) & 0xFF)}});
  return true;
}

bool Cpu2::boot_entry(const std::string& mode, uint32_t& entry) {
  if (mode != "ipc") return false;
  if (decode_boot(entry)) { boot_waiting_ = false; return true; }
  // Wait in the boot ROM until CPU1 provides a mode (poll_boot) [A-C2B4]
  entry = kDefaultIsr;
  if (boot_kind_ != "unknown") boot_kind_ = "wait";
  boot_waiting_ = true;
  return true;
}

bool Cpu2::poll_boot() {
  if (!boot_waiting_) return false;
  uint32_t entry = 0;
  if (!decode_boot(entry)) return false;
  boot_waiting_ = false;
  auto& c = cpu();
  c.reset_to(entry);
  c.regs().st1 = uint16_t((c.regs().st1 | dt::cpu::c28x::st1::OBJMODE) & ~dt::cpu::c28x::st1::AMODE);
  emit("boot", {{"mode", "ipc"}, {"entry", hex32(entry)}});
  return true;
}

// ---------------------------------------------------------------- MEMCFG
bool Cpu2::storage_write_hook(StorageFrame& s, uint32_t off, uint16_t v, bool eallow) {
  if (&s != memcfg_) return false;
  if (off == 0x44 || off == 0x45) {   // GSxMSEL belongs to CPU1 [A-GS2]
    if (report_once("gsxmsel_cpu2")) emit("gs_owner_write_ignored", {{"note", "GSxMSEL is written by CPU1"}});
    return true;
  }
  static const uint32_t init_regs[] = {0x12, 0x32, 0x52, 0x72};
  for (uint32_t r : init_regs) {
    if (off != r) continue;
    if (!eallow) { protected_write("MEMCFG INIT"); return true; }
    auto clear = [this](uint32_t base, uint32_t n) { for (uint32_t i = 0; i < n; ++i) *ram_ptr(base + i) = 0; };
    for (unsigned b = 0; b < 16; ++b) {
      if (!(v >> b & 1)) continue;
      if (r == 0x12 && b < 4) {
        static const uint32_t d[4] = {kM0, kM1, kD0, kD1};
        clear(d[b], b < 2 ? kMSize : kDSize);
      }
      if (r == 0x32 && b < kLsCount) clear(kLs0 + kLsSize * b, kLsSize);
      // GSn: only a block CPU2 owns is cleared from CPU2 [A-GS3]
      if (r == 0x52 && sh_->gs_owner(shared_map::kGs0 + shared_map::kGsSize * b) == 1)
        clear(shared_map::kGs0 + shared_map::kGsSize * b, shared_map::kGsSize);
      if (r == 0x72) {   // message RAMs CPU2 writes
        switch (b) {
          case 0: clear(shared_map::kCpu2ToCpu1Msg, 0x400); break;
          case 7: clear(shared_map::kCpu2ToCpu1Msg + 0x400, 0x400); break;
          case 1: clear(kCpuToCla, kClaMsgSize); break;
          case 2: clear(kClaToCpu, kClaMsgSize); break;
          case 5: clear(kClaToDma, kClaMsgSize); break;
          case 6: clear(kDmaToCla, kClaMsgSize); break;
          case 8: clear(kCpuToCmMsg, 0x400); break;
          case 9: clear(kCpuToCmMsg + 0x400, 0x400); break;
          default: break;
        }
      }
    }
    s.mem()[r + 2] |= v;
    return true;
  }
  return false;
}

}  // namespace dt::soc::f28388d
