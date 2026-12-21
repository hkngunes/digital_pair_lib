// SPDX-License-Identifier: Apache-2.0
// TMS320F28379D CPU1 subsystem: memory map, peripheral frames, clocks, boot pins.
// The shared C2000 frame (CPU bus, flash folder, boot ROM frame, time loop) is
// dt::soc::c2000::DeviceBase (library/soc/c2000_common).
#include "dt/soc/f28379d/device.hpp"

#include <algorithm>
#include <cstdio>

namespace dt::soc::f28379d {

const std::vector<FlashSector>& flash_sectors() {
  static const std::vector<FlashSector> s = {
      {'A', 0x080000, 0x2000}, {'B', 0x082000, 0x2000}, {'C', 0x084000, 0x2000}, {'D', 0x086000, 0x2000},
      {'E', 0x088000, 0x8000}, {'F', 0x090000, 0x8000}, {'G', 0x098000, 0x8000}, {'H', 0x0A0000, 0x8000},
      {'I', 0x0A8000, 0x8000}, {'J', 0x0B0000, 0x8000}, {'K', 0x0B8000, 0x2000}, {'L', 0x0BA000, 0x2000},
      {'M', 0x0BC000, 0x2000}, {'N', 0x0BE000, 0x2000}};
  return s;
}

c2000::DeviceInfo Device::make_info() {
  c2000::DeviceInfo i;
  i.event_source = "f28379d";
  i.state_name = "f28379d_cpu1_flash";     // <state_dir>/f28379d_cpu1_flash.bin/.meta
  i.state_format = "dt-f28379d-flash-1";
  i.flash_base = map::kFlash;
  i.flash_size = map::kFlashSize;
  i.sectors = flash_sectors();
  i.default_isr = map::kBootRomDefaultIsr;
  return i;
}

Device::Device(DeviceConfig cfg) : c2000::DeviceBase(cfg, make_info()), cfg_(std::move(cfg)) {
  // ---- memories (C2000Ware hw_memmap.h / F2837xD linker files); RAM order = lookup order
  add_ram("m0m1", 0x0000, 0x800);                          // M0, M1
  add_ram("cla_msg", 0x1480, 0x100);                       // CLA1<->CPU message RAM
  add_ram("ls_d", map::kLs0, 0x4000);                      // LS0-5, D0, D1 (0x8000..0xBFFF)
  add_ram("gs", map::kGs0, map::kGsSize * map::kGsCount);  // GS0-15 (0xC000..0x1BFFF)
  add_ram("ipc_msg", map::kIpcMsg, map::kIpcMsgSize);      // CPU1<->CPU2 message RAM
  rom_ = &add_rom("boot_rom", map::kBootRom, map::kBootRomSize);
  otp_ = &add_rom("ti_otp", map::kTiOtp, map::kTiOtpSize);
  add_rom("dcsm_otp", map::kDcsmOtp, map::kDcsmOtpSize, /*debug_write*/ false);

  for (unsigned i = 0; i < 3; ++i) timer_[i] = std::make_unique<CpuTimer>(i);
  for (unsigned i = 0; i < 4; ++i) sci_[i] = std::make_unique<Sci>(char('A' + i));
  clk_.clocks_mut().xtal_hz = cfg_.xtal_hz;

  // ---- interrupt wiring (hw_ints.h)
  pie_.to_cpu = [this](unsigned n) { cpu().raise_int(n); };
  timer_[0]->on_interrupt = [this] { pie_.raise(1, 7); };
  timer_[1]->on_interrupt = [this] { cpu().raise_int(13); };
  timer_[2]->on_interrupt = [this] { cpu().raise_int(14); };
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
  // I2C A-B (PIE 8.1/8.2, 8.3/8.4) and SPI A-C (6.1/6.2, 6.3/6.4, 6.9/6.10), f2837xd hw_ints.h (M8)
  for (unsigned i = 0; i < 2; ++i) {
    i2c_[i] = std::make_unique<c2000::I2c>(char('A' + i), /*f2838x*/ false);
    i2c_[i]->on_int1 = [this, i] { pie_.raise(8, 1 + 2 * i); };
    i2c_[i]->on_int2 = [this, i] { pie_.raise(8, 2 + 2 * i); };
    i2c_[i]->on_bus = [this, i](c2000::I2cXfer& x) {
      if (on_i2c) on_i2c(i, x);
      else if (x.op == c2000::I2cXfer::Op::Read) x.data = 0xFF;
      else x.ack = false;
    };
    i2c_[i]->on_event = [this, i](const std::string& w, const std::string& d) {
      if (report_once(w + std::to_string(i) + d)) emit(w, {{"unit", std::string("I2C-") + char('A' + i)}, {"detail", d}});
    };
  }
  static const uint8_t spi_irq[3][2] = {{1, 2}, {3, 4}, {9, 10}};
  for (unsigned i = 0; i < 3; ++i) {
    spi_[i] = std::make_unique<c2000::Spi>(char('A' + i));
    spi_[i]->on_rx_irq = [this, i] { pie_.raise(6, spi_irq[i][0]); };
    spi_[i]->on_tx_irq = [this, i] { pie_.raise(6, spi_irq[i][1]); };
    spi_[i]->on_frame = [this, i](c2000::SpiXfer& x) { if (on_spi) on_spi(i, x); };
    spi_[i]->on_event = [this, i](const std::string& w, const std::string& d) {
      if (report_once(w + std::to_string(i) + d)) emit(w, {{"unit", std::string("SPI-") + char('A' + i)}, {"detail", d}});
    };
  }
  wd_.on_reset_request = [this] { request_reset("watchdog"); };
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
  // ---- control peripherals (shared C2000 layer, F28388D plan step M6): ePWM1-12 with the
  // F2837xD sync chain, ADCA-D, eQEP1-3, CMPSS1-8, X-BARs
  control_ = std::make_unique<c2000::ControlUnits>(c2000::ControlConfig{}, gpio_);
  control_->on_protected_write = prot;
  control_->on_irq = [this](c2000::ControlUnits::Unit, unsigned, unsigned g, unsigned b) { pie_.raise(g, b); };
  for (unsigned i = 0; i < 3; ++i) timer_[i]->on_tint = [this, i] { control_->cpu_timer_tint(1, i); };
  gpio_.on_pin = [this](unsigned pin, bool lv, bool drv) {
    control_->pin_changed(pin);
    if (on_pin) on_pin(pin, lv, drv);
  };
  gpio_.on_input = [this](unsigned pin, bool) { control_->pin_changed(pin); };
  gpio_.on_ctrl_write = [this](uint32_t off) {
    const uint32_t o = off % 0x40;   // GPxMUX1/2 (0x06-0x09), GPxGMUX1/2 (0x20-0x23)
    if ((o >= 0x06 && o <= 0x09) || (o >= 0x20 && o <= 0x23)) control_->remap_pins();
  };
  set_vector_pie(&pie_);

  build_map();
  init_rom_otp();
  add_timed(control_.get());   // before the CPU timers: a TINT in the same step finds the ADCs there
  for (Peripheral* p : std::initializer_list<Peripheral*>{timer_[0].get(), timer_[1].get(), timer_[2].get(),
                                                         sci_[0].get(), sci_[1].get(), sci_[2].get(),
                                                         sci_[3].get(), &wd_})
    add_timed(p);
  for (auto& m : i2c_) add_timed(m.get());
  for (auto& m : spi_) add_timed(m.get());
}

void Device::build_map() {
  auto stor = [this](uint32_t base, uint32_t size, const char* name) { return add_storage(base, size, name); };
  for (const auto& f : control_->frames()) add_frame(f.base, f.size, f.p);   // ePWM, eQEP, CMPSS, ADC, X-BARs
  add_frame(0x0C00, 8, timer_[0].get());
  add_frame(0x0C08, 8, timer_[1].get());
  add_frame(0x0C10, 8, timer_[2].get());
  add_frame(0x0CE0, 0x20, &pie_);
  add_frame(0x0D00, 0x200, &pie_vectors_, /*notify*/ false);
  stor(0x1000, 0x200, "dma");
  stor(0x1400, 0x80, "cla1");
  stor(0x3000, 0x1000, "clb");
  stor(0x5000, 0xC0, "ecap");
  stor(0x5C00, 0x30, "dac");
  stor(0x5E00, 0x100, "sdfm");
  stor(0x6000, 0x80, "mcbsp");
  for (unsigned i = 0; i < 3; ++i) add_frame(0x6100 + 0x10 * i, 0x10, spi_[i].get());   // SPIA-C (M8)
  stor(0x6200, 0x100, "upp");
  stor(0x6C00, 0x400, "upp_msg_ram");
  add_frame(0x7000, 0x40, &wd_);
  stor(0x7060, 0x10, "nmi");
  stor(0x7070, 0x10, "xint");
  for (unsigned i = 0; i < 4; ++i) add_frame(0x7200 + 0x10 * i, 0x10, sci_[i].get());
  for (unsigned i = 0; i < 2; ++i) add_frame(0x7300 + 0x40 * i, 0x40, i2c_[i].get());    // I2CA-B (M8)
  stor(0x7920, 0x20, "xbar");
  stor(0x7940, 0x10, "syncsoc");
  stor(0x7980, 0x40, "dmaclasrcsel");
  stor(0x7A40, 0x40, "clbxbar");
  stor(0x7A80, 0x40, "outputxbar");
  add_frame(0x7C00, 0x300, &gpio_ctrl_, false);
  add_frame(0x7F00, 0x30, &gpio_data_, false);
  stor(0x40000, 0x1000, "usb");
  stor(0x47000, 0x800, "emif1_regs");
  stor(0x47800, 0x800, "emif2_regs");
  stor(0x48000, 0x2000, "cana");
  stor(0x4A000, 0x2000, "canb");
  ipc_ = stor(0x50000, 0x40, "ipc");
  ipc_->always_on = true;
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
  memcfg_->always_on = true;
  StorageFrame* fl = stor(0x5F800, 0x300, "flash0ctrl");
  fl->set_reset(0x22, 0x8001);   // FBPRDY: PUMPRDY | BANKRDY [A-FL1]
  stor(0x5FB00, 0x40, "flash0ecc");
  // EMIF chip-select windows -> emif1/emif2 hooks
  add_ext_window(map::kEmif1Cs2, map::kEmif1Cs4End, &emif1, "emif1");
  add_ext_window(map::kEmif1Cs0, map::kEmif1Cs0End, &emif1, "emif1");
  add_ext_window(map::kEmif2Cs2, map::kEmif2Cs2End, &emif2, "emif2");
  add_ext_window(map::kEmif2Cs0, map::kEmif2Cs0End, &emif2, "emif2");
}

void Device::init_rom_otp() {
  auto& rom = *rom_;
  auto& otp = *otp_;
  std::fill(rom.begin(), rom.end(), 0xFFFF);
  // Boot ROM model: default ISR = "SB $,UNC" (endless loop, reported as an event when its
  // vector is fetched); every CPU vector in 0x3FFFC0.. points to it [A-B3].
  rom[map::kBootRomDefaultIsr - map::kBootRom] = 0x6F00;
  for (unsigned v = 0; v < 32; ++v) {
    const uint32_t o = 0x3FFFC0 - map::kBootRom + 2 * v;
    rom[o] = uint16_t(map::kBootRomDefaultIsr);
    rom[o + 1] = uint16_t(map::kBootRomDefaultIsr >> 16);
  }
  // TI OTP: Device_cal (0x070260) is a TI trim routine; the model has no analog trims,
  // so it is just "LRETR" [A-B4]. UID_UNIQUE etc.: fixed pattern.
  std::fill(otp.begin(), otp.end(), 0xFFFF);
  otp[map::kDeviceCal - map::kTiOtp] = 0x0006;
  for (unsigned i = 0; i < 16; ++i) otp[map::kUid - map::kTiOtp + i] = uint16_t(0x2800 + i);
}

// ---------------------------------------------------------------- device-specific bus side effects
bool Device::storage_write_hook(StorageFrame& s, uint32_t off, uint16_t v, bool eallow) {
  if (&s == ipc_ && (off == 0x24 || off == 0x25)) {
    // Flash pump semaphore (PUMPREQUEST, 32-bit): KEY 0x5A5A in 31:16 qualifies the write.
    if (off == 0x24) { pump_low_ = v; return true; }
    if (v == 0x5A5A) s.mem()[0x24] = pump_low_ & 3;
    return true;
  }
  if (&s == memcfg_) {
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
      s.mem()[r + 2] |= v;
      return true;
    }
  }
  return false;
}

void Device::after_periph_write(Peripheral* p) {
  if (p == &cpusys_ || p == &clk_) update_clocks();
}

// ---------------------------------------------------------------- reset / boot pins
void Device::reset_hw() {
  clk_.reset();
  clk_.clocks_mut().xtal_hz = cfg_.xtal_hz;
  clk_.recompute();
  cpusys_.reset();
  pie_.reset();
  for (auto& t : timer_) t->reset();
  for (auto& s : sci_) s->reset();
  for (auto& m : i2c_) m->reset();
  for (auto& m : spi_) m->reset();
  wd_.reset();
  gpio_.reset();
  gpio_.set_input(72, cfg_.gpio72);
  gpio_.set_input(84, cfg_.gpio84);
  control_->reset();
  pump_low_ = 0;
  update_clocks();
}

std::string Device::boot_mode_from_pins() const {
  // Boot mode pins GPIO72/GPIO84 [A-B2]: 1/1 Get mode (OTP unprogrammed -> flash),
  // 1/0 wait boot, 0/1 SCI boot, 0/0 parallel I/O boot.
  if (cfg_.gpio72 && cfg_.gpio84) return "flash";
  if (cfg_.gpio72) return "wait";
  if (cfg_.gpio84) return "sci";
  return "parallel";
}

// ---------------------------------------------------------------- clocks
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
  for (auto& m : spi_) m->set_lspclk_hz(s.lspclk_hz);
  for (auto& m : i2c_) m->set_sysclk_hz(s.sysclk_hz);
  wd_.set_intosc1_hz(s.intosc1_hz);
  // EPWMCLK = SYSCLK / (PERCLKDIVSEL.EPWMCLKDIV: 0 /1, 1 /2); TBCLKSYNC = PCLKCR0 bit 18 [A-CU1]
  const double epwmclk = (clk_.get(0x26) & 3) ? s.sysclk_hz / 2 : s.sysclk_hz;
  control_->set_clocks(s.sysclk_hz, epwmclk, cpusys_.get(0x23) & 0x4);
}

void Device::sci_receive(unsigned i, const SciFrame& f) {
  if (i >= 4) return;
  sync();
  sci_[i]->receive(f);
  schedule();
}

}  // namespace dt::soc::f28379d
