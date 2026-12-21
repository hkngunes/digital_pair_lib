// SPDX-License-Identifier: Apache-2.0
// TMS320F28388D CPU1 subsystem: memory map, peripheral frames, clocks, DCC, boot pins.
// The shared C2000 frame (CPU bus, flash folder, boot ROM frame, time loop) is
// dt::soc::c2000::DeviceBase (library/soc/c2000_common).
#include "dt/soc/f28388d/cpu1.hpp"

#include <algorithm>
#include <cstdio>

namespace dt::soc::f28388d {

const std::vector<FlashSector>& flash_sectors() {
  static const std::vector<FlashSector> s = {
      {'A', 0x080000, 0x2000}, {'B', 0x082000, 0x2000}, {'C', 0x084000, 0x2000}, {'D', 0x086000, 0x2000},
      {'E', 0x088000, 0x8000}, {'F', 0x090000, 0x8000}, {'G', 0x098000, 0x8000}, {'H', 0x0A0000, 0x8000},
      {'I', 0x0A8000, 0x8000}, {'J', 0x0B0000, 0x8000}, {'K', 0x0B8000, 0x2000}, {'L', 0x0BA000, 0x2000},
      {'M', 0x0BC000, 0x2000}, {'N', 0x0BE000, 0x2000}};
  return s;
}

c2000::DeviceInfo Cpu1::make_info() {
  c2000::DeviceInfo i;
  i.event_source = "f28388d_cpu1";
  i.state_name = "f28388d_cpu1_flash";   // <state_dir>/f28388d_cpu1_flash.bin/.meta
  i.state_format = "dt-f28388d-cpu1-flash-1";
  i.flash_base = map::kFlash;
  i.flash_size = map::kFlashSize;
  i.sectors = flash_sectors();
  i.default_isr = map::kBootRomDefaultIsr;
  return i;
}

Cpu1::Cpu1(Cpu1Config cfg) : c2000::DeviceBase(cfg, make_info()), cfg_(std::move(cfg)) {
  // ---- memories (hw_memmap.h, 2838x_FLASH_lnk_cpu1.cmd); RAM order = lookup order
  add_ram("m0m1", map::kM0, 2 * map::kMSize);                   // M0, M1
  add_ram("cla_msg", map::kClaToCpu, 0x100);                    // CLA1->CPU, CPU->CLA1
  add_ram("cla_dma_msg", map::kClaToDma, 0x100);                // CLA1->DMA, DMA->CLA1
  add_ram("ls", map::kLs0, map::kLsSize * map::kLsCount);       // LS0-7 (0x8000..0xBFFF)
  add_ram("d", map::kD0, 2 * map::kDSize);                      // D0, D1 (0xC000..0xCFFF)
  add_ram("gs", map::kGs0, map::kGsSize * map::kGsCount);       // GS0-15 (0xD000..0x1CFFF)
  add_ram("cpu_to_cm_msg", map::kCpuToCmMsg, map::kMsgSize);
  add_ram("cpu1_to_cpu2_msg", map::kCpu1ToCpu2Msg, map::kMsgSize);
  // Written by the CM / CPU2 (M3-M5); CPU1 can only read them [A-M2].
  add_rom("cm_to_cpu_msg", map::kCmToCpuMsg, map::kMsgSize);
  add_rom("cpu2_to_cpu1_msg", map::kCpu2ToCpu1Msg, map::kMsgSize);
  rom_ = &add_rom("boot_rom", map::kBootRom, map::kBootRomSize);
  otp_ = &add_rom("ti_otp", map::kTiOtp, map::kTiOtpSize);
  add_rom("dcsm_otp", map::kDcsmOtp, map::kDcsmOtpSize, /*debug_write*/ false);

  for (unsigned i = 0; i < 3; ++i) timer_[i] = std::make_unique<CpuTimer>(i);
  for (unsigned i = 0; i < 4; ++i) sci_[i] = std::make_unique<Sci>(char('A' + i));
  for (unsigned i = 0; i < 3; ++i) dcc_[i] = std::make_unique<Dcc>(i);
  clk_.clocks_mut().xtal_hz = cfg_.xtal_hz;

  // ---- interrupt wiring (f2838x hw_ints.h: same as F2837xD for these)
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
  wd_.on_reset_request = [this] { request_reset("watchdog"); };
  wd_.on_interrupt = [this] { pie_.raise(1, 8); };   // WAKEINT = INT1.8
  clk_.on_change = [this] { update_clocks(); };
  auto prot = [this](const std::string& r) { protected_write(r); };
  clk_.on_protected_write = prot;
  cpusys_.on_protected_write = prot;
  wd_.on_protected_write = prot;
  pie_.on_protected_write = prot;
  for (auto& d : dcc_) {
    Dcc* p = d.get();
    p->on_protected_write = prot;
    p->clk0_hz = [this](unsigned s) { return dcc_clk0(s); };
    p->clk1_hz = [this](unsigned s) { return dcc_clk1(s); };
    p->on_done = [this, p] { emit("dcc", {{"dcc", std::to_string(p->index())}, {"result", "done"}}); };
    p->on_error = [this, p] { emit("dcc", {{"dcc", std::to_string(p->index())}, {"result", "error"}}); };
  }
  gpio_.on_output = [this](unsigned pin, bool lv) {
    emit("gpio_out", {{"pin", std::to_string(pin)}, {"level", lv ? "1" : "0"}});
  };
  set_vector_pie(&pie_);

  build_map();
  init_rom_otp();
  add_timed(&clk_);
  for (Peripheral* p : std::initializer_list<Peripheral*>{timer_[0].get(), timer_[1].get(), timer_[2].get(),
                                                         sci_[0].get(), sci_[1].get(), sci_[2].get(),
                                                         sci_[3].get(), &wd_, dcc_[0].get(), dcc_[1].get(),
                                                         dcc_[2].get()})
    add_timed(p);
}

void Cpu1::build_map() {
  auto stor = [this](uint32_t base, uint32_t size, const char* name) { return add_storage(base, size, name); };
  stor(0x0B00, 0x80, "adc_result");
  add_frame(0x0C00, 8, timer_[0].get());
  add_frame(0x0C08, 8, timer_[1].get());
  add_frame(0x0C10, 8, timer_[2].get());
  add_frame(0x0CE0, 0x20, &pie_);
  add_frame(0x0D00, 0x200, &pie_vectors_, /*notify*/ false);
  stor(0x1000, 0x200, "dma");
  stor(0x1400, 0x80, "cla1");
  stor(0x3000, 0x1000, "clb");
  stor(0x4000, 0x1000, "epwm");
  stor(0x5100, 0xC0, "eqep");
  stor(0x5200, 0x200, "ecap_hrcap");
  stor(0x5C00, 0x30, "dac");
  stor(0x5C80, 0x100, "cmpss");
  stor(0x5E00, 0x100, "sdfm");
  stor(0x6000, 0x80, "mcbsp");
  stor(0x6100, 0x40, "spi");
  stor(0x6340, 0x80, "bgcrc");
  stor(0x6400, 0x20, "pmbus");
  stor(0x6600, 0x800, "fsi");
  add_frame(0x7000, 0x40, &wd_);
  stor(0x7060, 0x10, "nmi");
  stor(0x7070, 0x10, "xint");
  for (unsigned i = 0; i < 4; ++i) add_frame(0x7200 + 0x10 * i, 0x10, sci_[i].get());
  stor(0x7300, 0x80, "i2c");
  stor(0x7400, 0x200, "adc");
  stor(0x7900, 0x20, "inputxbar");
  stor(0x7920, 0x20, "xbar");
  stor(0x7940, 0x20, "syncsoc");
  stor(0x7960, 0x20, "clbinputxbar");
  stor(0x7980, 0x40, "dmaclasrcsel");
  stor(0x7A00, 0x40, "epwmxbar");
  stor(0x7A40, 0x40, "clbxbar");
  stor(0x7A80, 0x40, "outputxbar");
  stor(0x7BC0, 0x40, "clboutputxbar");
  add_frame(0x7C00, 0x300, &gpio_ctrl_, false);
  add_frame(0x7F00, 0x30, &gpio_data_, false);
  add_frame(0x7F80, 0x0C, &gpio_data_read_, false);
  stor(0x40000, 0x1000, "usb");
  stor(0x47000, 0x800, "emif1_regs");   // registers keep what is written (no EMIF device)
  stor(0x47800, 0x800, "emif2_regs");
  stor(0x48000, 0x2000, "cana");        // incl. message RAM 0x49000
  stor(0x4A000, 0x2000, "canb");
  stor(0x57E00, 0x200, "ethercat_ss");
  stor(0x58000, 0x4A00, "mcan");        // message RAM 0x58000, MCANSS 0x5C400, MCAN 0x5C600, ERROR 0x5C800
  ipc_ = stor(map::kIpcCpu, 0x40, "ipc_cpu");
  ipc_->always_on = true;
  stor(map::kIpcCm, 0x40, "ipc_cm");
  StorageFrame* devcfg = stor(0x5D000, 0x200, "devcfg");
  // PARTIDL: QUAL = 3 (production), PIN_COUNT = 7 (337-pin ZWT, as on the controlCARD) [A-D1]
  devcfg->set_reset(0x08, 0x07C0);
  add_frame(0x5D200, 0x100, &clk_);
  add_frame(0x5D300, 0x100, &cpusys_);
  stor(0x5D400, 0x100, "sysstat");
  stor(0x5D500, 0x200, "periphac");
  stor(0x5D700, 0x100, "analogsubsys");
  stor(0x5DC00, 0x400, "cmconf");
  stor(0x5E000, 0x200, "hwbist");
  stor(0x5E200, 0x100, "pbist");
  for (unsigned i = 0; i < 3; ++i) add_frame(map::kDcc0 + map::kDccStride * i, map::kDccStride, dcc_[i].get());
  stor(0x5E800, 0x300, "erad");
  stor(0x5F000, 0x100, "dcsm");
  memcfg_ = stor(0x5F400, 0x200, "memcfg");   // incl. EMIFxCONFIG, ACCESSPROTECTION, MEMORYERROR, ROM regs
  memcfg_->always_on = true;
  StorageFrame* fl = stor(0x5F800, 0x300, "flash0ctrl");
  fl->set_reset(0x22, 0x8001);   // FBPRDY: PUMPRDY | BANKRDY [A-FL1]
  stor(0x5FB00, 0x40, "flash0ecc");
  // EMIF windows: nothing connected (plan decision) -> open bus, "emif_unconnected" once
  add_ext_window(map::kEmif1Cs2, map::kEmif1Cs4End, &emif_none_, "emif1");
  add_ext_window(map::kEmif1Cs0, map::kEmif1Cs0End, &emif_none_, "emif1");
  add_ext_window(map::kEmif2Cs2, map::kEmif2Cs2End, &emif_none_, "emif2");
  add_ext_window(map::kEmif2Cs0, map::kEmif2Cs0End, &emif_none_, "emif2");
}

void Cpu1::init_rom_otp() {
  auto& rom = *rom_;
  auto& otp = *otp_;
  std::fill(rom.begin(), rom.end(), 0xFFFF);
  // Boot ROM model: default ISR = "SB $,UNC"; every CPU vector in 0x3FFFC0.. points to it [A-B3].
  rom[map::kBootRomDefaultIsr - map::kBootRom] = 0x6F00;
  for (unsigned v = 0; v < 32; ++v) {
    const uint32_t o = 0x3FFFC0 - map::kBootRom + 2 * v;
    rom[o] = uint16_t(map::kBootRomDefaultIsr);
    rom[o + 1] = uint16_t(map::kBootRomDefaultIsr >> 16);
  }
  // TI OTP: Device_cal (0x070260) is TI's trim routine; no analog trims in the model, so
  // it is just "LRETR" [A-B4]. UID: fixed pattern.
  std::fill(otp.begin(), otp.end(), 0xFFFF);
  otp[map::kDeviceCal - map::kTiOtp] = 0x0006;
  for (unsigned i = 0; i < 16; ++i) otp[map::kUid - map::kTiOtp + i] = uint16_t(0x3800 + i);
}

// ---------------------------------------------------------------- device-specific bus side effects
bool Cpu1::storage_write_hook(StorageFrame& s, uint32_t off, uint16_t v, bool eallow) {
  if (&s == ipc_ && (off == 0x24 || off == 0x25)) {
    // Flash pump semaphore (PUMPREQUEST at 0x5CE24, 32-bit): KEY 0x5A5A in 31:16 qualifies the write.
    if (off == 0x24) { pump_low_ = v; return true; }
    if (v == 0x5A5A) s.mem()[0x24] = pump_low_ & 3;
    return true;
  }
  if (&s == memcfg_) {
    // xxINIT (0x12 Dx, 0x32 LSx, 0x52 GSx, 0x72 MSGx): RAM init completes at once,
    // INITDONE bits set, RAM cleared [A-M1]. Bits from f2838x hw_memcfg.h.
    static const uint32_t init_regs[] = {0x12, 0x32, 0x52, 0x72};
    for (uint32_t r : init_regs) {
      if (off != r) continue;
      if (!eallow) { protected_write("MEMCFG INIT"); return true; }
      auto clear = [this](uint32_t base, uint32_t n) { for (uint32_t i = 0; i < n; ++i) *ram_ptr(base + i) = 0; };
      for (unsigned b = 0; b < 16; ++b) {
        if (!(v >> b & 1)) continue;
        if (r == 0x12 && b < 4) {   // M0, M1, D0, D1
          static const uint32_t d[4] = {map::kM0, map::kM1, map::kD0, map::kD1};
          clear(d[b], b < 2 ? map::kMSize : map::kDSize);
        }
        if (r == 0x32 && b < map::kLsCount) clear(map::kLs0 + map::kLsSize * b, map::kLsSize);
        if (r == 0x52) clear(map::kGs0 + map::kGsSize * b, map::kGsSize);
        if (r == 0x72) {            // message RAMs written by CPU1
          switch (b) {
            case 0: clear(map::kCpu1ToCpu2Msg, 0x400); break;
            case 7: clear(map::kCpu1ToCpu2Msg + 0x400, 0x400); break;
            case 1: clear(map::kCpuToCla, map::kClaMsgSize); break;
            case 2: clear(map::kClaToCpu, map::kClaMsgSize); break;
            case 5: clear(map::kClaToDma, map::kClaMsgSize); break;
            case 6: clear(map::kDmaToCla, map::kClaMsgSize); break;
            case 8: clear(map::kCpuToCmMsg, 0x400); break;
            case 9: clear(map::kCpuToCmMsg + 0x400, 0x400); break;
            default: break;
          }
        }
      }
      s.mem()[r + 2] |= v;
      return true;
    }
  }
  return false;
}

void Cpu1::after_periph_write(Peripheral* p) {
  if (p == &cpusys_ || p == &clk_) update_clocks();
}

// ---------------------------------------------------------------- reset / boot pins
void Cpu1::reset_hw() {
  clk_.reset();
  clk_.clocks_mut().xtal_hz = cfg_.xtal_hz;
  clk_.recompute();
  cpusys_.reset();
  pie_.reset();
  for (auto& t : timer_) t->reset();
  for (auto& s : sci_) s->reset();
  for (auto& d : dcc_) d->reset();
  wd_.reset();
  gpio_.reset();
  gpio_.set_input(72, cfg_.gpio72);
  gpio_.set_input(84, cfg_.gpio84);
  pump_low_ = 0;
  update_clocks();
}

std::string Cpu1::boot_mode_from_pins() const {
  // Boot mode pins GPIO72/GPIO84 [A-B2]: 1/1 Get mode (OTP unprogrammed -> flash),
  // 1/0 wait boot, 0/1 SCI boot, 0/0 parallel I/O boot.
  if (cfg_.gpio72 && cfg_.gpio84) return "flash";
  if (cfg_.gpio72) return "wait";
  if (cfg_.gpio84) return "sci";
  return "parallel";
}

// ---------------------------------------------------------------- clocks
void Cpu1::update_clocks() {
  const ClockState& s = clk_.clocks();
  cycle_ps_ = s.sysclk_hz > 0 ? double(kPsPerS) / s.sysclk_hz : 1e12;
  timer_[0]->set_clock_hz(s.sysclk_hz);
  timer_[1]->set_clock_hz(s.sysclk_hz);
  double t2 = s.sysclk_hz;
  switch (cpusys_.tmr2_src()) {   // TMR2CLKCTL.TMR2CLKSRCSEL
    case 1: t2 = s.intosc1_hz; break;
    case 2: t2 = s.intosc2_hz; break;
    case 3: t2 = s.x_hz(); break;
    default: break;               // 0 SYSCLK; others not modelled [A-C6]
  }
  timer_[2]->set_clock_hz(t2 / double(1u << cpusys_.tmr2_prescale()));
  for (auto& sc : sci_) sc->set_lspclk_hz(s.lspclk_hz);
  wd_.set_intosc1_hz(s.intosc1_hz);
}

// DCC clock sources (dcc.h DCC_Count0ClockSource / DCC_Count1ClockSource). CPU2 runs from the
// same SYSCLK as CPU1; sources the model has no clock for count nothing (0 Hz) [A-DCC2].
double Cpu1::dcc_clk0(unsigned sel) const {
  const ClockState& s = clk_.clocks();
  switch (sel) {
    case 0x0: return s.x_hz();
    case 0x1: return s.intosc1_hz;
    case 0x2: return s.intosc2_hz;
    case 0x5: case 0x6: return s.sysclk_hz;
    default: return 0.0;
  }
}

double Cpu1::dcc_clk1(unsigned sel) const {
  const ClockState& s = clk_.clocks();
  switch (sel) {
    case 0x0: return s.pllraw_hz;
    case 0x1: return s.auxpllraw_hz;
    case 0x2: return s.intosc1_hz;
    case 0x3: return s.intosc2_hz;
    case 0x5: return s.cmclk_hz;
    case 0x6: case 0x8: return s.sysclk_hz;
    case 0xA: return s.x_hz();          // AUXCLKIN = crystal in the model [A-C7]
    case 0xC: return s.lspclk_hz;
    case 0xE: return s.intosc1_hz / 512.0;
    default: return 0.0;
  }
}

void Cpu1::sci_receive(unsigned i, const SciFrame& f) {
  if (i >= 4) return;
  sync();
  sci_[i]->receive(f);
  schedule();
}

}  // namespace dt::soc::f28388d
