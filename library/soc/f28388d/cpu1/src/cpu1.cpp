// SPDX-License-Identifier: Apache-2.0
// TMS320F28388D CPU1 subsystem: memory map, peripheral frames, clocks, DCC, boot pins.
// The shared C2000 frame (CPU bus, flash folder, boot ROM frame, time loop) is
// dt::soc::c2000::DeviceBase (library/soc/c2000_common).
#include "dt/soc/f28388d/cpu1.hpp"

#include <algorithm>
#include <cstdio>

namespace dt::soc::f28388d {

const std::vector<FlashSector>& flash_sectors() { return c28x_flash_sectors(); }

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
  sh_ = cfg_.shared;
  if (!sh_) {
    own_shared_ = std::make_unique<SharedC28x>();
    sh_ = own_shared_.get();
  }
  // ---- memories (hw_memmap.h, 2838x_FLASH_lnk_cpu1.cmd); RAM order = lookup order
  add_ram("m0m1", map::kM0, 2 * map::kMSize);                   // M0, M1
  add_ram("cla_msg", map::kClaToCpu, 0x100);                    // CLA1->CPU, CPU->CLA1
  add_ram("cla_dma_msg", map::kClaToDma, 0x100);                // CLA1->DMA, DMA->CLA1
  add_ram("ls", map::kLs0, map::kLsSize * map::kLsCount);       // LS0-7 (0x8000..0xBFFF)
  add_ram("d", map::kD0, 2 * map::kDSize);                      // D0, D1 (0xC000..0xCFFF)
  // GS0-15 (0xD000..0x1CFFF), shared with CPU2: CPU1 writes the blocks it owns [A-GS1]
  add_shared_ram("gs", map::kGs0, map::kGsSize * map::kGsCount, sh_->gs.data(),
                 [this](uint32_t a) { return sh_->gs_owner(a) == 0; });
  // CPU1 -> CM, shared with the CM (M4): CPU1 writes, the CM reads [A-CMM1]
  add_shared_ram("cpu_to_cm_msg", map::kCpuToCmMsg, map::kMsgSize, sh_->cpu1_to_cm.data());
  add_shared_ram("cpu1_to_cpu2_msg", map::kCpu1ToCpu2Msg, map::kMsgSize, sh_->cpu1_to_cpu2.data());
  // Written by CPU2: CPU1 only reads it [A-M2]
  add_shared_ram("cpu2_to_cpu1_msg", map::kCpu2ToCpu1Msg, map::kMsgSize, sh_->cpu2_to_cpu1.data(),
                 [](uint32_t) { return false; });
  // Written by the CM (M4); CPU1 can only read it [A-M2].
  add_shared_ram("cm_to_cpu_msg", map::kCmToCpuMsg, map::kMsgSize, sh_->cm_to_cpu1.data(),
                 [](uint32_t) { return false; });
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
  // SCI A-D: the interrupts go to the PIE of the core that owns the SCI (CPUSEL5) [A-SEL3]
  sh_->pie_raise[0] = [this](unsigned g, unsigned b) { pie_.raise(g, b); };
  static const uint8_t sci_irq[4][3] = {{9, 1, 2}, {9, 3, 4}, {8, 5, 6}, {8, 7, 8}};
  for (unsigned i = 0; i < 4; ++i) {
    auto to_owner = [this](unsigned g, unsigned b, unsigned sci) {
      auto& r = sh_->pie_raise[sh_->sci_owner(sci)];
      if (r) r(g, b);
    };
    sci_[i]->on_rx_irq = [to_owner, i] { to_owner(sci_irq[i][0], sci_irq[i][1], i); };
    sci_[i]->on_tx_irq = [to_owner, i] { to_owner(sci_irq[i][0], sci_irq[i][2], i); };
    sci_[i]->on_tx = [this, i](const SciFrame& f) {
      char ch[8];
      std::snprintf(ch, sizeof ch, "0x%02x", f.data);
      emit("sci_tx", {{"sci", std::string(1, char('A' + i))}, {"data", ch},
                      {"cpu", sh_->sci_owner(i) ? "cpu2" : "cpu1"}});
      if (on_sci_tx) on_sci_tx(i, f);
    };
    sh_->sci[i] = sci_[i].get();
    Sci* sp = sci_[i].get();
    sci_frame_[i] = std::make_unique<OwnedFrame>([sp] { return sp; }, [this, i] { return sh_->sci_owner(i) == 0; }, "sci");
    sci_frame_[i]->on_denied = [this, i](bool w) {
      const std::string name = std::string("SCI-") + char('A' + i);
      if (report_once("owner_denied:" + name))
        emit("periph_owner_denied", {{"peripheral", name}, {"owner", "cpu2"}, {"access", w ? "write" : "read"}});
    };
  }
  sh_->gpio = &gpio_;
  gpio_data_.on_denied = [this](unsigned pin) {
    if (report_once("csel_denied:" + std::to_string(pin / 16)))
      emit("gpio_csel_denied", {{"pins", std::to_string(pin) + "-" + std::to_string(pin + 15)}, {"core", "cpu1"}});
  };
  // IPC flags 0-3 from CPU2 -> PIE INT1.13-1.16 (INT_CIPC0..3)
  ipc_view_ = std::make_unique<Ipc28View>(sh_->ipc, 0);
  ipc_view_->counts_time = true;
  ipc_view_->on_denied_write = [this](const std::string& r) {
    if (report_once("ipc_denied:" + r)) emit("ipc_write_denied", {{"register", r}, {"pc", hex32(cpu().regs().pc)}});
  };
  sh_->ipc.to_side[0] = [this](unsigned n) {
    if (n < 4) pie_.raise(1, 13 + n);
  };
  // CPU1<->CM IPC (0x5CE40): flags 0-7 from the CM -> PIE INT11.9-11.16 (INT_CMTOCPUXIPC0..7)
  ipc_cm_view_ = std::make_unique<Ipc28View>(sh_->cm_ipc, 0);
  ipc_cm_view_->has_pump = false;
  ipc_cm_view_->on_denied_write = ipc_view_->on_denied_write;
  sh_->cm_ipc.to_side[0] = [this](unsigned n) {
    if (n < 8) pie_.raise(11, 9 + n);
  };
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
  // ---- control peripherals (M6): F2838x has ePWM1-16, the F2838x sync scheme, 3 eQEP, 8 CMPSS
  c2000::ControlConfig cc;
  cc.epwms = 16;
  cc.f2838x = true;
  cc.vrefhi = cfg_.adc_vrefhi;
  control_ = std::make_unique<c2000::ControlUnits>(cc, gpio_);
  sh_->control = control_.get();
  control_->on_protected_write = prot;
  // interrupts go to the PIE of the owner core (CPUSEL0 ePWM, CPUSEL11 ADC, CPUSEL2 eQEP) [A-SEL3]
  control_->on_irq = [this](c2000::ControlUnits::Unit u, unsigned idx, unsigned g, unsigned b) {
    using U = c2000::ControlUnits::Unit;
    unsigned owner = 0;
    if (u == U::Epwm || u == U::EpwmTz) owner = (sh_->cpusel0 >> (idx - 1)) & 1;
    else if (u == U::Adc) owner = (sh_->cpusel11 >> idx) & 1;
    else owner = (sh_->cpusel2 >> (idx - 1)) & 1;
    auto& r = sh_->pie_raise[owner];
    if (r) r(g, b);
  };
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
  make_i2c_spi();   // M8
  make_emif();
  make_xint();

  build_map();
  init_rom_otp();
  // the control units first: a CPU timer TINT later in the same step finds the ADCs there
  add_timed(control_.get());
  add_timed(&clk_);
  add_timed(ipc_view_.get());   // the CM channel shows this channel's counter [A-CMI2]
  for (Peripheral* p : std::initializer_list<Peripheral*>{timer_[0].get(), timer_[1].get(), timer_[2].get(),
                                                         sci_[0].get(), sci_[1].get(), sci_[2].get(),
                                                         sci_[3].get(), &wd_, dcc_[0].get(), dcc_[1].get(),
                                                         dcc_[2].get()})
    add_timed(p);
  for (auto& m : i2c_) add_timed(m.get());
  for (auto& m : spi_) add_timed(m.get());
  add_timed(&xint_);
}

// XINT1-5: the input X-BAR (CPU1's) feeds the external interrupts of both C28x CPUs.
void Cpu1::make_xint() {
  xint_.on_interrupt = [this](unsigned k) {
    const auto l = c2000::Xint::pie_line(k);
    emit("xint", {{"xint", std::to_string(k)}});
    pie_.raise(l.group, l.index);
  };
  sh_->xint_line[0] = [this](unsigned k, bool lv) { xint_.set_line(k, lv); };
  control_->on_input_xbar = [this](unsigned n, bool lv) {
    const unsigned k = c2000::Xint::from_xbar_input(n);
    if (!k) return;
    for (auto& line : sh_->xint_line)
      if (line) line(k, lv);
  };
}

// I2C A-B and SPI A-D (M8): the modules live here, CPUSEL7 / CPUSEL6 give them to CPU2 (frames
// and interrupts), the bus outside is on_i2c / on_spi.
void Cpu1::make_i2c_spi() {
  auto to_owner = [this](unsigned owner, unsigned g, unsigned b) {
    auto& r = sh_->pie_raise[owner];
    if (r) r(g, b);
  };
  auto note = [this](const char* unit, char n) {
    return [this, unit, n](const std::string& what, const std::string& detail) {
      const std::string name = std::string(unit) + "-" + n;
      if (report_once(what + ":" + name + ":" + detail)) emit(what, {{"unit", name}, {"detail", detail}});
    };
  };
  for (unsigned i = 0; i < 2; ++i) {
    i2c_[i] = std::make_unique<c2000::I2c>(char('A' + i), /*f2838x*/ true);
    c2000::I2c* m = i2c_[i].get();
    m->on_int1 = [this, i, to_owner] { to_owner(sh_->i2c_owner(i), 8, 1 + 2 * i); };
    m->on_int2 = [this, i, to_owner] { to_owner(sh_->i2c_owner(i), 8, 2 + 2 * i); };
    m->on_event = note("I2C", char('A' + i));
    m->on_bus = [this, i](c2000::I2cXfer& x) {
      if (on_i2c) on_i2c(i, x);
      else if (x.op == c2000::I2cXfer::Op::Read) x.data = 0xFF;
      else x.ack = false;
      static const char* ops[] = {"start", "write", "read", "stop"};
      char d[8];
      std::snprintf(d, sizeof d, "0x%02x", x.op == c2000::I2cXfer::Op::Start ? x.addr : x.data);
      emit("i2c", {{"i2c", std::string(1, char('A' + i))}, {"op", ops[unsigned(x.op)]},
                   {x.op == c2000::I2cXfer::Op::Start ? "addr" : "data", d}, {"ack", x.ack ? "1" : "0"}});
    };
    sh_->i2c[i] = m;
    i2c_frame_[i] = std::make_unique<OwnedFrame>([m] { return m; }, [this, i] { return sh_->i2c_owner(i) == 0; }, "i2c");
    i2c_frame_[i]->on_denied = [this, i](bool w) {
      const std::string name = std::string("I2C-") + char('A' + i);
      if (report_once("owner_denied:" + name))
        emit("periph_owner_denied", {{"peripheral", name}, {"owner", "cpu2"}, {"access", w ? "write" : "read"}});
    };
  }
  static const uint8_t spi_irq[4][2] = {{1, 2}, {3, 4}, {9, 10}, {11, 12}};   // PIE group 6
  for (unsigned i = 0; i < 4; ++i) {
    spi_[i] = std::make_unique<c2000::Spi>(char('A' + i));
    c2000::Spi* m = spi_[i].get();
    m->on_rx_irq = [this, i, to_owner] { to_owner(sh_->spi_owner(i), 6, spi_irq[i][0]); };
    m->on_tx_irq = [this, i, to_owner] { to_owner(sh_->spi_owner(i), 6, spi_irq[i][1]); };
    m->on_event = note("SPI", char('A' + i));
    m->on_frame = [this, i](c2000::SpiXfer& x) {
      if (on_spi) on_spi(i, x);
      char d[16];
      std::snprintf(d, sizeof d, "0x%04x/0x%04x", x.mosi, x.miso);
      emit("spi", {{"spi", std::string(1, char('A' + i))}, {"bits", std::to_string(x.bits)}, {"mosi_miso", d}});
    };
    sh_->spi[i] = m;
    spi_frame_[i] = std::make_unique<OwnedFrame>([m] { return m; }, [this, i] { return sh_->spi_owner(i) == 0; }, "spi");
    spi_frame_[i]->on_denied = [this, i](bool w) {
      const std::string name = std::string("SPI-") + char('A' + i);
      if (report_once("owner_denied:" + name))
        emit("periph_owner_denied", {{"peripheral", name}, {"owner", "cpu2"}, {"access", w ? "write" : "read"}});
    };
  }
}

// EMIF1 / EMIF2: events with this CPU's source and clock, denied accesses, and the shared view
// of EMIF1 for CPU2. The windows are mapped in build_map().
void Cpu1::make_emif() {
  for (unsigned i = 0; i < 2; ++i) {
    emif::Emif& e = i ? emif2_ : emif1_;
    const std::string unit = e.kind();
    e.on_event = [this, unit](const std::string& type, std::map<std::string, std::string> d, dt::obs::Level l) {
      d["unit"] = unit;
      d["level"] = dt::obs::level_name(l);
      emit(type, std::move(d));
    };
    emif_regs_[i].on_denied = [this, unit] {
      if (report_once("owner_denied:" + unit))
        emit("periph_owner_denied", {{"peripheral", unit}, {"owner", "cpu2"}, {"access", "write"}});
    };
    emif_config_[i].on_protected_write = [this](const std::string& r) { protected_write(r); };
  }
  sh_->emif1 = &emif1_;
  sh_->emif1_config = &emif1_cfg_;
}

Cpu1::~Cpu1() {
  // the shared part may outlive this CPU1: it no longer reaches CPU1's SCI, GPIO and PIE
  for (auto& p : sh_->sci) p = nullptr;
  for (auto& p : sh_->i2c) p = nullptr;
  for (auto& p : sh_->spi) p = nullptr;
  sh_->gpio = nullptr;
  sh_->pie_raise[0] = nullptr;
  sh_->xint_line[0] = nullptr;
  sh_->control = nullptr;
  sh_->emif1 = nullptr;
  sh_->emif1_config = nullptr;
}

void Cpu1::build_map() {
  auto stor = [this](uint32_t base, uint32_t size, const char* name) { return add_storage(base, size, name); };
  // control peripherals (M6): ePWM, eQEP, CMPSS, ADC (+ results) by owner (CPUSELx), X-BARs CPU1 only
  for (const auto& f : control_->frames()) {
    if (f.base == 0x7900 || f.base == 0x7A00) { add_frame(f.base, f.size, f.p); continue; }
    c2000::Peripheral* p = f.p;
    const uint32_t base = f.base;
    auto fr = std::make_unique<OwnedFrame>([p] { return p; }, [this, base] { return sh_->control_owner(base) == 0; }, p->kind());
    fr->on_denied = [this, base, p](bool w) {
      const std::string name = std::string(p->kind()) + "@" + hex32(base);
      if (report_once("owner_denied:" + name))
        emit("periph_owner_denied", {{"peripheral", name}, {"owner", "cpu2"}, {"access", w ? "write" : "read"}});
    };
    add_frame(f.base, f.size, fr.get());
    control_frames_.push_back(std::move(fr));
  }
  add_frame(0x0C00, 8, timer_[0].get());
  add_frame(0x0C08, 8, timer_[1].get());
  add_frame(0x0C10, 8, timer_[2].get());
  add_frame(0x0CE0, 0x20, &pie_);
  add_frame(0x0D00, 0x200, &pie_vectors_, /*notify*/ false);
  stor(0x1000, 0x200, "dma");
  stor(0x1400, 0x80, "cla1");
  stor(0x3000, 0x1000, "clb");
  stor(0x5200, 0x200, "ecap_hrcap");
  stor(0x5C00, 0x30, "dac");
  stor(0x5E00, 0x100, "sdfm");
  stor(0x6000, 0x80, "mcbsp");
  for (unsigned i = 0; i < 4; ++i) add_frame(0x6100 + 0x10 * i, 0x10, spi_frame_[i].get());   // SPIA-D (M8)
  stor(0x6340, 0x80, "bgcrc");
  stor(0x6400, 0x20, "pmbus");
  stor(0x6600, 0x800, "fsi");
  add_frame(0x7000, 0x40, &wd_);
  stor(0x7060, 0x10, "nmi");
  add_frame(c2000::Xint::kBase, c2000::Xint::kFrameWords, &xint_);
  for (unsigned i = 0; i < 4; ++i) add_frame(0x7200 + 0x10 * i, 0x10, sci_frame_[i].get());
  for (unsigned i = 0; i < 2; ++i) add_frame(0x7300 + 0x40 * i, 0x40, i2c_frame_[i].get());   // I2CA-B (M8)
  stor(0x7920, 0x20, "xbar");
  stor(0x7940, 0x20, "syncsoc");
  stor(0x7960, 0x20, "clbinputxbar");
  stor(0x7980, 0x40, "dmaclasrcsel");
  stor(0x7A40, 0x40, "clbxbar");
  stor(0x7A80, 0x40, "outputxbar");
  stor(0x7BC0, 0x40, "clboutputxbar");
  add_frame(0x7C00, 0x300, &gpio_ctrl_, false);
  add_frame(0x7F00, 0x30, &gpio_data_, false);
  add_frame(0x7F80, 0x0C, &gpio_data_read_, false);
  stor(0x40000, 0x1000, "usb");
  add_frame(emif::kEmif1Base, emif::kFrameWords, &emif_regs_[0]);
  add_frame(emif::kEmif2Base, emif::kFrameWords, &emif_regs_[1]);
  stor(0x48000, 0x2000, "cana");        // incl. message RAM 0x49000
  stor(0x4A000, 0x2000, "canb");
  stor(0x57E00, 0x200, "ethercat_ss");
  stor(0x58000, 0x4A00, "mcan");        // message RAM 0x58000, MCANSS 0x5C400, MCAN 0x5C600, ERROR 0x5C800
  add_frame(map::kIpcCpu, 0x40, ipc_view_.get());
  add_frame(map::kIpcCm, 0x40, ipc_cm_view_.get());
  devcfg_ = stor(0x5D000, 0x200, "devcfg");
  devcfg_->always_on = true;
  // PARTIDL: QUAL = 3 (production), PIN_COUNT = 7 (337-pin ZWT, as on the controlCARD) [A-D1]
  devcfg_->set_reset(0x08, 0x07C0);
  devcfg_->set_reset(0x122, 0x0001);   // CPU2RESCTL.RESET = 1: CPU2 held in reset [A-R1]
  add_frame(0x5D200, 0x100, &clk_);
  add_frame(0x5D300, 0x100, &cpusys_);
  stor(0x5D400, 0x100, "sysstat");
  stor(0x5D500, 0x200, "periphac");
  stor(0x5D700, 0x100, "analogsubsys");
  cmconf_ = stor(map::kCmConf, 0x400, "cmconf");
  cmconf_->always_on = true;
  cmconf_->set_reset(0x00, 0x0001);   // CMRESCTL.RESET = 1, RESETSTS = 0: CM held in reset [A-CMR1]
  stor(0x5E000, 0x200, "hwbist");
  stor(0x5E200, 0x100, "pbist");
  for (unsigned i = 0; i < 3; ++i) add_frame(map::kDcc0 + map::kDccStride * i, map::kDccStride, dcc_[i].get());
  stor(0x5E800, 0x300, "erad");
  stor(0x5F000, 0x100, "dcsm");
  memcfg_ = stor(0x5F400, 0xC0, "memcfg");
  memcfg_->always_on = true;
  add_frame(emif::kEmif1ConfigBase, emif::kConfigWords, &emif_config_[0]);
  add_frame(emif::kEmif2ConfigBase, emif::kConfigWords, &emif_config_[1]);
  stor(0x5F500, 0x100, "memcfg_prot")->always_on = true;   // ACCESSPROTECTION, MEMORYERROR, ROM regs
  StorageFrame* fl = stor(0x5F800, 0x300, "flash0ctrl");
  fl->set_reset(0x22, 0x8001);   // FBPRDY: PUMPRDY | BANKRDY [A-FL1]
  stor(0x5FB00, 0x40, "flash0ecc");
  // EMIF chip-select windows: through the EMIF controller model to the device on the chip select
  auto emif_bus = [](emif::Emif& e) -> ExtBus {
    return [&e](uint32_t a, uint16_t& v, const ExtAccess& x, uint64_t& stall_ps) {
      if (x.debug) return e.debug_access(a, v, x.write);
      return e.cpu_access(a, v, x.write, emif::Master::Cpu1, x.fetch, &stall_ps);
    };
  };
  add_ext_bus(map::kEmif1Cs2, map::kEmif1Cs4End, emif_bus(emif1_), "emif1");
  add_ext_bus(map::kEmif1Cs0, map::kEmif1Cs0End, emif_bus(emif1_), "emif1");
  add_ext_bus(map::kEmif2Cs2, map::kEmif2Cs2End, emif_bus(emif2_), "emif2");
  add_ext_bus(map::kEmif2Cs0, map::kEmif2Cs0End, emif_bus(emif2_), "emif2");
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
void Cpu1::set_cpu2_held(bool hold) {
  const bool changed = hold != cpu2_held_;
  cpu2_held_ = hold;
  devcfg_->mem()[0x122] = hold ? 1 : 0;
  // RSTSTAT.CPU2RES: 1 = CPU2 out of reset (driverlib SysCtl_isCPU2Reset). Out of reset at once [A-R2].
  devcfg_->mem()[0x124] = uint16_t((devcfg_->mem()[0x124] & ~1u) | (hold ? 0 : 1));
  if (changed) {
    emit("cpu2_reset", {{"state", hold ? "held" : "released"}});
    if (on_cpu2_reset_control) on_cpu2_reset_control(hold);
  }
}

void Cpu1::set_cm_held(bool hold) {
  const bool changed = hold != cm_held_;
  cm_held_ = hold;
  // CMRESCTL: RESET (bit 0) as written, RESETSTS (bit 1) = 1 when the CM is out of reset, at
  // once (driverlib SysCtl_isCMReset) [A-CMR2].
  cmconf_->mem()[0x00] = hold ? 0x0001 : 0x0002;
  if (changed) {
    emit("cm_reset", {{"state", hold ? "held" : "released"}});
    if (on_cm_reset_control) on_cm_reset_control(hold);
  }
}

bool Cpu1::storage_write_hook(StorageFrame& s, uint32_t off, uint16_t v, bool eallow) {
  if (&s == cmconf_ && off <= 0x01) {
    // CMRESCTL (32-bit, EALLOW): RESET in bit 0, written only with KEY 0xA5A5 in 31:16
    // (driverlib SysCtl_controlCMReset); RESETSTS read only [A-CMR3].
    if (!eallow) { protected_write("CMRESCTL"); return true; }
    if (off == 0x00) { cmresctl_lo_ = v; return true; }
    if (v == 0xA5A5) set_cm_held(cmresctl_lo_ & 1);
    return true;
  }
  if (&s == devcfg_ && (off == 0xD6 || off == 0xD7 || off == 0xDA || off == 0xDB || (off >= 0xEC && off <= 0xEF))) {
    // CPUSEL0 (ePWM1-16), CPUSEL2 (eQEP1-3), CPUSEL11 (ADCA-D), CPUSEL12 (CMPSS1-8): 32-bit,
    // EALLOW, bit = 1 -> CPU2 (M6). DEVCFGLOCK1 not modelled [A-SEL1].
    if (!eallow) { protected_write("CPUSEL"); return true; }
    s.mem()[off] = v;
    uint16_t* reg = off <= 0xD7 ? &sh_->cpusel0 : off <= 0xDB ? &sh_->cpusel2 : off <= 0xED ? &sh_->cpusel11 : &sh_->cpusel12;
    const char* name = off <= 0xD7 ? "CPUSEL0" : off <= 0xDB ? "CPUSEL2" : off <= 0xED ? "CPUSEL11" : "CPUSEL12";
    if (!(off & 1) && *reg != v) {
      *reg = v;
      emit("periph_owner", {{"register", name}, {"value", hex32(v)}});
    }
    return true;
  }
  if (&s == devcfg_ && (off == 0xE0 || off == 0xE1)) {
    // CPUSEL5 (32-bit, EALLOW): SCI A-D owner in bits 3:0 (0 CPU1, 1 CPU2; sysctl.h
    // SysCtl_selectCPUForPeripheral). DEVCFGLOCK1 not modelled [A-SEL1].
    if (!eallow) { protected_write("CPUSEL5"); return true; }
    s.mem()[off] = v;
    if (off == 0xE0 && sh_->cpusel5 != v) {
      sh_->cpusel5 = v;
      emit("periph_owner", {{"register", "CPUSEL5"}, {"value", hex32(v)}, {"sci_cpu2", hex32(v & 0xF)}});
    }
    return true;
  }
  if (&s == devcfg_ && off >= 0xE2 && off <= 0xE5) {
    // CPUSEL6 (SPIA-D in 3:0), CPUSEL7 (I2CA-B in 1:0): 32-bit, EALLOW, bit = 1 -> CPU2 (M8)
    // (sysctl.h SYSCTL_CPUSEL6_SPI, SYSCTL_CPUSEL7_I2C). DEVCFGLOCK1 not modelled [A-SEL1].
    const char* name = off <= 0xE3 ? "CPUSEL6" : "CPUSEL7";
    if (!eallow) { protected_write(name); return true; }
    s.mem()[off] = v;
    uint16_t* reg = off <= 0xE3 ? &sh_->cpusel6 : &sh_->cpusel7;
    if (!(off & 1) && *reg != v) {
      *reg = v;
      emit("periph_owner", {{"register", name}, {"value", hex32(v)}});
    }
    return true;
  }
  if (&s == devcfg_ && off >= 0x122 && off <= 0x125) {
    // CPU2RESCTL (32-bit, EALLOW): RESET in bit 0, written only with KEY 0xA5A5 in 31:16
    // (driverlib SysCtl_controlCPU2Reset). RSTSTAT/LPMSTAT: read-only here [A-R3].
    if (!eallow) { protected_write("CPU2RESCTL"); return true; }
    if (off == 0x122) { cpu2resctl_lo_ = v; return true; }
    if (off == 0x123 && v == 0xA5A5) set_cpu2_held(cpu2resctl_lo_ & 1);
    return true;
  }
  if (&s == memcfg_ && (off == 0x44 || off == 0x45)) {
    // GSxMSEL (32-bit, EALLOW): bit n = 1 -> CPU2 owns GSn. Lock/commit not modelled [A-GS2].
    if (!eallow) { protected_write("GSXMSEL"); return true; }
    s.mem()[off] = v;
    if (off == 0x44) {
      sh_->gs_msel = v;
      emit("gs_owner", {{"gsxmsel", hex32(v)}});
    }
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
  for (auto& m : i2c_) m->reset();
  for (auto& m : spi_) m->reset();
  for (auto& d : dcc_) d->reset();
  wd_.reset();
  xint_.reset();
  gpio_.reset();
  gpio_.set_input(72, cfg_.gpio72);
  gpio_.set_input(84, cfg_.gpio84);
  control_->reset();   // M6: ePWM, ADC, eQEP, CMPSS, X-BARs
  emif1_.reset();
  emif2_.reset();
  emif1_cfg_.reset();
  emif2_cfg_.reset();
  // Device reset: IPC registers, GS owner selection, CPU2 back into reset [A-R1]
  sh_->reset();
  ipc_view_->reset();
  cpu2resctl_lo_ = 0;
  cpu2_held_ = true;
  ipc_cm_view_->reset();   // device reset: CM back into reset [A-CMR1]
  cmresctl_lo_ = 0;
  cm_held_ = true;
  update_clocks();
  if (on_device_reset) on_device_reset();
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
  for (auto& m : spi_) m->set_lspclk_hz(s.lspclk_hz);   // SPI from LSPCLK, I2C from SYSCLK (M8)
  for (auto& m : i2c_) m->set_sysclk_hz(s.sysclk_hz);
  xint_.set_sysclk_hz(s.sysclk_hz);
  // EPWMCLK = SYSCLK / (CLKCFG PERCLKDIVSEL.EPWMCLKDIV: 0 /1, 1 /2); TBCLKSYNC = PCLKCR0 bit 18 [A-CU1]
  const double epwmclk = (clk_.get(0x26) & 3) ? s.sysclk_hz / 2 : s.sysclk_hz;
  control_->set_clocks(s.sysclk_hz, epwmclk, cpusys_.get(0x23) & 0x4);
  // EMxCLK = SYSCLK / (PERCLKDIVSEL.EMIF1CLKDIV bit 4, EMIF2CLKDIV bit 6: 0 /1, 1 /2) [A-E2]
  emif1_.set_emif_clk_hz((clk_.get(0x26) & 0x10) ? s.sysclk_hz / 2 : s.sysclk_hz);
  emif2_.set_emif_clk_hz((clk_.get(0x26) & 0x40) ? s.sysclk_hz / 2 : s.sysclk_hz);
  wd_.set_intosc1_hz(s.intosc1_hz);
  if (ipc_view_) ipc_view_->set_clock_hz(s.sysclk_hz);
  if (on_sysclk) on_sysclk(s.sysclk_hz);
  if (on_cmclk) on_cmclk(s.cmclk_hz);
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
