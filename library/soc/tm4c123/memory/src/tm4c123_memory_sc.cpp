// SPDX-License-Identifier: Apache-2.0
#include "dt/soc/tm4c123/memory/tm4c123_memory_sc.hpp"

#include "dt/common/clock.hpp"

#include <algorithm>
#include <cstring>
#include <stdexcept>

#include "dt/soc/tm4c123/memory/bitband.hpp"

namespace dt::soc::tm4c123::memory {

using namespace sc_core;

Tm4c123Memory::Tm4c123Memory(sc_module_name n, const MemoryParams& p)
    : sc_module(n),
      flash("flash"), rom("rom"), sram("sram"), bitband_sram("bitband_sram"),
      bitband_periph("bitband_periph"), eeprom("eeprom"), flash_ctrl("flash_ctrl"),
      sysctl_nv("sysctl_nv"), bitband_bus("bitband_bus"), flash_irq("flash_irq"),
      eeprom_clk_en("eeprom_clk_en"), eeprom_reset("eeprom_reset"), sys_reset("sys_reset"),
      boot_gpio("boot_gpio"), p_(p), flash_(p.flash), eeprom_(p.eeprom),
      sram_(kSramSize, p.sram_fill), pub_(name()) {
  flash_.pub().set_source(std::string(name()) + ".flash");
  eeprom_.pub().set_source(std::string(name()) + ".eeprom");
  rom_.pub().set_source(std::string(name()) + ".rom");

  flash.register_b_transport(this, &Tm4c123Memory::flash_b);
  flash.register_transport_dbg(this, &Tm4c123Memory::flash_dbg);
  flash.register_get_direct_mem_ptr(this, &Tm4c123Memory::flash_dmi);
  rom.register_b_transport(this, &Tm4c123Memory::rom_b);
  rom.register_transport_dbg(this, &Tm4c123Memory::rom_dbg);
  sram.register_b_transport(this, &Tm4c123Memory::sram_b);
  sram.register_transport_dbg(this, &Tm4c123Memory::sram_dbg);
  sram.register_get_direct_mem_ptr(this, &Tm4c123Memory::sram_dmi);
  bitband_sram.register_b_transport(this, &Tm4c123Memory::bb_sram_b);
  bitband_periph.register_b_transport(this, &Tm4c123Memory::bb_periph_b);
  eeprom.register_b_transport(this, &Tm4c123Memory::eeprom_b);
  eeprom.register_transport_dbg(this, &Tm4c123Memory::eeprom_dbg);
  flash_ctrl.register_b_transport(this, &Tm4c123Memory::fctrl_b);
  flash_ctrl.register_transport_dbg(this, &Tm4c123Memory::fctrl_dbg);
  sysctl_nv.register_b_transport(this, &Tm4c123Memory::nv_b);
  sysctl_nv.register_transport_dbg(this, &Tm4c123Memory::nv_dbg);

  flash_.on_array_changed = [this](uint32_t off, uint32_t len) {
    if (!p_.dmi || !running_) return;
    flash->invalidate_direct_mem_ptr(off, off + len - 1);
  };
  flash_.on_irq_changed = [this] { update_irq(); };
  eeprom_.on_irq_changed = [this] {
    if (eeprom_.irq()) flash_.set_eeprom_irq(true);
    update_irq();
  };

  SC_METHOD(op_method);
  sensitive << op_ev_;
  dont_initialize();
  SC_METHOD(irq_method);
  sensitive << irq_ev_;

  power_on();
  if (!load_.ok && p_.fail_on_load_error)
    throw std::runtime_error(std::string(name()) + ": flash load failed: " + load_.error);
}

void Tm4c123Memory::start_of_simulation() {
  running_ = true;
  // Sensitivity on optional ports can only be added once binding is known.
  if (sys_reset.size()) {
    sc_spawn_options o;
    o.spawn_method();
    o.dont_initialize();
    o.set_sensitivity(&sys_reset->value_changed_event());
    sc_spawn([this] { sys_reset_method(); }, "sys_reset_watch", &o);
  }
  if (eeprom_reset.size()) {
    sc_spawn_options o;
    o.spawn_method();
    o.dont_initialize();
    o.set_sensitivity(&eeprom_reset->value_changed_event());
    sc_spawn([this] { eeprom_reset_method(); }, "eeprom_reset_watch", &o);
  }
  const auto& r = load_;
  pub_.emit(0.0, "flash_loaded",
            {{"file", r.file}, {"format", format_name(r.image.format)},
             {"bytes", std::to_string(r.image.total_bytes())}, {"reprogrammed", r.reprogrammed ? "1" : "0"},
             {"symbols", std::to_string(r.image.symbols.all().size())},
             {"entry", r.image.entry ? hex32(*r.image.entry) : ""}});
  for (auto& w : r.warnings) pub_.emit(0.0, "load_warning", {{"text", w}}, dt::obs::Level::Warn);
  pub_.emit(0.0, "boot", {{"source", boot_.from_rom ? "rom" : "flash"}, {"reason", boot_.reason},
                          {"sp", hex32(boot_.initial_sp)}, {"pc", hex32(boot_.reset_pc)},
                          {"pc_symbol", describe(boot_.reset_pc & ~1u)}},
            boot_.rom_boot_loader && rom_.mode() != RomMode::Image ? dt::obs::Level::Error : dt::obs::Level::Info);
}

// ------------------------------------------------------------- power / boot --
void Tm4c123Memory::power_on() {
  if (p_.rom_mode == "image") {
    std::string err;
    if (!rom_.set_image(p_.rom_image, &err)) {
      load_ = PowerOnResult{};
      load_.error = err;
      return;
    }
  } else if (p_.rom_mode == "none") {
    rom_.set_none();
  } else {
    rom_.set_trap();
  }
  std::fill(sram_.begin(), sram_.end(), p_.sram_fill);
  load_ = flash_power_on(flash_, eeprom_, p_.flash_dir);
  for (auto& s : load_.sram_segments)
    std::memcpy(sram_.data() + (s.addr - kSramBase), s.data.data(), s.data.size());
  eeprom_.reset();
  decide_boot();
}

void Tm4c123Memory::decide_boot() {
  // ROM boot sequence, datasheet section 8.2.2 as remembered [DS?, A-27]:
  //  BA is cleared; if BOOTCFG.EN = 0 and the boot pin is at BOOTCFG.POL, or the
  //  word at 0x00000004 is 0xFFFFFFFF, the ROM boot loader runs; otherwise SP and
  //  PC come from flash 0x0 / 0x4.
  // With a real ROM image the ROM code itself does this (BA = 1 at reset).
  flash_.reset(false);  // reload NV registers (BOOTCFG) first
  boot_ = BootInfo{};
  uint32_t w4 = 0;
  flash_.peek(4, reinterpret_cast<uint8_t*>(&w4), 4);
  const uint32_t cfg = flash_.bootcfg();
  const bool pin = boot_gpio.size() ? boot_gpio->read() : !(cfg & nv::BOOTCFG_POL);  // unbound: inactive
  const bool pin_boot = !(cfg & nv::BOOTCFG_EN) && (pin == static_cast<bool>(cfg & nv::BOOTCFG_POL));
  const bool erased = w4 == 0xFFFFFFFFu;
  boot_.rom_boot_loader = pin_boot || erased;
  if (rom_.mode() == RomMode::Image) {
    boot_.from_rom = true;
    boot_.reason = "image ROM";
  } else if (boot_.rom_boot_loader) {
    boot_.from_rom = rom_.mode() == RomMode::Trap;
    boot_.reason = pin_boot ? "boot pin" : "erased flash";
  } else {
    boot_.reason = "flash";
  }
  flash_.set_boot_alias(boot_.from_rom);
  peek32(0, boot_.initial_sp);
  peek32(4, boot_.reset_pc);
  invalidate_flash_dmi();
}

void Tm4c123Memory::system_reset() {
  eeprom_.reset();
  decide_boot();
  update_irq();
}

void Tm4c123Memory::sys_reset_method() {
  if (sys_reset.size() && sys_reset->read()) system_reset();
}
void Tm4c123Memory::eeprom_reset_method() {
  if (eeprom_reset.size() && eeprom_reset->read()) { eeprom_.reset(); update_irq(); }
}

void Tm4c123Memory::invalidate_flash_dmi() {
  if (p_.dmi && running_) flash->invalidate_direct_mem_ptr(0, kFlashSize - 1);
}

bool Tm4c123Memory::peek32(uint32_t addr, uint32_t& v) {
  uint8_t b[4] = {0, 0, 0, 0};
  if (addr + 4 <= kFlashSize) {
    if (flash_.boot_alias()) { if (rom_.read(addr, b, 4, 0, true) != Status::Ok) return false; }
    else flash_.peek(addr, b, 4);
  } else if (addr >= kRomBase && addr - kRomBase + 4 <= rom_.size()) {
    rom_.read(addr - kRomBase, b, 4, 0, true);
  } else if (addr >= kSramBase && addr - kSramBase + 4 <= kSramSize) {
    std::memcpy(b, sram_.data() + (addr - kSramBase), 4);
  } else {
    return false;
  }
  v = static_cast<uint32_t>(dt::common::load_le(b, 4));
  return true;
}

// ------------------------------------------------------------ timing / irq --
void Tm4c123Memory::schedule_ops() {
  double t = -1;
  if (flash_.running()) t = flash_.busy_until();
  if (eeprom_.working()) t = (t < 0) ? eeprom_.busy_until() : std::min(t, eeprom_.busy_until());
  if (t < 0) return;
  const double now = sc_time_stamp().to_seconds();
  op_ev_.notify(dt::common::time_until(t, now));   // rounds up: no zero-time loop (2026-12-18)
}

void Tm4c123Memory::op_method() {
  const double now = sc_time_stamp().to_seconds();
  flash_.advance(now);
  eeprom_.advance(now);
  update_irq();
  schedule_ops();
}

void Tm4c123Memory::update_irq() {
  if (running_) irq_ev_.notify(SC_ZERO_TIME);
}

void Tm4c123Memory::irq_method() {
  if (flash_irq.size() && flash_irq->read() != flash_.irq()) {
    flash_irq->write(flash_.irq());
    pub_.emit(sc_time_stamp().to_seconds(), "irq_change", {{"line", "flash"}, {"level", flash_.irq() ? "1" : "0"}},
              dt::obs::Level::Debug);
  }
}

// ------------------------------------------------------------------ helpers --
tlm::tlm_response_status Tm4c123Memory::to_tlm(Status s) {
  switch (s) {
    case Status::Ok: return tlm::TLM_OK_RESPONSE;
    case Status::AddressError: return tlm::TLM_ADDRESS_ERROR_RESPONSE;
    case Status::GenericError: return tlm::TLM_GENERIC_ERROR_RESPONSE;
    case Status::CommandError: return tlm::TLM_COMMAND_ERROR_RESPONSE;
    case Status::BurstError: return tlm::TLM_BURST_ERROR_RESPONSE;
  }
  return tlm::TLM_GENERIC_ERROR_RESPONSE;
}

bool Tm4c123Memory::instruction(tlm::tlm_generic_payload& gp) {
  dt::common::BusAttr* a = nullptr;
  gp.get_extension(a);
  return a && a->instruction;
}
bool Tm4c123Memory::privileged(tlm::tlm_generic_payload& gp) {
  dt::common::BusAttr* a = nullptr;
  gp.get_extension(a);
  return !a || a->privileged;  // bus.hpp B8
}

// Memories: any length inside the window, no byte enables, streaming = length.
bool Tm4c123Memory::check_simple(tlm::tlm_generic_payload& gp, uint64_t window) {
  if (gp.get_byte_enable_ptr()) { gp.set_response_status(tlm::TLM_BYTE_ENABLE_ERROR_RESPONSE); return false; }
  if (gp.get_streaming_width() < gp.get_data_length()) { gp.set_response_status(tlm::TLM_BURST_ERROR_RESPONSE); return false; }
  if (gp.get_address() + gp.get_data_length() > window) { gp.set_response_status(tlm::TLM_ADDRESS_ERROR_RESPONSE); return false; }
  return true;
}

template <typename RD, typename WR>
unsigned Tm4c123Memory::reg_access(tlm::tlm_generic_payload& gp, bool debug, RD rd, WR wr) {
  const uint64_t addr = gp.get_address();
  const unsigned len = gp.get_data_length();
  unsigned char* p = gp.get_data_ptr();
  if (gp.get_byte_enable_ptr()) { gp.set_response_status(tlm::TLM_BYTE_ENABLE_ERROR_RESPONSE); return 0; }
  if (!(len == 1 || len == 2 || len == 4) || (addr & (len - 1))) {
    gp.set_response_status(tlm::TLM_BURST_ERROR_RESPONSE);
    return 0;
  }
  const uint32_t word = static_cast<uint32_t>(addr & ~3ull);
  const unsigned shift = static_cast<unsigned>(addr & 3) * 8;
  const uint32_t lane = len == 4 ? 0xFFFFFFFFu : ((1u << (len * 8)) - 1) << shift;
  uint32_t v = 0;
  Status s;
  if (gp.is_read()) {
    s = rd(word, v, debug);
    if (s == Status::Ok) dt::common::store_le(p, len, (v & lane) >> shift);
  } else if (gp.is_write()) {
    if (debug) { gp.set_response_status(tlm::TLM_OK_RESPONSE); return 0; }  // no debug writes to registers
    uint32_t old = 0;
    if (len != 4) rd(word, old, true);
    const uint32_t in = static_cast<uint32_t>(dt::common::load_le(p, len)) << shift;
    s = wr(word, (old & ~lane) | (in & lane));
  } else {
    s = Status::Ok;
  }
  gp.set_response_status(to_tlm(s));
  return s == Status::Ok ? len : 0;
}

// -------------------------------------------------------------------- flash --
void Tm4c123Memory::flash_b(tlm::tlm_generic_payload& gp, sc_time& d) {
  if (!check_simple(gp, kFlashSize)) return;
  const uint32_t off = static_cast<uint32_t>(gp.get_address());
  const unsigned len = gp.get_data_length();
  const double t = now_s(d);
  if (gp.is_write()) {  // A-3: only the controller writes the array; a plain store is ignored, no fault
    pub_.emit(t, "flash_direct_write_ignored", {{"addr", hex32(off)}, {"len", std::to_string(len)}}, dt::obs::Level::Warn);
    gp.set_response_status(tlm::TLM_OK_RESPONSE);
    return;
  }
  if (!gp.is_read()) { gp.set_response_status(tlm::TLM_OK_RESPONSE); return; }
  Status s = flash_.boot_alias() ? rom_.read(off, gp.get_data_ptr(), len, t, false)
                                 : flash_.read_array(off, gp.get_data_ptr(), len, instruction(gp), t);
  gp.set_response_status(to_tlm(s));
  if (p_.dmi && !flash_.boot_alias() && !p_.flash.enforce_read_protect) gp.set_dmi_allowed(true);
}

unsigned Tm4c123Memory::flash_dbg(tlm::tlm_generic_payload& gp) {
  const uint64_t a = gp.get_address();
  unsigned len = gp.get_data_length();
  if (a >= kFlashSize) { gp.set_response_status(tlm::TLM_ADDRESS_ERROR_RESPONSE); return 0; }
  len = static_cast<unsigned>(std::min<uint64_t>(len, kFlashSize - a));
  if (gp.is_read()) {
    if (flash_.boot_alias()) rom_.read(static_cast<uint32_t>(a), gp.get_data_ptr(), len, 0, true);
    else flash_.peek(static_cast<uint32_t>(a), gp.get_data_ptr(), len);
  } else if (gp.is_write()) {
    flash_.poke(static_cast<uint32_t>(a), gp.get_data_ptr(), len, true);  // debugger/loader write
  }
  gp.set_response_status(tlm::TLM_OK_RESPONSE);
  return len;
}

bool Tm4c123Memory::flash_dmi(tlm::tlm_generic_payload&, tlm::tlm_dmi& dmi) {
  if (!p_.dmi || flash_.boot_alias() || p_.flash.enforce_read_protect) {
    dmi.set_start_address(0);
    dmi.set_end_address(kFlashSize - 1);
    dmi.set_granted_access(tlm::tlm_dmi::DMI_ACCESS_NONE);
    return false;
  }
  dmi.set_dmi_ptr(flash_.data());
  dmi.set_start_address(0);
  dmi.set_end_address(kFlashSize - 1);
  dmi.set_granted_access(tlm::tlm_dmi::DMI_ACCESS_READ);  // writes must go through b_transport
  dmi.set_read_latency(SC_ZERO_TIME);
  dmi.set_write_latency(SC_ZERO_TIME);
  return true;
}

// ---------------------------------------------------------------------- rom --
void Tm4c123Memory::rom_b(tlm::tlm_generic_payload& gp, sc_time& d) {
  if (!check_simple(gp, p_.rom_window)) return;
  const uint32_t off = static_cast<uint32_t>(gp.get_address());
  if (gp.is_write()) { gp.set_response_status(to_tlm(rom_.write(off, now_s(d)))); return; }
  if (!gp.is_read()) { gp.set_response_status(tlm::TLM_OK_RESPONSE); return; }
  gp.set_response_status(to_tlm(rom_.read(off, gp.get_data_ptr(), gp.get_data_length(), now_s(d), false)));
}

unsigned Tm4c123Memory::rom_dbg(tlm::tlm_generic_payload& gp) {
  if (!gp.is_read()) { gp.set_response_status(tlm::TLM_COMMAND_ERROR_RESPONSE); return 0; }
  const Status s = rom_.read(static_cast<uint32_t>(gp.get_address()), gp.get_data_ptr(), gp.get_data_length(), 0, true);
  gp.set_response_status(to_tlm(s));
  return s == Status::Ok ? gp.get_data_length() : 0;
}

// --------------------------------------------------------------------- sram --
void Tm4c123Memory::sram_b(tlm::tlm_generic_payload& gp, sc_time&) {
  if (!check_simple(gp, kSramSize)) return;
  unsigned char* m = sram_.data() + gp.get_address();
  if (gp.is_read()) std::memcpy(gp.get_data_ptr(), m, gp.get_data_length());
  else if (gp.is_write()) std::memcpy(m, gp.get_data_ptr(), gp.get_data_length());
  gp.set_response_status(tlm::TLM_OK_RESPONSE);
  if (p_.dmi) gp.set_dmi_allowed(true);
}

unsigned Tm4c123Memory::sram_dbg(tlm::tlm_generic_payload& gp) {
  const uint64_t a = gp.get_address();
  if (a >= kSramSize) { gp.set_response_status(tlm::TLM_ADDRESS_ERROR_RESPONSE); return 0; }
  const unsigned len = static_cast<unsigned>(std::min<uint64_t>(gp.get_data_length(), kSramSize - a));
  if (gp.is_read()) std::memcpy(gp.get_data_ptr(), sram_.data() + a, len);
  else if (gp.is_write()) std::memcpy(sram_.data() + a, gp.get_data_ptr(), len);
  gp.set_response_status(tlm::TLM_OK_RESPONSE);
  return len;
}

bool Tm4c123Memory::sram_dmi(tlm::tlm_generic_payload&, tlm::tlm_dmi& dmi) {
  dmi.set_start_address(0);
  dmi.set_end_address(kSramSize - 1);
  if (!p_.dmi) { dmi.set_granted_access(tlm::tlm_dmi::DMI_ACCESS_NONE); return false; }
  dmi.set_dmi_ptr(sram_.data());
  dmi.set_granted_access(tlm::tlm_dmi::DMI_ACCESS_READ_WRITE);
  dmi.set_read_latency(SC_ZERO_TIME);
  dmi.set_write_latency(SC_ZERO_TIME);
  return true;
}

// ----------------------------------------------------------------- bit-band --
void Tm4c123Memory::bb_sram_b(tlm::tlm_generic_payload& gp, sc_time&) {
  const unsigned len = gp.get_data_length();
  if (gp.get_byte_enable_ptr() || !(len == 1 || len == 2 || len == 4) || (gp.get_address() & (len - 1))) {
    gp.set_response_status(tlm::TLM_BURST_ERROR_RESPONSE);
    return;
  }
  const BitbandRef r = bitband_ref(static_cast<uint32_t>(gp.get_address()), len);
  if (r.region_offset + len > kSramSize) { gp.set_response_status(tlm::TLM_ADDRESS_ERROR_RESPONSE); return; }
  uint8_t* m = sram_.data() + r.region_offset;
  uint32_t v = static_cast<uint32_t>(dt::common::load_le(m, len));
  if (gp.is_read()) {
    dt::common::store_le(gp.get_data_ptr(), len, (v >> r.bit) & 1u);
  } else if (gp.is_write()) {
    const bool set = dt::common::load_le(gp.get_data_ptr(), len) & 1u;
    v = set ? (v | (1u << r.bit)) : (v & ~(1u << r.bit));
    dt::common::store_le(m, len, v);
  }
  gp.set_response_status(tlm::TLM_OK_RESPONSE);
}

void Tm4c123Memory::bb_periph_b(tlm::tlm_generic_payload& gp, sc_time& d) {
  const unsigned len = gp.get_data_length();
  if (gp.get_byte_enable_ptr() || !(len == 1 || len == 2 || len == 4) || (gp.get_address() & (len - 1))) {
    gp.set_response_status(tlm::TLM_BURST_ERROR_RESPONSE);
    return;
  }
  if (bitband_bus.size() == 0) {
    pub_.emit(now_s(d), "bitband_unbound", {{"alias_offset", hex32(static_cast<uint32_t>(gp.get_address()))}},
              dt::obs::Level::Error);
    gp.set_response_status(tlm::TLM_ADDRESS_ERROR_RESPONSE);
    return;
  }
  const BitbandRef r = bitband_ref(static_cast<uint32_t>(gp.get_address()), len);
  uint8_t buf[4] = {0, 0, 0, 0};
  tlm::tlm_generic_payload t;
  dt::common::make_access(t, tlm::TLM_READ_COMMAND, kPeriphBase + r.region_offset, buf, len);
  dt::common::BusAttr* attr = nullptr;
  gp.get_extension(attr);
  dt::common::BusAttr local;
  if (attr) { local = *attr; t.set_extension(&local); }
  bitband_bus->b_transport(t, d);
  if (t.get_response_status() != tlm::TLM_OK_RESPONSE) {
    if (attr) t.clear_extension(&local);
    gp.set_response_status(t.get_response_status());
    return;
  }
  uint32_t v = static_cast<uint32_t>(dt::common::load_le(buf, len));
  if (gp.is_read()) {
    dt::common::store_le(gp.get_data_ptr(), len, (v >> r.bit) & 1u);
  } else if (gp.is_write()) {
    const bool set = dt::common::load_le(gp.get_data_ptr(), len) & 1u;
    v = set ? (v | (1u << r.bit)) : (v & ~(1u << r.bit));
    dt::common::store_le(buf, len, v);
    t.set_command(tlm::TLM_WRITE_COMMAND);
    t.set_address(kPeriphBase + r.region_offset);
    t.set_response_status(tlm::TLM_INCOMPLETE_RESPONSE);
    bitband_bus->b_transport(t, d);
  }
  if (attr) t.clear_extension(&local);
  gp.set_response_status(t.get_response_status());
}

// ------------------------------------------------------------------- eeprom --
void Tm4c123Memory::eeprom_b(tlm::tlm_generic_payload& gp, sc_time& d) {
  if (eeprom_clk_en.size() && !eeprom_clk_en->read()) {  // clock gated -> slave error (B5)
    pub_.emit(now_s(d), "eeprom_clock_gated", {{"offset", hex32(static_cast<uint32_t>(gp.get_address()))}},
              dt::obs::Level::Warn);
    gp.set_response_status(tlm::TLM_GENERIC_ERROR_RESPONSE);
    return;
  }
  if (eeprom_reset.size() && eeprom_reset->read()) { gp.set_response_status(tlm::TLM_GENERIC_ERROR_RESPONSE); return; }
  const double t = now_s(d);
  const bool priv = privileged(gp);
  reg_access(gp, false,
             [&](uint32_t o, uint32_t& v, bool dbg) { return eeprom_.reg_read(o, v, t, dbg); },
             [&](uint32_t o, uint32_t v) { return eeprom_.reg_write(o, v, t, priv); });
  schedule_ops();
}

unsigned Tm4c123Memory::eeprom_dbg(tlm::tlm_generic_payload& gp) {
  return reg_access(gp, true,
                    [&](uint32_t o, uint32_t& v, bool) { return eeprom_.reg_read(o, v, 0, true); },
                    [&](uint32_t, uint32_t) { return Status::Ok; });
}

// --------------------------------------------------------- flash controller --
void Tm4c123Memory::fctrl_b(tlm::tlm_generic_payload& gp, sc_time& d) {
  const double t = now_s(d);
  reg_access(gp, false,
             [&](uint32_t o, uint32_t& v, bool dbg) { return flash_.reg_read(o, v, t, dbg); },
             [&](uint32_t o, uint32_t v) { return flash_.reg_write(o, v, t); });
  schedule_ops();
}

unsigned Tm4c123Memory::fctrl_dbg(tlm::tlm_generic_payload& gp) {
  return reg_access(gp, true,
                    [&](uint32_t o, uint32_t& v, bool) { return flash_.reg_read(o, v, 0, true); },
                    [&](uint32_t, uint32_t) { return Status::Ok; });
}

// ------------------------------------------------------- sysctl NV registers --
void Tm4c123Memory::nv_b(tlm::tlm_generic_payload& gp, sc_time& d) {
  const double t = now_s(d);
  const bool ba_before = flash_.boot_alias();
  reg_access(gp, false,
             [&](uint32_t o, uint32_t& v, bool) { return flash_.nv_read(o, v); },
             [&](uint32_t o, uint32_t v) { return flash_.nv_write(o, v, t); });
  if (ba_before != flash_.boot_alias()) invalidate_flash_dmi();
}

unsigned Tm4c123Memory::nv_dbg(tlm::tlm_generic_payload& gp) {
  return reg_access(gp, true,
                    [&](uint32_t o, uint32_t& v, bool) { return flash_.nv_read(o, v); },
                    [&](uint32_t, uint32_t) { return Status::Ok; });
}

}  // namespace dt::soc::tm4c123::memory
