// SPDX-License-Identifier: Apache-2.0
// Component factories: manifest type -> C++ model with its parameters.
// One entry per manifest (manifest.yaml params map 1:1 to the C++ Params fields).
#include "dt/sim/board.hpp"

#include <filesystem>

#include "dt/analog/comparator/comparator_sc.hpp"
#include "dt/board_parts/led.hpp"
#include "dt/board_parts/push_button.hpp"
#include "dt/board_parts/reset_button.hpp"
#include "dt/clocks/oscillator/oscillator_sc.hpp"
#include "dt/common/bus_router.hpp"
#include "dt/cpu/cortex_m4f/cortex_m4f_sc.hpp"
#include "dt/i2c/i2c_bus.hpp"
#include "dt/interfaces/rs485/rs485_sc.hpp"
#include "dt/i2c/i2c_mem_slave.hpp"
#include "dt/logic/glue_logic/glue_sc.hpp"
#include "dt/memory/mt25ql256/mt25ql256_sc.hpp"
#include "dt/fpga/cyclone5/cyclone5_fpga.hpp"
#include "dt/soc/f28388d/f28388d_sc.hpp"
#include "dt/can/can_bus.hpp"
#include "dt/power/hot_swap/hot_swap_sc.hpp"
#include "dt/sensors/quadrature_encoder/encoder_sc.hpp"
#include "dt/sensors/tmp100/tmp100_sc.hpp"
#include "dt/supervisors/tps3808/tps3808_sc.hpp"
#include "dt/serial/serial_endpoint.hpp"
#include "dt/soc/tm4c123/adc/adc_sc.hpp"
#include "dt/soc/tm4c123/can/can_sc.hpp"
#include "dt/soc/tm4c123/gpio/gpio_sc.hpp"
#include "dt/soc/tm4c123/hibernation/hib_sc.hpp"
#include "dt/soc/tm4c123/i2c/i2c_sc.hpp"
#include "dt/soc/tm4c123/memory/tm4c123_memory_sc.hpp"
#include "dt/soc/tm4c123/pwm/pwm_sc.hpp"
#include "dt/soc/tm4c123/qei/qei_sc.hpp"
#include "dt/soc/tm4c123/ssi/ssi_sc.hpp"
#include "dt/soc/tm4c123/sysctl/sysctl_sc.hpp"
#include "dt/soc/tm4c123/timer/gptm_sc.hpp"
#include "dt/soc/tm4c123/udma/udma_sc.hpp"
#include "dt/soc/tm4c123/uart/uart_sc.hpp"
#include "dt/soc/tm4c123/watchdog/wdt_sc.hpp"
#include "dt/spi/spi_cs_demux.hpp"
#include "dt/timers/ltc6993/ltc6993_sc.hpp"
#ifdef DT_SIM_HAVE_USB
#include "dt/soc/tm4c123/usb/usb_sc.hpp"
#include "dt/usb/usb_host.hpp"
#endif

using namespace sc_core;

namespace dt::sim {
namespace {

template <typename M>
M* own(Board& b, Component& c, M* m) {
  b.own_module(m);
  c.mod = m;
  c.handle = m;
  return m;
}

struct Register {
  Register(const char* type, Factory f) { factories()[type] = std::move(f); }
};

// ---- interconnect ----------------------------------------------------------------------------
Register r_bus("bus_router", [](Board& b, Component& c, const Params&) {
  own(b, c, new dt::common::BusRouter(c.id.c_str()));
});

// ---- CPU -------------------------------------------------------------------------------------
Register r_cpu("cortex_m4f", [](Board& b, Component& c, const Params& p) {
  dt::cpu::cortex_m4f::Params q;
  q.cpu_hz = p.d("cpu_hz");
  q.core.num_irq = static_cast<unsigned>(p.i("num_irq"));
  q.core.prio_bits = static_cast<unsigned>(p.i("prio_bits"));
  q.core.fpu = p.b("fpu");
  q.core.mpu = p.b("mpu");
  q.core.mpu_regions = static_cast<unsigned>(p.i("mpu_regions"));
  q.core.systick_ref_hz = p.d("systick_ref_hz");
  q.core.systick_calib = static_cast<uint32_t>(p.u("systick_calib"));
  q.core.reset_vtor = static_cast<uint32_t>(p.u("reset_vtor"));
  q.core.bitband = p.b("bitband");
  q.core.semihosting = p.b("semihosting");
  q.core.unaligned_trap_reset = p.b("unaligned_trap_reset");
  q.quantum_s = p.d("quantum_s");
  q.master_id = static_cast<uint32_t>(p.u("master_id"));
  q.reset_on_sysresetreq = p.b("reset_on_sysresetreq");
  q.trace_instructions = p.b("trace_instructions");
  q.sync_on_periph_write = p.b("sync_on_periph_write");
  own(b, c, new dt::cpu::cortex_m4f::CortexM4F(c.id.c_str(), q));
});

// ---- memory ----------------------------------------------------------------------------------
Register r_mem("tm4c123_memory", [](Board& b, Component& c, const Params& p) {
  dt::soc::tm4c123::memory::MemoryParams q;
  // Board flash section wins over the component parameter (architecture: flash.dir).
  const YAML::Node& f = b.flash_node();
  std::string tgt = f && f["target"] ? f["target"].as<std::string>() : std::string();
  tgt = tgt.substr(0, tgt.find('.'));  // "mem" or "mem.flash"
  const bool is_target = tgt == c.id;
  q.flash_dir.dir = (is_target || !b.options().flash_dir.empty()) && !b.flash_dir().empty()
                        ? b.flash_dir() : b.resolve_path(p.s("flash_dir"));
  q.flash_dir.file = p.s("flash_file");
  q.flash_dir.state_dir = b.resolve_path(p.s("state_dir"));
  q.flash_dir.reprogram = p.s("reprogram");
  q.flash_dir.bin_base = static_cast<uint32_t>(p.u("bin_base"));
  q.flash_dir.persist = p.b("persist");
  q.rom_mode = p.s("rom_mode");
  q.rom_image = b.resolve_path(p.s("rom_image"));
  q.rom_window = static_cast<uint32_t>(p.u("rom_window"));
  q.sram_fill = static_cast<uint8_t>(p.u("sram_fill"));
  q.flash.prog_word_s = p.d("flash_prog_word_s");
  q.flash.erase_block_s = p.d("flash_erase_block_s");
  q.flash.mass_erase_s = p.d("flash_mass_erase_s");
  q.flash.enforce_read_protect = p.b("enforce_read_protect");
  q.eeprom.write_word_s = p.d("eeprom_write_word_s");
  q.dmi = p.b("dmi");
  own(b, c, new dt::soc::tm4c123::memory::Tm4c123Memory(c.id.c_str(), q));
});

// ---- system control --------------------------------------------------------------------------
Register r_sysctl("tm4c123_sysctl", [](Board& b, Component& c, const Params& p) {
  dt::soc::tm4c123::sysctl::Params q;
  auto& k = q.core;
  k.mosc_hz = p.d("mosc_hz"); k.piosc_hz = p.d("piosc_hz"); k.lfiosc_hz = p.d("lfiosc_hz");
  k.hib_osc_hz = p.d("hib_osc_hz"); k.pll_lock_s = p.d("pll_lock_s"); k.usbpll_lock_s = p.d("usbpll_lock_s");
  k.mosc_startup_s = p.d("mosc_startup_s"); k.pr_delay_cycles = static_cast<unsigned>(p.i("pr_delay_cycles"));
  k.max_sysclk_hz = p.d("max_sysclk_hz");
  auto u32 = [&](const char* n) { return static_cast<uint32_t>(p.u(n)); };
  k.did0 = u32("did0"); k.did1 = u32("did1"); k.dc0 = u32("dc0"); k.dc1 = u32("dc1"); k.dc2 = u32("dc2");
  k.dc3 = u32("dc3"); k.dc4 = u32("dc4"); k.dc5 = u32("dc5"); k.dc6 = u32("dc6"); k.dc7 = u32("dc7");
  k.dc8 = u32("dc8"); k.dc9 = u32("dc9"); k.nvmstat = u32("nvmstat"); k.sysprop = u32("sysprop");
  k.piosc_default_trim = u32("piosc_default_trim"); k.rcc_reset = u32("rcc_reset");
  k.rcc2_reset = u32("rcc2_reset"); k.dslpclkcfg_reset = u32("dslpclkcfg_reset");
  k.gpiohbctl_reset = u32("gpiohbctl_reset"); k.resc_after_por = u32("resc_after_por");
  q.reset_hold_s = p.d("reset_hold_s");
  q.reserved_reads_zero = p.b("reserved_reads_zero");
  q.access_latency_s = p.d("access_latency_s");
  own(b, c, new dt::soc::tm4c123::sysctl::Sysctl(c.id.c_str(), q));
});

// ---- GPIO ------------------------------------------------------------------------------------
Register r_gpio("tm4c123_gpio_port", [](Board& b, Component& c, const Params& p) {
  namespace g = dt::soc::tm4c123::gpio;
  g::Params q;
  const std::string port = p.s("port");
  if (port.size() != 1) throw SimError(p.who() + ".params.port: one letter A..F");
  q.port = g::PortConfig::tm4c123(port[0]);
  q.port.floating_reads_high = p.b("floating_reads_high");
  q.port.reserved_access_faults = p.b("reserved_access_faults");
  if (p.has("commit_locked")) q.port.commit_locked = static_cast<uint8_t>(p.u("commit_locked"));
  if (p.has("pctl_reset")) q.port.pctl_reset = static_cast<uint32_t>(p.u("pctl_reset"));
  q.access_latency = sc_time(p.d("access_latency_ns"), SC_NS);
  auto* m = own(b, c, new g::GpioPort(c.id.c_str(), q));
  c.bind_special = [m](const Endpoint& to, sc_signal_in_if<bool>& sig, const YAML::Node& conn) {
    if (to.port != "alt" || to.index < 0) return false;
    m->bind_alt(static_cast<unsigned>(to.index), conn["pmc"].as<uint8_t>(), sig);
    return true;
  };
});

// ---- UART + serial endpoint ------------------------------------------------------------------
Register r_uart("tm4c123_uart", [](Board& b, Component& c, const Params& p) {
  dt::soc::tm4c123::uart::Params q;
  q.index = static_cast<unsigned>(p.i("index"));
  q.sysclk_hz = p.d("sysclk_hz");
  q.flow_control = static_cast<int>(p.i("flow_control"));
  q.reserved_access = p.s("reserved_access");
  q.rx_timeout_bits = static_cast<unsigned>(p.i("rx_timeout_bits"));
  own(b, c, new dt::soc::tm4c123::uart::Uart(c.id.c_str(), q));
});
Register r_icdi("icdi_vcp", [](Board& b, Component& c, const Params& p) {
  dt::serial::EndpointParams q;
  q.mode = p.s("mode"); q.baud = p.d("baud"); q.default_baud = p.d("default_baud");
  q.data_bits = static_cast<unsigned>(p.i("data_bits")); q.parity = p.s("parity");
  q.stop_bits = static_cast<unsigned>(p.i("stop_bits")); q.char_gap_s = p.d("char_gap_s");
  q.tcp_host = p.s("tcp_host"); q.tcp_port = static_cast<unsigned>(p.i("tcp_port"));
  q.pty_link = p.s("pty_link"); q.poll_interval_s = p.d("poll_interval_s");
  q.realtime = p.b("realtime"); q.log_bytes = p.b("log_bytes");
  own(b, c, new dt::serial::SerialEndpoint(c.id.c_str(), q));
});

// ---- timers ----------------------------------------------------------------------------------
Register r_gptm("tm4c123_gptm", [](Board& b, Component& c, const Params& p) {
  dt::soc::tm4c123::timer::Params q;
  q.index = static_cast<unsigned>(p.i("index"));
  q.sysclk_hz = p.d("sysclk_hz"); q.rtc_clk_hz = p.d("rtc_clk_hz");
  q.reserved_access = p.s("reserved_access"); q.access_latency_ns = p.d("access_latency_ns");
  q.pulse_ns = p.d("pulse_ns");
  own(b, c, new dt::soc::tm4c123::timer::Gptm(c.id.c_str(), q));
});
Register r_wdt("tm4c123_watchdog", [](Board& b, Component& c, const Params& p) {
  dt::soc::tm4c123::watchdog::Params q;
  q.index = static_cast<unsigned>(p.i("index")); q.clk_hz = p.d("clk_hz");
  q.wrc_cycles = static_cast<unsigned>(p.i("wrc_cycles")); q.drop_busy_writes = p.b("drop_busy_writes");
  q.reserved_access = p.s("reserved_access"); q.access_latency_ns = p.d("access_latency_ns");
  q.pulse_ns = p.d("pulse_ns");
  own(b, c, new dt::soc::tm4c123::watchdog::Watchdog(c.id.c_str(), q));
});

// ---- analog / serial peripherals -------------------------------------------------------------
Register r_adc("tm4c123_adc", [](Board& b, Component& c, const Params& p) {
  namespace a = dt::soc::tm4c123::adc;
  a::Params q;
  q.core = a::Config::tm4c123(static_cast<unsigned>(p.i("instance")));
  q.core.vref = p.d("vref"); q.core.default_clk_hz = p.d("default_clk_hz");
  q.core.noise_lsb = p.d("noise_lsb"); q.core.noise_seed = static_cast<uint32_t>(p.u("noise_seed"));
  q.core.reserved_access_faults = p.b("reserved_access_faults");
  q.core.pp_reset = static_cast<uint32_t>(p.u("pp_reset"));
  q.access_latency = sc_time(p.d("access_latency_ns"), SC_NS);
  own(b, c, new a::Adc(c.id.c_str(), q));
});
Register r_ssi("tm4c123_ssi", [](Board& b, Component& c, const Params& p) {
  dt::soc::tm4c123::ssi::Params q;
  q.index = static_cast<unsigned>(p.i("index")); q.sysclk_hz = p.d("sysclk_hz");
  q.reserved_access = p.s("reserved_access");
  q.rx_timeout_clocks = static_cast<unsigned>(p.i("rx_timeout_clocks"));
  q.frame_gap_clocks = static_cast<unsigned>(p.i("frame_gap_clocks"));
  own(b, c, new dt::soc::tm4c123::ssi::Ssi(c.id.c_str(), q));
});
Register r_i2c("tm4c123_i2c", [](Board& b, Component& c, const Params& p) {
  dt::soc::tm4c123::i2c::Params q;
  q.index = static_cast<unsigned>(p.i("index")); q.sysclk_hz = p.d("sysclk_hz");
  q.reserved_access = p.s("reserved_access");
  own(b, c, new dt::soc::tm4c123::i2c::I2c(c.id.c_str(), q));
});
Register r_pwm("tm4c123_pwm", [](Board& b, Component& c, const Params& p) {
  dt::soc::tm4c123::pwm::Params q;
  q.index = static_cast<unsigned>(p.i("index")); q.pwm_clk_hz = p.d("pwm_clk_hz");
  q.output_mode = p.s("output_mode"); q.reserved_access = p.s("reserved_access");
  own(b, c, new dt::soc::tm4c123::pwm::Pwm(c.id.c_str(), q));
});
Register r_qei("tm4c123_qei", [](Board& b, Component& c, const Params& p) {
  dt::soc::tm4c123::qei::Params q;
  q.index = static_cast<unsigned>(p.i("index")); q.sysclk_hz = p.d("sysclk_hz");
  q.reserved_access = p.s("reserved_access");
  own(b, c, new dt::soc::tm4c123::qei::Qei(c.id.c_str(), q));
});
Register r_udma("tm4c123_udma", [](Board& b, Component& c, const Params& p) {
  dt::soc::tm4c123::udma::Params q;
  q.clk_hz = p.d("clk_hz"); q.arb_overhead_cycles = static_cast<unsigned>(p.i("arb_overhead_cycles"));
  q.element_cycles = static_cast<unsigned>(p.i("element_cycles"));
  q.master_id = static_cast<unsigned>(p.i("master_id")); q.reserved_access = p.s("reserved_access");
  q.access_latency_ns = p.d("access_latency_ns"); q.pulse_ns = p.d("pulse_ns");
  own(b, c, new dt::soc::tm4c123::udma::Udma(c.id.c_str(), q));
});
Register r_hib("tm4c123_hibernation", [](Board& b, Component& c, const Params& p) {
  dt::soc::tm4c123::hibernation::Params q;
  q.osc_hz = p.d("osc_hz"); q.wrc_cycles = static_cast<unsigned>(p.i("wrc_cycles"));
  q.drop_busy_writes = p.b("drop_busy_writes"); q.osc_startup_s = p.d("osc_startup_s");
  q.bat_check_s = p.d("bat_check_s"); q.vbat_v = p.d("vbat_v"); q.wake_pullup = p.b("wake_pullup");
  q.por_hold_s = p.d("por_hold_s"); q.reset_clears = p.b("reset_clears");
  q.reserved_access = p.s("reserved_access"); q.access_latency_ns = p.d("access_latency_ns");
  own(b, c, new dt::soc::tm4c123::hibernation::Hibernation(c.id.c_str(), q));
});
Register r_can("tm4c123_can", [](Board& b, Component& c, const Params& p) {
  dt::soc::tm4c123::can::Params q;
  q.index = static_cast<unsigned>(p.i("index")); q.sysclk_hz = p.d("sysclk_hz");
  q.bitrate_tolerance = p.d("bitrate_tolerance"); q.reserved_access = p.s("reserved_access");
  own(b, c, new dt::soc::tm4c123::can::Can(c.id.c_str(), q));
});
Register r_canbus("can_bus", [](Board& b, Component& c, const Params&) {
  own(b, c, new dt::can::CanBus(c.id.c_str()));
});
#ifdef DT_SIM_HAVE_USB
Register r_usb("tm4c123_usb", [](Board& b, Component& c, const Params& p) {
  dt::soc::tm4c123::usb::Params q;
  if (p.has("reserved_access")) q.reserved_access = p.s("reserved_access");
  own(b, c, new dt::soc::tm4c123::usb::Usb(c.id.c_str(), q));
});
Register r_usbhost("usb_host", [](Board& b, Component& c, const Params& p) {
  dt::usb::UsbHostParams q;
  q.auto_enumerate = p.b("auto_enumerate");
  q.sof = p.b("sof");
  q.host.address = static_cast<uint8_t>(p.u("address"));
  own(b, c, new dt::usb::UsbHost(c.id.c_str(), q));
});
#endif

// ---- generic links ---------------------------------------------------------------------------
Register r_i2cbus("i2c_bus", [](Board& b, Component& c, const Params&) {
  own(b, c, new dt::i2c::I2cBus(c.id.c_str()));
});
Register r_i2cmem("i2c_mem_slave", [](Board& b, Component& c, const Params& p) {
  dt::i2c::I2cMemSlave::Params q;
  q.address = static_cast<uint8_t>(p.u("address")); q.size = static_cast<unsigned>(p.u("size"));
  q.pointer_bytes = static_cast<unsigned>(p.u("pointer_bytes")); q.stretch_s = p.d("stretch_s");
  q.max_scl_hz = p.d("max_scl_hz");
  own(b, c, new dt::i2c::I2cMemSlave(c.id.c_str(), q));
});
Register r_spidemux("spi_cs_demux", [](Board& b, Component& c, const Params& p) {
  dt::spi::SpiCsDemux::Params q;
  q.slaves = static_cast<unsigned>(p.u("slaves"));
  YAML::Node em = p.node("end_marker");
  if (em && em.IsSequence()) for (auto e : em) q.end_marker.push_back(e.as<bool>());
  own(b, c, new dt::spi::SpiCsDemux(c.id.c_str(), q));
});

// ---- board parts / sensors -------------------------------------------------------------------
Register r_led("led", [](Board& b, Component& c, const Params& p) {
  dt::board_parts::LedParams q;
  q.active_high = p.b("active_high"); q.color = p.s("color");
  own(b, c, new dt::board_parts::Led(c.id.c_str(), q));
});
Register r_rgb("rgb_led", [](Board& b, Component& c, const Params& p) {
  dt::board_parts::RgbLedParams q;
  q.active_high = p.b("active_high");
  own(b, c, new dt::board_parts::RgbLed(c.id.c_str(), q));
});
Register r_btn("push_button", [](Board& b, Component& c, const Params& p) {
  dt::board_parts::PushButtonParams q;
  q.active_low = p.b("active_low"); q.bounce_s = p.d("bounce_s");
  q.bounce_edges = static_cast<unsigned>(p.i("bounce_edges")); q.seed = static_cast<uint32_t>(p.u("seed"));
  q.start_pressed = p.b("start_pressed");
  own(b, c, new dt::board_parts::PushButton(c.id.c_str(), q));
});
Register r_rst("reset_button", [](Board& b, Component& c, const Params&) {
  own(b, c, new dt::board_parts::ResetButton(c.id.c_str()));
});
Register r_enc("quadrature_encoder", [](Board& b, Component& c, const Params& p) {
  dt::sensors::quadrature_encoder::Params q;
  q.lines = static_cast<uint32_t>(p.u("lines")); q.index = p.b("index"); q.reverse = p.b("reverse");
  q.angle0_deg = p.d("angle0_deg");
  own(b, c, new dt::sensors::quadrature_encoder::QuadratureEncoder(c.id.c_str(), q));
});
Register r_tmp100("tmp100", [](Board& b, Component& c, const Params& p) {
  namespace t = dt::sensors::tmp100;
  t::Params q;
  q.core.add0 = t::pin_from_string(p.s("add0")); q.core.add1 = t::pin_from_string(p.s("add1"));
  q.core.max_conversion_time = p.s("conversion_time") == "max";
  q.core.interrupt_clear_any_read = p.s("interrupt_clear") != "temperature_read";
  q.core.general_call = p.b("general_call");
  q.core.offset_c = p.d("offset_c"); q.core.noise_c_rms = p.d("noise_c_rms");
  q.core.noise_seed = static_cast<uint32_t>(p.u("noise_seed"));
  q.core.max_scl_hz = p.d("max_scl_hz"); q.core.max_scl_hs_hz = p.d("max_scl_hs_hz");
  q.temp_mode = p.s("temp_mode"); q.temp_c = p.d("temp_c"); q.ramp_c_per_s = p.d("ramp_c_per_s");
  YAML::Node pr = p.node("profile");
  if (pr && pr.IsSequence())
    for (auto pt : pr) q.profile.emplace_back(pt[0].as<double>(), pt[1].as<double>());
  own(b, c, new t::Tmp100(c.id.c_str(), q));
});
Register r_tps3808("tps3808", [](Board& b, Component& c, const Params& p) {
  namespace t = dt::supervisors::tps3808;
  t::Params q;
  q.core.vit_v = p.d("vit_v"); q.core.vit_error_pct = p.d("vit_error_pct");
  q.core.hysteresis_pct = p.d("hysteresis_pct");
  q.core.r1_ohm = p.d("r1_ohm"); q.core.r2_ohm = p.d("r2_ohm");
  q.core.ct = t::ct_from_string(p.s("ct")); q.core.ct_nf = p.d("ct_nf");
  q.core.delay_corner = t::corner_from_string(p.s("delay_corner")); q.core.delay_s = p.d("delay_s");
  q.core.sense_delay_s = p.d("sense_delay_s"); q.core.mr_delay_s = p.d("mr_delay_s");
  q.core.vdd_min_v = p.d("vdd_min_v"); q.core.vpor_v = p.d("vpor_v");
  q.core.vdd_v = p.d("vdd_v"); q.core.vmon_v = p.d("vmon_v");
  q.reset_pullup = p.b("reset_pullup");
  own(b, c, new t::Tps3808(c.id.c_str(), q));
});

Register r_ltc6993("ltc6993", [](Board& b, Component& c, const Params& p) {
  namespace l = dt::timers::ltc6993;
  l::Params q;
  q.core.variant = static_cast<int>(p.i("variant"));
  q.core.rset_ohm = p.d("rset_ohm"); q.core.tout_s = p.d("tout_s");
  q.core.divcode = static_cast<int>(p.i("divcode"));
  q.core.div_r1_ohm = p.d("div_r1_ohm"); q.core.div_r2_ohm = p.d("div_r2_ohm");
  q.core.tout_error_pct = p.d("tout_error_pct"); q.core.tpd_s = p.d("tpd_s");
  q.core.twidth_s = p.d("twidth_s"); q.core.tretrig_s = p.d("tretrig_s");
  q.core.startup_s = p.d("startup_s"); q.core.powered_at_start = p.b("powered_at_start");
  own(b, c, new l::Ltc6993(c.id.c_str(), q));
});

// ---- common board parts: comparator, hot-swap, oscillator ----------------------------------
Register r_comparator("comparator", [](Board& b, Component& c, const Params& p) {
  namespace k = dt::analog::comparator;
  k::Params q;
  q.core.output = k::output_from_string(p.s("output"));
  q.core.vref_v = p.d("vref_v"); q.core.vref_error_pct = p.d("vref_error_pct");
  q.core.ref_to = k::ref_to_from_string(p.s("ref_to"));
  q.core.in_p_scale = p.d("in_p_scale"); q.core.in_n_scale = p.d("in_n_scale");
  q.core.offset_v = p.d("offset_v"); q.core.hysteresis_v = p.d("hysteresis_v");
  q.core.tpd_lh_s = p.d("tpd_lh_s"); q.core.tpd_hl_s = p.d("tpd_hl_s");
  q.core.vdd_min_v = p.d("vdd_min_v"); q.core.vdd_v = p.d("vdd_v");
  q.core.in_p_v = p.d("in_p_v"); q.core.in_n_v = p.d("in_n_v");
  q.out_pullup = p.b("out_pullup");
  own(b, c, new k::Comparator(c.id.c_str(), q));
});

Register r_hot_swap("hot_swap", [](Board& b, Component& c, const Params& p) {
  namespace h = dt::power::hot_swap;
  h::Params q;
  q.core.en_active_low = p.b("en_active_low");
  q.core.fault_mode = h::fault_mode_from_string(p.s("fault_mode"));
  q.core.uvlo_rise_v = p.d("uvlo_rise_v"); q.core.uvlo_hys_v = p.d("uvlo_hys_v");
  q.core.ron_ohm = p.d("ron_ohm"); q.core.ifault_a = p.d("ifault_a"); q.core.imax_a = p.d("imax_a");
  q.core.ct_nf = p.d("ct_nf"); q.core.fault_time_s = p.d("fault_time_s");
  q.core.retry_time_s = p.d("retry_time_s"); q.core.start_time_s = p.d("start_time_s");
  q.core.pg_threshold_v = p.d("pg_threshold_v"); q.core.imon_ratio = p.d("imon_ratio");
  q.core.imon_r_ohm = p.d("imon_r_ohm"); q.core.imon_clamp_v = p.d("imon_clamp_v");
  q.core.enabled = p.b("enabled"); q.core.vin_v = p.d("vin_v"); q.core.iload_a = p.d("iload_a");
  q.pg_pullup = p.b("pg_pullup"); q.flt_pullup = p.b("flt_pullup");
  q.pg_active_low = p.b("pg_active_low"); q.flt_active_low = p.b("flt_active_low");
  own(b, c, new h::HotSwap(c.id.c_str(), q));
});

Register r_oscillator("oscillator", [](Board& b, Component& c, const Params& p) {
  namespace o = dt::clocks::oscillator;
  o::Params q;
  q.core.freq_hz = p.d("freq_hz"); q.core.stability_ppm = p.d("stability_ppm");
  q.core.corner = o::corner_from_string(p.s("corner")); q.core.ppm_offset = p.d("ppm_offset");
  q.core.startup_s = p.d("startup_s");
  q.core.enable_mode = o::enable_mode_from_string(p.s("enable_mode"));
  q.core.enable_time_s = p.d("enable_time_s"); q.core.vdd_min_v = p.d("vdd_min_v");
  q.core.enabled = p.b("enabled"); q.core.vdd_v = p.d("vdd_v");
  own(b, c, new o::Oscillator(c.id.c_str(), q));
});

Register r_glue("glue_logic", [](Board& b, Component& c, const Params& p) {
  namespace g = dt::logic::glue_logic;
  g::Params q;
  q.core.part = g::part_from_string(p.s("part"));
  q.core.function = g::function_from_string(p.s("function"));
  q.core.channels = static_cast<int>(p.i("channels"));
  q.core.oe_groups = static_cast<int>(p.i("oe_groups"));
  q.core.oe_active_low = p.b("oe_active_low"); q.core.dir_high_a_to_b = p.b("dir_high_a_to_b");
  q.core.output = g::output_from_string(p.s("output"));
  q.core.unpowered = g::unpowered_from_string(p.s("unpowered_output"));
  q.core.tpd_s = p.d("tpd_s"); q.core.ten_s = p.d("ten_s"); q.core.tdis_s = p.d("tdis_s");
  q.core.vcc_min_v = p.d("vcc_min_v"); q.core.vcca_v = p.d("vcca_v"); q.core.vccb_v = p.d("vccb_v");
  own(b, c, new g::GlueLogic(c.id.c_str(), q));
});

Register r_rs485("rs485_transceiver", [](Board& b, Component& c, const Params& p) {
  namespace x = dt::interfaces::rs485;
  x::Params q;
  if (!x::parse_part(p.s("part"), q.core.part))
    throw SimError(p.who() + ".params.part: LTC2855, ADM2682E or ADM2491E (ordering suffix allowed)");
  q.level = p.s("level");
  q.core.de = p.b("de"); q.core.re_n = p.b("re_n"); q.core.te = p.b("te");
  q.core.bus_side_powered = p.b("bus_side_powered");
  q.core.external_termination = p.b("external_termination");
  q.core.failsafe_bias = p.b("failsafe_bias");
  q.core.prop_delays = p.b("prop_delays");
  q.core.indeterminate_high = p.s("indeterminate_level") == "high";
  own(b, c, new x::Rs485Transceiver(c.id.c_str(), q));
});


// ---- TMS320F28388D (M7): CPU1 + CPU2 + CM; firmware from <flash>/cpu1, cpu2, cm ---------------
Register r_f28388d("ti_f28388d", [](Board& b, Component& c, const Params& p) {
  namespace f = dt::soc::f28388d;
  namespace fs = std::filesystem;
  // Board flash section wins over the component parameter (as tm4c123_memory).
  const YAML::Node& fl = b.flash_node();
  std::string tgt = fl && fl["target"] ? fl["target"].as<std::string>() : std::string();
  tgt = tgt.substr(0, tgt.find('.'));
  const bool is_target = tgt == c.id;
  const std::string dir = (is_target || !b.options().flash_dir.empty()) && !b.flash_dir().empty()
                              ? b.flash_dir() : b.resolve_path(p.s("flash_dir"));
  f::F28388dConfig q;
  q.cpu1.flash_dir = (fs::path(dir) / "cpu1").string();
  if (fs::is_directory(fs::path(dir) / "cpu2")) q.cpu2.flash_dir = (fs::path(dir) / "cpu2").string();
  if (fs::is_directory(fs::path(dir) / "cm")) q.cm.flash_dir = (fs::path(dir) / "cm").string();
  q.cpu1.persist_flash = q.cpu2.persist_flash = p.b("persist_flash");
  q.cpu1.boot = p.s("boot");
  q.cpu1.gpio72 = p.b("gpio72");
  q.cpu1.gpio84 = p.b("gpio84");
  q.cpu1.xtal_hz = p.d("xtal_hz");
  q.cpu1.adc_vrefhi = p.d("adc_vrefhi_v");
  q.cpu1.stop_on_estop = q.cpu2.stop_on_estop = p.b("stop_on_estop");
  q.sync_ps = static_cast<uint64_t>(p.d("sync_s") * 1e12 + 0.5);
  own(b, c, new f::F28388D(c.id.c_str(), q, sc_time(p.d("quantum_s"), SC_SEC)));
});

// ---- serial NOR flash (FPGA configuration flash on Hakan's board) ---------------------------
Register r_mt25ql256("mt25ql256", [](Board& b, Component& c, const Params& p) {
  namespace m = dt::memory::mt25ql256;
  m::Params q;
  const std::string t = p.s("timing");
  q.core.timing = t == "max" ? m::Timing::Max : t == "instant" ? m::Timing::Instant : m::Timing::Typical;
  q.core.nvcr = static_cast<uint16_t>(p.u("nvcr"));
  q.core.status_nv = static_cast<uint8_t>(p.u("status_nv"));
  const std::string uid = p.s("uid");
  if (!uid.empty()) {
    if (uid.size() != 28) throw SimError(p.who() + ".params.uid: 28 hex digits (14 bytes)");
    for (size_t k = 0; k < 14; ++k) q.core.uid[k] = static_cast<uint8_t>(std::stoul(uid.substr(2 * k, 2), nullptr, 16));
  }
  q.core.check_clock = p.b("check_clock");
  q.image_file = p.s("image_file").empty() ? std::string() : b.resolve_path(p.s("image_file"));
  q.image_offset = static_cast<uint32_t>(p.u("image_offset"));
  q.state_file = p.s("state_file").empty() ? std::string() : b.resolve_path(p.s("state_file"));
  own(b, c, new m::Mt25ql256(c.id.c_str(), q));
});

// ---- Intel Cyclone V E (5CEA7 family) -------------------------------------------------------
namespace cv5 = dt::fpga::cyclone5;
static cv5::Params cv5_params(const YAML::Node& n) {
  cv5::Params r;
  if (n && n.IsMap()) for (auto kv : n) r[kv.first.as<std::string>()] = kv.second.as<std::string>();
  return r;
}
static std::vector<cv5::BlockReq> cv5_blocks(const YAML::Node& n) {
  std::vector<cv5::BlockReq> v;
  if (!n || !n.IsSequence()) return v;
  for (auto e : n) {
    cv5::BlockReq r;
    r.id = e["id"].as<std::string>("");
    r.type = e["type"].as<std::string>("");
    r.base = e["base"] ? std::stoull(e["base"].as<std::string>(), nullptr, 0) : 0;
    r.irq = e["irq"] ? e["irq"].as<int>() : -1;
    r.params = cv5_params(e["params"]);
    v.push_back(std::move(r));
  }
  return v;
}
static std::vector<cv5::PinReq> cv5_pins(const YAML::Node& n) {
  std::vector<cv5::PinReq> v;
  if (n && n.IsSequence())
    for (auto e : n) v.push_back({e["pin"].as<std::string>(""), e["block"].as<std::string>(""), e["signal"].as<std::string>("")});
  return v;
}
Register r_cyclone5("intel_cyclone5_5cea7", [](Board& b, Component& c, const Params& p) {
  cv5::Cv5Config q;
  q.part = p.s("part"); q.msel = static_cast<unsigned>(p.u("msel"));
  q.as_width = static_cast<unsigned>(p.u("as_width")); q.as_dclk_hz = p.d("as_dclk_hz");
  q.as_read = p.s("as_read"); q.auto_restart = p.b("auto_restart");
  q.por_delay_s = p.d("por_delay_s"); q.init_time_s = p.d("init_time_s");
  q.error_pulse_s = p.d("error_pulse_s"); q.clock_hz = p.d("clock_hz");
  q.fabric_clock = p.s("fabric_clock"); q.irq_count = static_cast<unsigned>(p.u("irq_count"));
  q.addr_space = p.u("addr_space"); q.unmapped = p.s("unmapped"); q.unknown_cost = p.s("unknown_cost");
  const YAML::Node im = p.node("images");
  if (im && im.IsSequence() && im.size() > 0) {
    q.images.clear();
    for (auto e : im) q.images.push_back({e["name"].as<std::string>(""), cv5_blocks(e["blocks"]), cv5_pins(e["pins"])});
  } else {
    q.images = {cv5::ImageConfig{"", cv5_blocks(p.node("blocks")), cv5_pins(p.node("pins"))}};
  }
  const YAML::Node pl = p.node("plls");
  if (pl && pl.IsSequence())
    for (auto e : pl) {
      cv5::PllReq r;
      r.id = e["id"].as<std::string>("pll1");
      if (e["out_hz"]) for (auto f : e["out_hz"]) r.out_hz.push_back(f.as<double>());
      if (e["lock_time_s"]) r.lock_time_s = e["lock_time_s"].as<double>();
      q.plls.push_back(std::move(r));
    }
  try {
    own(b, c, new cv5::Cyclone5Fpga(c.id.c_str(), q));
  } catch (const std::invalid_argument& e) {
    throw SimError(p.who() + ": " + e.what());
  }
});

}  // namespace
// Linker anchor: referencing this keeps the factory object file in static links.
void register_all_factories() {}
}  // namespace dt::sim
