// SPDX-License-Identifier: Apache-2.0
#define SC_INCLUDE_DYNAMIC_PROCESSES
#include "dt/fpga/cyclone5/cyclone5_fpga.hpp"

#include <algorithm>
#include <cctype>
#include <cstdio>
#include <stdexcept>

#include "dt/fpga/cyclone5/jtag_scan.hpp"
#include "dt/fpga/max10/blocks.hpp"
#include "dt/iface/spi_frame.hpp"

namespace dt::fpga::cyclone5 {

using namespace sc_core;
using dt::common::Drive;

namespace {
std::string sc_safe(const std::string& s) {
  std::string r;
  for (char c : s) r += (std::isalnum(static_cast<unsigned char>(c)) || c == '_') ? c : '_';
  return r;
}
std::string hex32(uint32_t v) { char b[16]; std::snprintf(b, sizeof b, "0x%08X", v); return b; }
const char* src_name(Cyclone5Fpga::Source s) {
  return s == Cyclone5Fpga::Source::AS ? "as" : s == Cyclone5Fpga::Source::JTAG ? "jtag" : "none";
}
}  // namespace

const char* to_string(Cyclone5Fpga::State s) {
  switch (s) {
    case Cyclone5Fpga::State::PowerUp: return "power_up";
    case Cyclone5Fpga::State::Reset: return "reset";
    case Cyclone5Fpga::State::Configuring: return "configuring";
    case Cyclone5Fpga::State::Initializing: return "initializing";
    case Cyclone5Fpga::State::UserMode: return "user_mode";
    case Cyclone5Fpga::State::Error: return "error";
  }
  return "?";
}

Cyclone5Fpga::Cyclone5Fpga(sc_module_name n, Cv5Config cfg)
    : sc_module(n), bridge("bridge"), irq("irq", cfg.irq_count), clk_in("clk_in"), nconfig("nconfig"),
      dev_clrn("dev_clrn"), nstatus("nstatus"), conf_done("conf_done"), init_done("init_done"),
      pll_locked("pll_locked"), as_active("as_active"), as_spi("as_spi"), jtag("jtag"), io("io"),
      cfg_(std::move(cfg)), fabric_hz_("fabric_hz", 0.0), tap_(0, nullptr), pub_(name()) {
  rep_ = check(cfg_);
  if (!rep_.ok()) throw std::invalid_argument(std::string(name()) + ": configuration does not fit\n" + rep_.text());
  tap_ = JtagTap(rep_.part.device->idcode, this);
  io.init(rep_.io_pins.size(), [this](const char*, size_t i) {
    return new dt::common::NetPort(sc_safe("io_" + rep_.io_pins[i]).c_str());
  });
  dt::fpga::max10::register_max10_blocks(dt::fpga::BlockRegistry::instance());
  bridge.register_b_transport(this, &Cyclone5Fpga::b_transport);
  bridge.register_transport_dbg(this, &Cyclone5Fpga::transport_dbg);
  jtag.register_b_transport(this, &Cyclone5Fpga::jtag_b_transport);

  for (unsigned im = 0; im < cfg_.images.size(); ++im) {
    const ImageConfig& ic = cfg_.images[im];
    dt::fpga::ContainerConfig cc;
    cc.clock_hz = 0;
    cc.irq_count = cfg_.irq_count;
    cc.addr_space = cfg_.addr_space;
    cc.unmapped = dt::fpga::parse_unmapped(cfg_.unmapped);
    for (const BlockReq& b : ic.blocks) {
      dt::fpga::BlockSpec s;
      s.id = b.id; s.type = b.type; s.base = b.base; s.params = b.params; s.irq = b.irq;
      cc.blocks.push_back(s);
    }
    const std::string in = "image" + std::to_string(im);
    images_.push_back(std::make_unique<dt::fpga::FpgaContainer>(in.c_str(), cc));
    dt::fpga::FpgaContainer& c = *images_.back();
    img_reset_.push_back(std::make_unique<sc_signal<bool, SC_MANY_WRITERS>>((in + "_reset").c_str(), true));
    c.reset.bind(*img_reset_.back());
    c.clk_in.bind(fabric_hz_);
    img_irq_.emplace_back();
    for (unsigned k = 0; k < cfg_.irq_count; ++k) {
      img_irq_[im].push_back(std::make_unique<sc_signal<bool>>((in + "_irq" + std::to_string(k)).c_str(), false));
      c.irq[k].bind(*img_irq_[im].back());
    }
    to_img_.push_back(std::make_unique<tlm_utils::simple_initiator_socket<Cyclone5Fpga>>((in + "_sock").c_str()));
    to_img_.back()->bind(c.bridge);
    for (auto& s : c.specs())
      if (auto* mb = dynamic_cast<dt::fpga::max10::Max10Block*>(c.block(s.id))) mb->attach(*this, im);
    for (const PinReq& p : ic.pins) {
      auto* mb = dynamic_cast<dt::fpga::max10::Max10Block*>(c.block(p.block));
      dt::common::NetPort* port = mb ? mb->pin_port(p.signal) : nullptr;
      if (!port)
        throw std::invalid_argument(std::string(name()) + ": image " + std::to_string(im) + " pin " + p.pin + ": block '" +
                                    p.block + "' has no pin signal '" + p.signal + "'");
      port->bind(io[static_cast<size_t>(io_index(p.pin))]);
    }
  }

  SC_THREAD(cfg_thread);
  SC_THREAD(clock_thread);
  SC_METHOD(apply_pulls);
  sensitive << pull_ev_;
  dont_initialize();
  SC_METHOD(update_irqs);
  for (auto& v : img_irq_)
    for (auto& s : v) sensitive << *s;
  dont_initialize();
}

Cyclone5Fpga::~Cyclone5Fpga() = default;

int Cyclone5Fpga::io_index(const std::string& pin) const {
  auto it = std::find(rep_.io_pins.begin(), rep_.io_pins.end(), pin);
  return it == rep_.io_pins.end() ? -1 : static_cast<int>(it - rep_.io_pins.begin());
}

dt::fpga::IpBlock* Cyclone5Fpga::find_block(unsigned image, const std::string& id) const {
  return image < images_.size() ? images_[image]->block(id) : nullptr;
}

std::vector<dt::fpga::IpBlock*> Cyclone5Fpga::blocks(unsigned image) const {
  std::vector<dt::fpga::IpBlock*> v;
  if (image < images_.size())
    for (auto& s : images_[image]->specs()) v.push_back(images_[image]->block(s.id));
  return v;
}

void Cyclone5Fpga::end_of_elaboration() {
  for (size_t k = 0; k < io.size(); ++k)
    io_pull_ids_.push_back(io[k].size() > 0 ? io[k]->register_driver(std::string(name()) + ".cfg_pullup") : -1);
  if (dev_clrn.size() > 0) {
    sc_spawn_options o;
    o.spawn_method();
    o.dont_initialize();
    o.set_sensitivity(&dev_clrn->value_changed_event());
    sc_spawn([this] { update_resets(); }, sc_gen_unique_name("dev_clrn"), &o);
  }
  for (unsigned k = 0; k < cfg_.irq_count; ++k) dt::common::write_if_bound(irq[k], false);
}

void Cyclone5Fpga::start_of_simulation() {
  set_pins(false, false, false);
  dt::common::write_if_bound(as_active, false);
  for (size_t k = 0; k < io.size(); ++k)
    if (io_pull_ids_[k] >= 0) io[k]->drive(io_pull_ids_[k], Drive::PullUp);
}

void Cyclone5Fpga::set_pins(bool st, bool cd, bool init) {
  pins_st_ = st; pins_cd_ = cd; pins_init_ = init;
  dt::common::write_if_bound(nstatus, st);
  dt::common::write_if_bound(conf_done, cd);
  dt::common::write_if_bound(init_done, init);
}

void Cyclone5Fpga::enter(State s) {
  if (s == state_) return;
  state_ = s;
  update_resets();
  mode_ev_.notify(SC_ZERO_TIME);
  pull_ev_.notify(SC_ZERO_TIME);
  const auto lvl = s == State::Error ? dt::obs::Level::Warn : dt::obs::Level::Info;
  if (pub_.enabled(lvl))
    pub_.emit(sc_time_stamp().to_seconds(), "config_state",
              {{"state", to_string(s)}, {"source", src_name(src_)}, {"image", std::to_string(active_)}}, lvl);
}

void Cyclone5Fpga::apply_pulls() {
  const Drive pull = state_ == State::UserMode ? Drive::HiZ : Drive::PullUp;   // C-19
  for (size_t k = 0; k < io.size(); ++k)
    if (io_pull_ids_.size() > k && io_pull_ids_[k] >= 0) io[k]->drive(io_pull_ids_[k], pull);
}

void Cyclone5Fpga::update_resets() {
  const bool clr = dt::common::read_or(dev_clrn, true);
  for (size_t i = 0; i < img_reset_.size(); ++i)
    img_reset_[i]->write(!(state_ == State::UserMode && i == active_ && clr));
}

void Cyclone5Fpga::update_irqs() {
  for (unsigned k = 0; k < cfg_.irq_count; ++k) {
    bool v = false;
    for (auto& im : img_irq_) v = v || im[k]->read();
    dt::common::write_if_bound(irq[k], v);
  }
}

void Cyclone5Fpga::request_reconfig(uint32_t, int) {
  req_reconfig_ = true;
  req_ev_.notify(SC_ZERO_TIME);
  if (pub_.enabled(dt::obs::Level::Info)) pub_.emit(sc_time_stamp().to_seconds(), "reconfig_request", {{"by", "block"}});
}

// ---------------------------------------------------------------- configuration
bool Cyclone5Fpga::interrupted() const {
  return !dt::common::read_or(nconfig, true) || req_program_ || req_reconfig_;
}

bool Cyclone5Fpga::wait_or_abort(double s) {
  const sc_time end = sc_time_stamp() + sc_time(s > 0 ? s : 0.0, SC_SEC);
  while (!interrupted() && sc_time_stamp() < end) {
    if (nconfig.size() > 0) wait(end - sc_time_stamp(), nconfig->value_changed_event() | req_ev_);
    else wait(end - sc_time_stamp(), req_ev_);
  }
  return !interrupted();
}

double Cyclone5Fpga::spi_read(uint64_t addr, uint8_t* buf, size_t n) {
  const bool four = addr + n > (1ull << 24);
  const bool fast = cfg_.as_read == "fast_read";
  const unsigned head = 1u + (four ? 4u : 3u) + (fast ? 1u : 0u);
  std::vector<uint8_t> f(head + n, 0x00);
  f[0] = fast ? (four ? 0x0C : 0x0B) : (four ? 0x13 : 0x03);
  for (unsigned i = 0; i < (four ? 4u : 3u); ++i) f[1 + i] = uint8_t(addr >> (8 * ((four ? 3 : 2) - i)));
  const double t = (8.0 * head) / cfg_.as_dclk_hz + static_cast<double>(n) * 8.0 / (cfg_.as_width * cfg_.as_dclk_hz);
  bool ok = false;
  if (as_spi.size() > 0) {
    tlm::tlm_generic_payload gp;
    gp.set_command(tlm::TLM_IGNORE_COMMAND);
    gp.set_address(0);
    gp.set_data_ptr(f.data());
    gp.set_data_length(static_cast<unsigned>(f.size()));
    gp.set_streaming_width(static_cast<unsigned>(f.size()));
    gp.set_byte_enable_ptr(nullptr);
    gp.set_response_status(tlm::TLM_INCOMPLETE_RESPONSE);
    dt::iface::SpiFrameExtension ext;
    ext.bits = static_cast<unsigned>(f.size() * 8);
    ext.sclk_hz = ext.bits / t;        // effective rate: x4 data carried in x1 layout (C-18)
    gp.set_extension(&ext);
    sc_time d = SC_ZERO_TIME;
    as_spi->b_transport(gp, d);
    gp.clear_extension(&ext);
    ok = gp.get_response_status() == tlm::TLM_OK_RESPONSE || gp.get_response_status() == tlm::TLM_INCOMPLETE_RESPONSE;
  }
  if (ok) std::copy(f.begin() + head, f.end(), buf);
  else std::fill(buf, buf + n, 0xFF);   // no flash: MISO pulled up
  return t;
}

bool Cyclone5Fpga::check_image(const BitstreamInfo& info, std::string& why) const {
  if (info.idcode != rep_.part.device->idcode) {
    why = "bitstream is for IDCODE " + hex32(info.idcode) + ", device " + rep_.part.device->name + " is " +
          hex32(rep_.part.device->idcode);
    return false;
  }
  if (info.image >= images_.size()) {
    why = "bitstream selects image " + std::to_string(info.image) + "; the project has " + std::to_string(images_.size());
    return false;
  }
  return true;
}

Cyclone5Fpga::Load Cyclone5Fpga::as_load(BitstreamInfo& info, std::string& why) {
  src_ = Source::AS;
  enter(State::Configuring);
  set_pins(true, false, false);
  dt::common::write_if_bound(as_active, true);
  struct Release { Cyclone5Fpga* f; ~Release() { dt::common::write_if_bound(f->as_active, false); } } rel{this};
  const double th = (8.0 * (cfg_.as_read == "fast_read" ? 5 : 4)) / cfg_.as_dclk_hz +
                    kBitstreamHeaderBytes * 8.0 / (cfg_.as_width * cfg_.as_dclk_hz);
  if (!wait_or_abort(th)) return Load::Aborted;
  std::vector<uint8_t> f(kBitstreamHeaderBytes);
  spi_read(0, f.data(), f.size());
  std::string w;
  if (!parse_header(f.data(), f.size(), info, &w)) { why = "flash: " + w; return Load::Fail; }
  if (!check_image(info, why)) return Load::Fail;
  const size_t rest = info.total_bytes - kBitstreamHeaderBytes;
  if (rest) {
    f.resize(info.total_bytes);
    const bool four = info.total_bytes > (1ull << 24);
    const double tb = (8.0 * (1 + (four ? 4 : 3) + (cfg_.as_read == "fast_read" ? 1 : 0))) / cfg_.as_dclk_hz +
                      static_cast<double>(rest) * 8.0 / (cfg_.as_width * cfg_.as_dclk_hz);
    if (!wait_or_abort(tb)) return Load::Aborted;
    spi_read(kBitstreamHeaderBytes, f.data() + kBitstreamHeaderBytes, rest);
  }
  if (!verify_bitstream(f, info, &w)) { why = "flash: " + w; return Load::Fail; }
  if (pub_.enabled(dt::obs::Level::Info))
    pub_.emit(sc_time_stamp().to_seconds(), "as_read",
              {{"bytes", std::to_string(info.total_bytes)}, {"image", std::to_string(info.image)},
               {"compressed", info.compressed ? "1" : "0"}});
  return Load::Ok;
}

Cyclone5Fpga::Load Cyclone5Fpga::jtag_load(BitstreamInfo& info, std::string& why) {
  src_ = Source::JTAG;
  enter(State::Configuring);
  set_pins(true, false, false);
  for (;;) {
    if (!nconfig_high() || req_reconfig_) { jtag_session_ = false; return Load::Aborted; }
    if (req_program_) req_program_ = false;   // PROGRAM again: the buffer was restarted by the TAP
    if (req_startup_) break;
    if (nconfig.size() > 0) wait(nconfig->value_changed_event() | req_ev_);
    else wait(req_ev_);
  }
  req_startup_ = false;
  jtag_session_ = false;
  std::string w;
  if (!verify_bitstream(jtag_buf_, info, &w)) {
    why = "jtag: " + w + " (" + std::to_string(jtag_buf_.size()) + " bytes received)";
    return Load::Fail;
  }
  if (!check_image(info, why)) return Load::Fail;
  return Load::Ok;
}

Cyclone5Fpga::Load Cyclone5Fpga::finish(const BitstreamInfo& info) {
  set_pins(true, true, false);
  enter(State::Initializing);
  if (!wait_or_abort(cfg_.init_time_s)) return Load::Aborted;
  loaded_ = info;
  active_ = info.image;
  last_failed_ = false;
  last_error_.clear();
  ++configs_;
  enter(State::UserMode);
  set_pins(true, true, true);
  return Load::Ok;
}

void Cyclone5Fpga::fail(const std::string& why) {
  last_error_ = why;
  last_failed_ = true;
  ++fails_;
  enter(State::Error);
  set_pins(false, false, false);
  if (pub_.enabled(dt::obs::Level::Warn))
    pub_.emit(sc_time_stamp().to_seconds(), "config_error",
              {{"source", src_name(src_)}, {"reason", why}, {"count", std::to_string(fails_)}}, dt::obs::Level::Warn);
}

void Cyclone5Fpga::cfg_thread() {
  enter(State::PowerUp);
  set_pins(false, false, false);
  if (rep_.por_delay_s > 0) wait(sc_time(rep_.por_delay_s, SC_SEC));
  auto wait_request = [this] {
    while (!interrupted()) {
      if (nconfig.size() > 0) wait(nconfig->value_changed_event() | req_ev_);
      else wait(req_ev_);
    }
  };
  for (;;) {
    if (!nconfig_high()) {
      src_ = Source::None;
      enter(State::Reset);
      set_pins(false, false, false);
      req_program_ = req_startup_ = req_reconfig_ = false;
      jtag_session_ = false;
      while (!nconfig_high()) wait(nconfig->value_changed_event());
      continue;   // rising edge: configure from the MSEL scheme
    }
    BitstreamInfo info;
    std::string why;
    Load r;
    if (req_program_) {
      req_program_ = false;
      r = jtag_load(info, why);
    } else if (rep_.msel.scheme == Scheme::AS) {
      req_reconfig_ = false;
      r = as_load(info, why);
    } else {   // PS / FPP: host data path not modelled, only JTAG configures
      req_reconfig_ = false;
      src_ = Source::None;
      enter(State::Configuring);
      set_pins(true, false, false);
      wait_request();
      continue;
    }
    if (r == Load::Ok) r = finish(info);
    if (r == Load::Aborted) continue;
    if (r == Load::Fail) {
      fail(why);
      if (src_ == Source::AS && cfg_.auto_restart) {   // nSTATUS pulse, then read the flash again (C-13)
        if (wait_or_abort(cfg_.error_pulse_s)) req_reconfig_ = false;
        continue;
      }
      wait_request();
      continue;
    }
    wait_request();   // user mode until nCONFIG, PULSE_NCONFIG, PROGRAM or a block's request
  }
}

void Cyclone5Fpga::clock_thread() {
  const bool use_pll = rep_.fabric_pll >= 0;
  const PllReq* pr = use_pll ? &cfg_.plls[static_cast<size_t>(rep_.fabric_pll)] : nullptr;
  for (;;) {
    sc_event_or_list ev;
    ev |= mode_ev_;
    if (clk_in.size() > 0) ev |= clk_in->value_changed_event();
    const double fin = clk_in_hz();
    if (!use_pll) {
      fabric_hz_.write(fin);
      if (clk_in.size() > 0) wait(clk_in->value_changed_event());
      else return;
      continue;
    }
    fabric_hz_.write(0.0);
    if (pll_lock_) { pll_lock_ = false; dt::common::write_if_bound(pll_locked, false); }
    if (!user_mode() || fin < 5e6 || fin > 800e6) { wait(ev); continue; }
    wait(sc_time(pr->lock_time_s, SC_SEC), ev);
    if (!user_mode() || clk_in_hz() != fin) continue;
    fabric_hz_.write(fin * rep_.fabric_ratio);
    wait(SC_ZERO_TIME);
    wait(SC_ZERO_TIME);
    pll_lock_ = true;
    dt::common::write_if_bound(pll_locked, true);
    if (pub_.enabled(dt::obs::Level::Info))
      pub_.emit(sc_time_stamp().to_seconds(), "pll_lock", {{"fabric_hz", std::to_string(fin * rep_.fabric_ratio)}});
    wait(ev);
  }
}

// ---------------------------------------------------------------- JTAG
uint32_t Cyclone5Fpga::jtag_status() {
  return (pins_cd_ ? 1u : 0u) | (pins_st_ ? 2u : 0u) | (pins_init_ ? 4u : 0u) | (last_failed_ ? 8u : 0u) |
         (static_cast<uint32_t>(state_) & 0xFu) << 4;
}

void Cyclone5Fpga::jtag_instruction(uint16_t ir) {
  const double now = sc_time_stamp().to_seconds();
  if (!tap_.supported(ir) && pub_.enabled(dt::obs::Level::Warn))
    pub_.emit(now, "jtag_unsupported", {{"ir", hex32(ir)}, {"name", jtag::name(ir)}}, dt::obs::Level::Warn);
  else if (pub_.enabled(dt::obs::Level::Debug))
    pub_.emit(now, "jtag_instruction", {{"ir", hex32(ir)}, {"name", jtag::name(ir)}}, dt::obs::Level::Debug);
  if (ir == jtag::PROGRAM) {
    jtag_session_ = true;
    jtag_buf_.clear();
    req_startup_ = false;
    req_program_ = true;
    req_ev_.notify(SC_ZERO_TIME);
    if (pub_.enabled(dt::obs::Level::Info)) pub_.emit(now, "jtag_program", {});
  }
  startup_idle_ = 0;
}

void Cyclone5Fpga::jtag_idle(uint16_t ir) {
  if (ir == jtag::PULSE_NCONFIG && startup_idle_ == 0) {
    startup_idle_ = 1;   // once per instruction load
    jtag_session_ = false;
    req_reconfig_ = true;
    req_ev_.notify(SC_ZERO_TIME);
    if (pub_.enabled(dt::obs::Level::Info))
      pub_.emit(sc_time_stamp().to_seconds(), "reconfig_request", {{"by", "jtag PULSE_NCONFIG"}});
  } else if (ir == jtag::STARTUP && jtag_session_ && !req_startup_) {
    if (++startup_idle_ >= jtag::kStartupCycles) {
      req_startup_ = true;
      req_ev_.notify(SC_ZERO_TIME);
    }
  }
}

void Cyclone5Fpga::jtag_program_byte(uint8_t b) {
  if (jtag_session_) jtag_buf_.push_back(b);
}

void Cyclone5Fpga::jtag_b_transport(tlm::tlm_generic_payload& gp, sc_time&) {
  auto* e = gp.get_extension<JtagScanExtension>();
  if (!e || !e->tms || uint64_t(gp.get_data_length()) * 8 < e->bits) {
    gp.set_response_status(tlm::TLM_GENERIC_ERROR_RESPONSE);
    return;
  }
  uint8_t* d = gp.get_data_ptr();
  for (unsigned i = 0; i < e->bits; ++i) {
    const bool tms = (e->tms[i / 8] >> (i % 8)) & 1u;
    const bool tdi = (d[i / 8] >> (i % 8)) & 1u;
    const bool tdo = tap_.clock(tms, tdi);
    d[i / 8] = static_cast<uint8_t>(tdo ? d[i / 8] | (1u << (i % 8)) : d[i / 8] & ~(1u << (i % 8)));
  }
  gp.set_response_status(tlm::TLM_OK_RESPONSE);
}

// ---------------------------------------------------------------- bridge
void Cyclone5Fpga::b_transport(tlm::tlm_generic_payload& gp, sc_time& delay) {
  if (state_ != State::UserMode) {
    gp.set_response_status(tlm::TLM_GENERIC_ERROR_RESPONSE);
    return;
  }
  (*to_img_[active_])->b_transport(gp, delay);
}

unsigned Cyclone5Fpga::transport_dbg(tlm::tlm_generic_payload& gp) {
  if (!user_mode()) {   // as b_transport: an FPGA that is not configured does not drive the bus
    gp.set_response_status(tlm::TLM_GENERIC_ERROR_RESPONSE);
    return 0;
  }
  return (*to_img_[active_])->transport_dbg(gp);
}

}  // namespace dt::fpga::cyclone5
