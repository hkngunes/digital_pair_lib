// SPDX-License-Identifier: Apache-2.0
#define SC_INCLUDE_DYNAMIC_PROCESSES
#include "dt/fpga/max10/max10_fpga.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <stdexcept>

namespace dt::fpga::max10 {

using namespace sc_core;
using dt::common::Drive;

namespace {
std::string sc_safe(const std::string& s) {
  std::string r;
  for (char c : s) r += (std::isalnum(static_cast<unsigned char>(c)) || c == '_') ? c : '_';
  return r;
}
const char* state_name(Max10Fpga::State s) {
  switch (s) {
    case Max10Fpga::State::PowerUp: return "power_up";
    case Max10Fpga::State::Reset: return "reset";
    case Max10Fpga::State::Configuring: return "configuring";
    case Max10Fpga::State::UserMode: return "user_mode";
    case Max10Fpga::State::Error: return "error";
  }
  return "?";
}
}  // namespace

Max10Fpga::Max10Fpga(sc_module_name n, Max10Config cfg)
    : sc_module(n), bridge("bridge"), irq("irq", cfg.irq_count), clk_in("clk_in"), nconfig("nconfig"),
      config_sel("config_sel"), dev_clrn("dev_clrn"), nstatus("nstatus"), conf_done("conf_done"),
      init_done("init_done"), pll_locked("pll_locked"), io("io"), adc_in("adc_in"), die_temp("die_temp"),
      cfg_(std::move(cfg)), fabric_hz_("fabric_hz", 0.0), pub_(name()) {
  rep_ = check(cfg_);
  if (!rep_.ok()) throw std::invalid_argument(std::string(name()) + ": configuration does not fit\n" + rep_.text());
  const DeviceInfo& d = *rep_.part.device;

  io.init(rep_.io_pins.size(), [this](const char*, size_t i) {
    return new dt::common::NetPort(sc_safe("io_" + rep_.io_pins[i]).c_str());
  });
  adc_in.init(d.adc_blocks * 17u);
  flash_.init(rep_.sectors, d.flash.total_bytes(), d.flash.page_bytes, FlashCtrl::Timing{});

  register_max10_blocks(dt::fpga::BlockRegistry::instance());
  bridge.register_b_transport(this, &Max10Fpga::b_transport);
  bridge.register_transport_dbg(this, &Max10Fpga::transport_dbg);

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
      s.params["__ufm_bytes"] = std::to_string(rep_.ufm_bytes);   // hidden: flash window size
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
    to_img_.push_back(std::make_unique<tlm_utils::simple_initiator_socket<Max10Fpga>>((in + "_sock").c_str()));
    to_img_.back()->bind(c.bridge);
    for (auto& s : c.specs())
      if (auto* mb = dynamic_cast<Max10Block*>(c.block(s.id))) mb->attach(*this, im);
    for (const PinReq& p : ic.pins) {
      auto* mb = dynamic_cast<Max10Block*>(c.block(p.block));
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

Max10Fpga::~Max10Fpga() = default;

int Max10Fpga::io_index(const std::string& pin) const {
  auto it = std::find(rep_.io_pins.begin(), rep_.io_pins.end(), pin);
  return it == rep_.io_pins.end() ? -1 : static_cast<int>(it - rep_.io_pins.begin());
}

dt::fpga::IpBlock* Max10Fpga::find_block(unsigned image, const std::string& id) const {
  return image < images_.size() ? images_[image]->block(id) : nullptr;
}

std::vector<dt::fpga::IpBlock*> Max10Fpga::blocks(unsigned image) const {
  std::vector<dt::fpga::IpBlock*> v;
  if (image < images_.size())
    for (auto& s : images_[image]->specs()) v.push_back(images_[image]->block(s.id));
  return v;
}


void Max10Fpga::end_of_elaboration() {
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

void Max10Fpga::start_of_simulation() {
  if (!cfg_.ufm_init_file.empty() && !flash_.load(cfg_.ufm_init_file))
    throw std::invalid_argument(std::string(name()) + ": ufm_init_file '" + cfg_.ufm_init_file + "' cannot be read");
  if (!cfg_.ufm_persist_file.empty()) flash_.load(cfg_.ufm_persist_file);   // missing file = erased flash
  set_pins(false, false, false);
  for (size_t k = 0; k < io.size(); ++k)
    if (io_pull_ids_[k] >= 0) io[k]->drive(io_pull_ids_[k], Drive::PullUp);
}

void Max10Fpga::end_of_simulation() {
  if (!cfg_.ufm_persist_file.empty() && !flash_.save(cfg_.ufm_persist_file))
    SC_REPORT_WARNING("max10", ("cannot write ufm_persist_file " + cfg_.ufm_persist_file).c_str());
}

void Max10Fpga::set_pins(bool st, bool cd, bool init) {
  dt::common::write_if_bound(nstatus, st);
  dt::common::write_if_bound(conf_done, cd);
  dt::common::write_if_bound(init_done, init);
}

void Max10Fpga::enter(State s) {
  if (s == state_) return;
  state_ = s;
  update_resets();
  mode_ev_.notify(SC_ZERO_TIME);
  pull_ev_.notify(SC_ZERO_TIME);   // same delta as the blocks' own pin drivers: no glitch on the nets
  const auto lvl = s == State::Error ? dt::obs::Level::Warn : dt::obs::Level::Info;
  if (pub_.enabled(lvl))
    pub_.emit(sc_time_stamp().to_seconds(), s == State::Error ? "config_error" : "config_state",
              {{"state", state_name(s)}, {"image", std::to_string(active_)}}, lvl);
}

void Max10Fpga::apply_pulls() {
  const Drive pull = state_ == State::UserMode ? Drive::HiZ : Drive::PullUp;   // weak pull-up (M-9)
  for (size_t k = 0; k < io.size(); ++k)
    if (io_pull_ids_.size() > k && io_pull_ids_[k] >= 0) io[k]->drive(io_pull_ids_[k], pull);
}

void Max10Fpga::update_resets() {
  const bool clr = pin_level(dev_clrn, true);
  for (size_t i = 0; i < img_reset_.size(); ++i)
    img_reset_[i]->write(!(state_ == State::UserMode && i == active_ && clr));
}

void Max10Fpga::update_irqs() {
  for (unsigned k = 0; k < cfg_.irq_count; ++k) {
    bool v = false;
    for (auto& im : img_irq_) v = v || im[k]->read();
    dt::common::write_if_bound(irq[k], v);
  }
}

void Max10Fpga::request_reconfig(uint32_t source, int image) {
  req_source_ = source | 0x80000000u;   // top bit = pending
  req_image_ = image;
  reconfig_ev_.notify(SC_ZERO_TIME);
  if (pub_.enabled(dt::obs::Level::Info))
    pub_.emit(sc_time_stamp().to_seconds(), "reconfig_request", {{"image", std::to_string(image)}});
}

void Max10Fpga::cfg_thread() {
  enter(State::PowerUp);
  if (cfg_.por_delay_s > 0) wait(sc_time(cfg_.por_delay_s, SC_SEC));
  uint32_t src = kSrcPowerUp;
  int force = -1;
  const sc_time tcfg(rep_.config_time_s, SC_SEC);
  for (;;) {
    while (!pin_level(nconfig, true)) {
      enter(State::Reset);
      set_pins(false, false, false);
      wait(nconfig->value_changed_event());
      src = kSrcNConfig;
      force = -1;
    }
    enter(State::Configuring);
    set_pins(true, false, false);
    const int pin_sel = pin_level(config_sel, cfg_.config_sel != 0) ? 1 : 0;
    const int sel = force >= 0 ? force : is_dual(rep_.mode) ? pin_sel : 0;
    std::vector<int> order{sel};
    if (is_dual(rep_.mode)) order.push_back(1 - sel);   // dual configuration falls back to the other image
    int loaded = -1;
    bool aborted = false;
    uint32_t err = 0;
    for (int im : order) {
      if (nconfig.size() > 0) wait(tcfg, nconfig->value_changed_event());
      else wait(tcfg);
      if (!pin_level(nconfig, true)) { aborted = true; break; }
      if (im < static_cast<int>(images_.size()) && cfg_.images[static_cast<size_t>(im)].valid) { loaded = im; break; }
      err |= kSrcCrcError;
      if (pub_.enabled(dt::obs::Level::Warn))
        pub_.emit(sc_time_stamp().to_seconds(), "config_image_bad", {{"image", std::to_string(im)}}, dt::obs::Level::Warn);
    }
    if (aborted) { src = kSrcNConfig; force = -1; continue; }
    if (loaded < 0) {
      enter(State::Error);
      set_pins(false, false, false);
      for (;;) {   // only nCONFIG (or a power cycle) leaves the error state
        if (nconfig.size() == 0) wait(reconfig_ev_ & mode_ev_);   // never both: stays here
        else wait(nconfig->value_changed_event());
        if (!pin_level(nconfig, true)) break;
      }
      src = kSrcNConfig;
      force = -1;
      continue;
    }
    db_.prev2 = db_.prev1;
    db_.prev1 = ((src | err) & 0xFu) | ((static_cast<uint32_t>(loaded) + 1u) & 0xFu) << 4;
    active_ = static_cast<unsigned>(loaded);
    ++configs_;
    req_source_ = 0;
    enter(State::UserMode);
    set_pins(true, true, true);
    for (;;) {
      if (nconfig.size() > 0) wait(nconfig->value_changed_event() | reconfig_ev_);
      else wait(reconfig_ev_);
      if (!pin_level(nconfig, true)) { src = kSrcNConfig; force = -1; break; }
      if (req_source_ & 0x80000000u) {
        src = req_source_ & 0xFu;
        force = req_image_;
        req_source_ = 0;
        db_.overwrite = false;
        break;
      }
    }
    enter(State::Reset);
    set_pins(false, false, false);
    wait(SC_ZERO_TIME);
  }
}

void Max10Fpga::clock_thread() {
  const bool use_pll = rep_.fabric_pll >= 0;
  const PllReq* pr = use_pll ? &cfg_.plls[static_cast<size_t>(rep_.fabric_pll)] : nullptr;
  const PllLimits lim;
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
    if (!user_mode() || fin < lim.fin_min || fin > lim.fin_max) { wait(ev); continue; }
    wait(sc_time(pr->lock_time_s, SC_SEC), ev);
    if (!user_mode() || clk_in_hz() != fin) continue;
    fabric_hz_.write(fin * rep_.fabric_ratio);
    wait(SC_ZERO_TIME);
    wait(SC_ZERO_TIME);                                   // blocks see the clock before `locked` rises
    pll_lock_ = true;
    dt::common::write_if_bound(pll_locked, true);
    if (pub_.enabled(dt::obs::Level::Info))
      pub_.emit(sc_time_stamp().to_seconds(), "pll_lock", {{"fabric_hz", std::to_string(fin * rep_.fabric_ratio)}});
    wait(ev);
  }
}

uint16_t Max10Fpga::adc_code(unsigned adc, unsigned ch) {
  double code;
  if (ch == 17) {
    // Temperature sensing diode: linear fit of the ADC UG temperature/code table end points
    // (-40 degC -> 3798, 125 degC -> 3431). M-16.
    const double t = die_temp.size() > 0 ? die_temp->read() : cfg_.die_temp_c;
    code = 3798.0 + (t + 40.0) * (3431.0 - 3798.0) / 165.0;
  } else {
    const size_t i = adc * 17u + ch;
    const double v = i < adc_in.size() && adc_in[i].size() > 0 ? adc_in[i]->read() : 0.0;
    code = v / cfg_.adc_vref * 4095.0;
  }
  return static_cast<uint16_t>(std::clamp(std::lround(code), 0L, 4095L));
}

void Max10Fpga::b_transport(tlm::tlm_generic_payload& gp, sc_time& delay) {
  if (state_ != State::UserMode) {   // configuring / reset / error: nobody answers
    gp.set_response_status(tlm::TLM_GENERIC_ERROR_RESPONSE);
    return;
  }
  (*to_img_[active_])->b_transport(gp, delay);
}

unsigned Max10Fpga::transport_dbg(tlm::tlm_generic_payload& gp) {
  return (*to_img_[active_])->transport_dbg(gp);
}

}  // namespace dt::fpga::max10
