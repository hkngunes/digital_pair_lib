// SPDX-License-Identifier: Apache-2.0
#define SC_INCLUDE_DYNAMIC_PROCESSES
#include "dt/fpga/container/fpga_container.hpp"

#include <cstdio>
#include <cstring>
#include <stdexcept>

namespace dt::fpga {

using namespace sc_core;

ContainerConfig::Unmapped parse_unmapped(const std::string& s) {
  if (s == "error") return ContainerConfig::Unmapped::Error;
  if (s == "raz") return ContainerConfig::Unmapped::Raz;
  throw std::invalid_argument("fpga_container: unmapped must be error|raz, got '" + s + "'");
}

FpgaContainer::FpgaContainer(sc_module_name n, ContainerConfig cfg)
    : sc_module(n), bridge("bridge"), irq("irq", cfg.irq_count), clk_in("clk_in"), reset("reset"),
      cfg_(std::move(cfg)), router_("router"), to_router_("to_router"), clk_sig_("clk_hz", cfg_.clock_hz),
      pub_(name()) {
  if (cfg_.irq_count > 64) throw std::invalid_argument("fpga_container: irq_count must be <= 64");
  if (cfg_.clock_hz < 0) throw std::invalid_argument("fpga_container: clock_hz must be >= 0");
  bridge.register_b_transport(this, &FpgaContainer::b_transport);
  bridge.register_transport_dbg(this, &FpgaContainer::transport_dbg);
  to_router_.bind(router_.target);
  levels_.assign(cfg_.irq_count, false);
  const std::vector<BlockSpec> specs = cfg_.blocks;
  cfg_.blocks.clear();
  for (const BlockSpec& s : specs) add_block(s);
}

FpgaContainer::~FpgaContainer() = default;

void FpgaContainer::add_block(const BlockSpec& s) {
  const std::string where = std::string(name()) + ": block '" + s.id + "': ";
  if (s.id.empty() || s.id.find_first_not_of("abcdefghijklmnopqrstuvwxyz0123456789_") != std::string::npos)
    throw std::invalid_argument(where + "id must match [a-z0-9_]+");
  for (auto& i : insts_)
    if (i.spec.id == s.id) throw std::invalid_argument(where + "duplicate id");
  if (s.irq >= static_cast<int>(cfg_.irq_count))
    throw std::invalid_argument(where + "irq " + std::to_string(s.irq) + " out of range; container has irq0..irq" +
                                std::to_string(cfg_.irq_count - 1));
  Inst in;
  in.spec = s;
  try {
    in.blk = BlockRegistry::instance().create(s.type, s.id.c_str(), s.params);
  } catch (const std::invalid_argument& e) {
    throw std::invalid_argument(where + e.what());
  }
  const uint64_t size = in.blk->window_size();
  if (s.base + size > cfg_.addr_space)
    throw std::invalid_argument(where + "window 0x" + [&] {
      char b[48]; std::snprintf(b, sizeof b, "%llX..0x%llX", (unsigned long long)s.base,
                                (unsigned long long)(s.base + size - 1)); return std::string(b); }() +
                                " exceeds addr_space");
  in.blk->clk.bind(clk_sig_);
  if (s.irq >= 0) {
    in.irq_src = std::make_unique<sc_signal<bool>>((s.id + "_irq").c_str(), false);
    in.blk->irq.bind(*in.irq_src);
  }
  try {
    router_.map(s.base, size, in.blk->bus_socket(), s.id);
  } catch (const std::runtime_error& e) {
    throw std::invalid_argument(where + e.what());
  }
  cfg_.blocks.push_back(s);
  insts_.push_back(std::move(in));
}

IpBlock* FpgaContainer::block(const std::string& id) const {
  for (auto& i : insts_)
    if (i.spec.id == id) return i.blk.get();
  return nullptr;
}

bool FpgaContainer::irq_level(unsigned line) const { return line < levels_.size() && levels_[line]; }

void FpgaContainer::reset_blocks() {
  for (auto& i : insts_) i.blk->reset();
}

void FpgaContainer::update_irqs() {
  std::vector<bool> lv(cfg_.irq_count, false);
  for (auto& i : insts_)
    if (i.irq_src && i.irq_src->read()) lv[static_cast<unsigned>(i.spec.irq)] = true;
  for (unsigned k = 0; k < cfg_.irq_count; ++k) {
    if (lv[k] == levels_[k]) continue;
    levels_[k] = lv[k];
    dt::common::write_if_bound(irq[k], lv[k]);
    if (pub_.enabled(dt::obs::Level::Debug))
      pub_.emit(sc_time_stamp().to_seconds(), "irq_change",
                {{"line", "irq" + std::to_string(k)}, {"level", lv[k] ? "1" : "0"}}, dt::obs::Level::Debug);
  }
}

void FpgaContainer::follow_clock() { clk_sig_.write(clk_in->read()); }

void FpgaContainer::no_blocks_b_transport(tlm::tlm_generic_payload& gp, sc_time&) {
  gp.set_response_status(tlm::TLM_ADDRESS_ERROR_RESPONSE);
}

void FpgaContainer::before_end_of_elaboration() {
  if (!insts_.empty()) return;
  no_blocks_ = std::make_unique<tlm_utils::simple_target_socket<FpgaContainer>>("no_blocks");
  no_blocks_->register_b_transport(this, &FpgaContainer::no_blocks_b_transport);
  router_.initiator.bind(*no_blocks_);
}

void FpgaContainer::end_of_elaboration() {
  bool any_irq = false;
  sc_spawn_options o;
  o.spawn_method();
  o.dont_initialize();
  for (auto& i : insts_)
    if (i.irq_src) { o.set_sensitivity(&i.irq_src->value_changed_event()); any_irq = true; }
  if (any_irq) sc_spawn([this] { update_irqs(); }, sc_gen_unique_name("irq_or"), &o);
  for (unsigned k = 0; k < cfg_.irq_count; ++k) dt::common::write_if_bound(irq[k], false);

  if (clk_in.size() > 0) {
    sc_spawn_options c;
    c.spawn_method();
    c.set_sensitivity(&clk_in->value_changed_event());
    sc_spawn([this] { follow_clock(); }, sc_gen_unique_name("clk_follow"), &c);
  }
  if (reset.size() > 0) {
    sc_spawn_options r;
    r.spawn_method();
    r.dont_initialize();
    r.set_sensitivity(&reset->value_changed_event());
    sc_spawn([this] { if (reset->read()) reset_blocks(); }, sc_gen_unique_name("reset_watch"), &r);
  }
}

void FpgaContainer::b_transport(tlm::tlm_generic_payload& gp, sc_time& delay) {
  if (dt::common::read_or(reset, false)) {  // fabric held in reset: nobody answers
    gp.set_response_status(tlm::TLM_GENERIC_ERROR_RESPONSE);
    return;
  }
  to_router_->b_transport(gp, delay);
  if (gp.get_response_status() == tlm::TLM_ADDRESS_ERROR_RESPONSE &&
      cfg_.unmapped == ContainerConfig::Unmapped::Raz && !router_.decode(gp.get_address())) {
    if (gp.is_read()) std::memset(gp.get_data_ptr(), 0, gp.get_data_length());
    gp.set_response_status(tlm::TLM_OK_RESPONSE);
  }
}

unsigned FpgaContainer::transport_dbg(tlm::tlm_generic_payload& gp) {
  unsigned n = to_router_->transport_dbg(gp);
  if (n == 0 && cfg_.unmapped == ContainerConfig::Unmapped::Raz && !router_.decode(gp.get_address())) {
    if (gp.is_read()) std::memset(gp.get_data_ptr(), 0, gp.get_data_length());
    gp.set_response_status(tlm::TLM_OK_RESPONSE);
    return gp.get_data_length();
  }
  return n;
}

}  // namespace dt::fpga
