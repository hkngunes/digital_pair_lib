// SPDX-License-Identifier: Apache-2.0
// ip_avalon_pio: Intel PIO core (Embedded Peripherals IP UG), pins on board Nets.
#define SC_INCLUDE_DYNAMIC_PROCESSES
#include "dt/fpga/max10/blocks.hpp"

#include <stdexcept>

namespace dt::fpga::max10 {

using namespace sc_core;
using dt::common::Drive;

IpAvalonPio::IpAvalonPio(sc_module_name n, const Params& p)
    : RegBlock32(n, 0x20, p_f64(p, "latency_ns", 0.0)) {
  width_ = static_cast<unsigned>(p_u64(p, "width", 8));
  if (width_ < 1 || width_ > 32) throw std::invalid_argument("ip_avalon_pio: width must be 1..32");
  mask_ = width_ == 32 ? 0xFFFFFFFFu : ((1u << width_) - 1u);
  reset_value_ = static_cast<uint32_t>(p_u64(p, "reset_value", 0)) & mask_;
  const std::string d = p_str(p, "direction", "bidir");
  if (d == "input") dir_ = Dir::Input;
  else if (d == "output") dir_ = Dir::Output;
  else if (d == "bidir") dir_ = Dir::Bidir;
  else throw std::invalid_argument("ip_avalon_pio: direction must be input|output|bidir");
  const std::string e = p_str(p, "edge", "none");
  if (e == "none") edge_ = Edge::None;
  else if (e == "rising") edge_ = Edge::Rising;
  else if (e == "falling") edge_ = Edge::Falling;
  else if (e == "any") edge_ = Edge::Any;
  else throw std::invalid_argument("ip_avalon_pio: edge must be none|rising|falling|any");
  const std::string it = p_str(p, "irq_type", "level");
  if (it != "level" && it != "edge") throw std::invalid_argument("ip_avalon_pio: irq_type must be level|edge");
  irq_edge_ = it == "edge";
  if (irq_edge_ && edge_ == Edge::None) throw std::invalid_argument("ip_avalon_pio: irq_type edge needs edge != none");
  bit_clear_ = p_str(p, "edge_bit_clear", "false") == "true";
  for (unsigned i = 0; i < width_; ++i) pins_.push_back(std::make_unique<PinDrive>(("d" + std::to_string(i)).c_str()));
  out_ = reset_value_;
}

dt::common::NetPort* IpAvalonPio::pin_port(const std::string& s) {
  for (unsigned i = 0; i < width_; ++i)
    if (s == "d" + std::to_string(i)) return &pins_[i]->port;
  return nullptr;
}

uint32_t IpAvalonPio::inputs() const {
  uint32_t v = 0;
  for (unsigned i = 0; i < width_; ++i)
    if (pins_[i]->level(false)) v |= 1u << i;
  return v;
}

void IpAvalonPio::end_of_elaboration() {
  for (auto& p : pins_) p->connect(std::string(name()) + "." + p->port.basename());
  sc_spawn_options o;
  o.spawn_method();
  o.dont_initialize();
  bool any = false;
  for (auto& p : pins_)
    if (p->has_port()) { o.set_sensitivity(&p->port->value_changed_event()); any = true; }
  if (any) sc_spawn([this] { on_pins(); }, sc_gen_unique_name("pins"), &o);
  if (dev_) {
    sc_spawn_options u;
    u.spawn_method();
    u.set_sensitivity(&dev_->user_mode_event());
    sc_spawn([this] { drive(); }, sc_gen_unique_name("mode"), &u);
  } else {
    drive();
  }
  last_in_ = inputs();
}

void IpAvalonPio::drive() {
  const uint32_t oe = !live() ? 0u : dir_ == Dir::Output ? mask_ : dir_ == Dir::Bidir ? dirreg_ : 0u;
  for (unsigned i = 0; i < width_; ++i)
    pins_[i]->drive((oe >> i) & 1u ? ((out_ >> i) & 1u ? Drive::High : Drive::Low) : Drive::HiZ);
}

void IpAvalonPio::on_pins() {
  const uint32_t in = inputs();
  const uint32_t rise = in & ~last_in_, fall = ~in & last_in_;
  last_in_ = in;
  if (!live()) return;
  switch (edge_) {
    case Edge::Rising: capture_ |= rise; break;
    case Edge::Falling: capture_ |= fall; break;
    case Edge::Any: capture_ |= rise | fall; break;
    case Edge::None: break;
  }
  capture_ &= mask_;
  update_irq();
}

void IpAvalonPio::update_irq() {
  const bool lvl = irq_edge_ ? (capture_ & irqmask_) != 0 : (inputs() & irqmask_) != 0;
  set_irq(lvl);
}

void IpAvalonPio::reset() {
  out_ = reset_value_; dirreg_ = 0; irqmask_ = 0; capture_ = 0;
  drive();
  update_irq();
}

bool IpAvalonPio::reg_read(uint32_t off, uint32_t& v, bool) {
  switch (off) {
    case 0x00: v = dir_ == Dir::Output ? out_ : inputs(); return true;
    case 0x04: v = dir_ == Dir::Bidir ? dirreg_ : 0; return true;
    case 0x08: v = irqmask_; return true;
    case 0x0C: v = capture_; return true;
    case 0x10: case 0x14: v = 0; return true;   // write-only
    default: v = 0; return true;                // reserved: read 0 (window is 0x20)
  }
}

bool IpAvalonPio::reg_write(uint32_t off, uint32_t v, uint8_t be) {
  uint32_t m = 0;
  for (unsigned l = 0; l < 4; ++l)
    if (be & (1u << l)) m |= 0xFFu << (8 * l);
  m &= mask_;
  switch (off) {
    case 0x00: out_ = (out_ & ~m) | (v & m); break;
    case 0x04: if (dir_ == Dir::Bidir) dirreg_ = (dirreg_ & ~m) | (v & m); break;
    case 0x08: irqmask_ = (irqmask_ & ~m) | (v & m); break;
    case 0x0C: capture_ = bit_clear_ ? capture_ & ~(v & m) : 0; break;   // edge_bit_clear off: any write clears all
    case 0x10: out_ |= v & m; break;
    case 0x14: out_ &= ~(v & m); break;
    default: break;
  }
  drive();
  update_irq();
  return true;
}

}  // namespace dt::fpga::max10
