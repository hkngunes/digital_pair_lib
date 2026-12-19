// SPDX-License-Identifier: Apache-2.0
#include "dt/fpga/container/blocks.hpp"

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <stdexcept>

namespace dt::fpga {

using namespace sc_core;

namespace {
inline bool be_on(const tlm::tlm_generic_payload& gp, unsigned i) {
  const unsigned char* be = gp.get_byte_enable_ptr();
  const unsigned n = gp.get_byte_enable_length();
  return !be || n == 0 || be[i % n] != 0;
}
}  // namespace

// ------------------------------------------------------------------ ip_regbank
IpRegBank::IpRegBank(sc_module_name n, const Params& p)
    : IpBlock(n), socket("socket"),
      id_(static_cast<uint16_t>(param_u64(p, "id_value", 0x5A17))),
      version_(static_cast<uint16_t>(param_u64(p, "version", 0x0100))),
      scratch_n_(static_cast<unsigned>(param_u64(p, "scratch_count", 8))),
      window_(param_u64(p, "window_size", 0x100)),
      raz_(param_str(p, "reserved", "raz") == "raz"),
      latency_(param_f64(p, "latency_ns", 0.0), SC_NS),
      pub_(name()) {
  const std::string res = param_str(p, "reserved", "raz");
  if (res != "raz" && res != "error") throw std::invalid_argument("ip_regbank: reserved must be raz|error");
  if (scratch_n_ > 1024) throw std::invalid_argument("ip_regbank: scratch_count must be <= 1024");
  if (window_ < SCRATCH0 + 2ull * scratch_n_)
    throw std::invalid_argument("ip_regbank: window_size too small for scratch_count");
  scratch_.assign(scratch_n_, 0);
  socket.register_b_transport(this, &IpRegBank::b_transport);
  socket.register_transport_dbg(this, &IpRegBank::transport_dbg);
}

void IpRegBank::reset() {
  ctrl_ = status_ = enable_ = wcount_ = last_wr_ = 0;
  std::fill(scratch_.begin(), scratch_.end(), 0);
  update_irq();
}

bool IpRegBank::reg_exists(uint32_t off) const {
  return off < SCRATCH0 || (off >= SCRATCH0 && (off - SCRATCH0) / 2 < scratch_n_);
}

uint16_t IpRegBank::peek(uint32_t off) const {
  switch (off) {
    case ID: return id_;
    case VERSION: return version_;
    case CTRL: return ctrl_;
    case IRQ_STATUS: return status_;
    case IRQ_ENABLE: return enable_;
    case IRQ_SET: return 0;
    case WRITE_COUNT: return wcount_;
    case LAST_WR_ADDR: return last_wr_;
    default:
      if (off >= SCRATCH0 && (off - SCRATCH0) / 2 < scratch_n_) return scratch_[(off - SCRATCH0) / 2];
      return 0;
  }
}

void IpRegBank::raise(uint16_t bits) {
  status_ |= bits;
  update_irq();
}

void IpRegBank::update_irq() {
  const bool lvl = (status_ & enable_) != 0;
  if (lvl != irq_lvl_) {
    irq_lvl_ = lvl;
    dt::common::write_if_bound(irq, lvl);
    if (pub_.enabled(dt::obs::Level::Debug))
      pub_.emit(sc_time_stamp().to_seconds(), "irq_change", {{"level", lvl ? "1" : "0"}}, dt::obs::Level::Debug);
  }
}

void IpRegBank::write_reg(uint32_t off, uint16_t v, uint16_t m, bool debug) {
  auto merge = [&](uint16_t& r) { r = static_cast<uint16_t>((r & ~m) | (v & m)); };
  switch (off) {
    case CTRL: merge(ctrl_); break;
    case IRQ_STATUS:
      if (debug) merge(status_); else status_ = static_cast<uint16_t>(status_ & ~(v & m));
      break;
    case IRQ_ENABLE: merge(enable_); break;
    case IRQ_SET: if (!debug) status_ |= static_cast<uint16_t>(v & m); break;
    case ID: case VERSION: case WRITE_COUNT: case LAST_WR_ADDR: break;  // read-only: ignored
    default:
      if (off >= SCRATCH0 && (off - SCRATCH0) / 2 < scratch_n_) merge(scratch_[(off - SCRATCH0) / 2]);
      break;
  }
  if (!debug) last_wr_ = static_cast<uint16_t>(off);
}

unsigned IpRegBank::access(tlm::tlm_generic_payload& gp, bool debug) {
  const uint64_t a = gp.get_address();
  const unsigned len = gp.get_data_length();
  unsigned char* p = gp.get_data_ptr();
  if (len == 0 || (len > 1 && ((a & 1) || (len & 1))) || gp.get_streaming_width() < len) {
    gp.set_response_status(tlm::TLM_BURST_ERROR_RESPONSE);
    return 0;
  }
  if (a + len > window_) { gp.set_response_status(tlm::TLM_ADDRESS_ERROR_RESPONSE); return 0; }
  for (uint64_t b = a & ~1ull; b < a + len; b += 2)
    if (!reg_exists(static_cast<uint32_t>(b)) && !raz_) {
      gp.set_response_status(tlm::TLM_ADDRESS_ERROR_RESPONSE);
      return 0;
    }
  for (uint64_t b = a & ~1ull; b < a + len; b += 2) {
    const uint32_t off = static_cast<uint32_t>(b);
    uint16_t m = 0, v = 0;
    for (unsigned lane = 0; lane < 2; ++lane) {
      const uint64_t byte = b + lane;
      if (byte < a || byte >= a + len) continue;
      const unsigned i = static_cast<unsigned>(byte - a);
      if (!be_on(gp, i)) continue;
      m |= static_cast<uint16_t>(0xFF << (8 * lane));
      if (gp.is_write()) v |= static_cast<uint16_t>(p[i] << (8 * lane));
    }
    if (gp.is_read()) {
      const uint16_t r = peek(off);
      for (unsigned lane = 0; lane < 2; ++lane)
        if (m & (0xFF << (8 * lane))) p[b + lane - a] = static_cast<uint8_t>(r >> (8 * lane));
    } else if (gp.is_write() && m && reg_exists(off)) {
      write_reg(off, v, m, debug);
    }
  }
  if (gp.is_write() && !debug) ++wcount_;
  if (gp.is_write()) update_irq();
  gp.set_response_status(tlm::TLM_OK_RESPONSE);
  return len;
}

void IpRegBank::b_transport(tlm::tlm_generic_payload& gp, sc_time& delay) {
  access(gp, false);
  delay += latency_;
}
unsigned IpRegBank::transport_dbg(tlm::tlm_generic_payload& gp) { return access(gp, true); }

// ------------------------------------------------------------------ ip_scratch_ram
IpScratchRam::IpScratchRam(sc_module_name n, const Params& p)
    : IpBlock(n), socket("socket"),
      init_(static_cast<uint8_t>(param_u64(p, "init", 0))),
      latency_(param_f64(p, "latency_ns", 0.0), SC_NS) {
  const uint64_t size = param_u64(p, "size_bytes", 4096);
  if (size == 0 || size > (64ull << 20)) throw std::invalid_argument("ip_scratch_ram: size_bytes must be 1..64 MiB");
  mem_.assign(size, init_);
  socket.register_b_transport(this, &IpScratchRam::b_transport);
  socket.register_transport_dbg(this, &IpScratchRam::transport_dbg);
}

void IpScratchRam::reset() { std::fill(mem_.begin(), mem_.end(), init_); }

unsigned IpScratchRam::access(tlm::tlm_generic_payload& gp) {
  const uint64_t a = gp.get_address();
  const unsigned len = gp.get_data_length();
  if (gp.get_streaming_width() < len) { gp.set_response_status(tlm::TLM_BURST_ERROR_RESPONSE); return 0; }
  if (a + len > mem_.size()) { gp.set_response_status(tlm::TLM_ADDRESS_ERROR_RESPONSE); return 0; }
  unsigned char* p = gp.get_data_ptr();
  for (unsigned i = 0; i < len; ++i) {
    if (!be_on(gp, i)) continue;
    if (gp.is_read()) p[i] = mem_[a + i];
    else if (gp.is_write()) mem_[a + i] = p[i];
  }
  gp.set_response_status(tlm::TLM_OK_RESPONSE);
  return len;
}

void IpScratchRam::b_transport(tlm::tlm_generic_payload& gp, sc_time& delay) {
  access(gp);
  delay += latency_;
}
unsigned IpScratchRam::transport_dbg(tlm::tlm_generic_payload& gp) { return access(gp); }

// ------------------------------------------------------------------ registry
void register_builtin_blocks(BlockRegistry& r) {
  r.add("ip_regbank", [](const char* n, const Params& p) { return std::make_unique<IpRegBank>(n, p); });
  r.add("ip_scratch_ram", [](const char* n, const Params& p) { return std::make_unique<IpScratchRam>(n, p); });
}

}  // namespace dt::fpga
