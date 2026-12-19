// SPDX-License-Identifier: Apache-2.0
// Two trivial built-in FPGA blocks, enough to test a CPU<->FPGA bridge end to end and to
// serve as templates for real IP blocks (ip_uart, ip_gpio, ip_fft ...).
//
// ip_regbank: 16-bit register bank (offsets in bytes, 16-bit registers at even offsets)
//   0x00 ID            ro  param id_value (default 0x5A17)
//   0x02 VERSION       ro  param version  (default 0x0100)
//   0x04 CTRL          rw  plain storage
//   0x06 IRQ_STATUS    w1c interrupt status bits
//   0x08 IRQ_ENABLE    rw  irq output = (IRQ_STATUS & IRQ_ENABLE) != 0 (level, I1)
//   0x0A IRQ_SET       wo  writing 1s sets IRQ_STATUS bits (software/test trigger); reads 0
//   0x0C WRITE_COUNT   ro  number of bus write transactions received (wraps at 16 bits)
//   0x0E LAST_WR_ADDR  ro  offset of the last register written (shows bus cycle order)
//   0x10 + 2k SCRATCH[k] rw  k < scratch_count (param, default 8)
//   other offsets in the window: params reserved = raz (default) | error
// ip_scratch_ram: byte-addressed RAM, param size_bytes (default 4096), init (fill byte),
//   latency_ns (response time per access; through the EMIF16 bridge this becomes EMxWAIT
//   cycles when EW = 1).
// Both: 8/16/32-bit (and longer, even) accesses, byte enables, side-effect-free transport_dbg.
#pragma once

#include <tlm_utils/simple_target_socket.h>

#include <cstdint>
#include <vector>

#include "dt/fpga/container/ip_block.hpp"
#include "dt/obs/hub.hpp"

namespace dt::fpga {

class IpRegBank : public IpBlock {
 public:
  enum : uint32_t {
    ID = 0x00, VERSION = 0x02, CTRL = 0x04, IRQ_STATUS = 0x06, IRQ_ENABLE = 0x08,
    IRQ_SET = 0x0A, WRITE_COUNT = 0x0C, LAST_WR_ADDR = 0x0E, SCRATCH0 = 0x10,
  };
  tlm_utils::simple_target_socket<IpRegBank> socket;

  IpRegBank(sc_core::sc_module_name n, const Params& p);
  tlm::tlm_target_socket<32>& bus_socket() override { return socket; }
  uint64_t window_size() const override { return window_; }
  const char* type_name() const override { return "ip_regbank"; }
  void reset() override;

  uint16_t peek(uint32_t off) const;     // side-effect-free register read
  void raise(uint16_t bits);             // model-side interrupt source (sets IRQ_STATUS)

 private:
  void b_transport(tlm::tlm_generic_payload& gp, sc_core::sc_time& delay);
  unsigned transport_dbg(tlm::tlm_generic_payload& gp);
  unsigned access(tlm::tlm_generic_payload& gp, bool debug);
  bool reg_exists(uint32_t off) const;
  void write_reg(uint32_t off, uint16_t v, uint16_t mask, bool debug);
  void update_irq();

  uint16_t id_, version_;
  unsigned scratch_n_;
  uint64_t window_;
  bool raz_;
  sc_core::sc_time latency_;
  bool irq_lvl_ = false;
  uint16_t ctrl_ = 0, status_ = 0, enable_ = 0, wcount_ = 0, last_wr_ = 0;
  std::vector<uint16_t> scratch_;
  dt::obs::Publisher pub_;
};

class IpScratchRam : public IpBlock {
 public:
  tlm_utils::simple_target_socket<IpScratchRam> socket;

  IpScratchRam(sc_core::sc_module_name n, const Params& p);
  tlm::tlm_target_socket<32>& bus_socket() override { return socket; }
  uint64_t window_size() const override { return mem_.size(); }
  const char* type_name() const override { return "ip_scratch_ram"; }
  void reset() override;
  std::vector<uint8_t>& memory() { return mem_; }

 private:
  void b_transport(tlm::tlm_generic_payload& gp, sc_core::sc_time& delay);
  unsigned transport_dbg(tlm::tlm_generic_payload& gp);
  unsigned access(tlm::tlm_generic_payload& gp);

  std::vector<uint8_t> mem_;
  uint8_t init_;
  sc_core::sc_time latency_;
};

void register_builtin_blocks(BlockRegistry& r);

}  // namespace dt::fpga
