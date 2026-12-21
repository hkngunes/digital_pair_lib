// SPDX-License-Identifier: Apache-2.0
// Generic FPGA container (manifest type: fpga_container). Architecture doc section 5:
// "address map, clock, interrupt lines and a single bridge port facing the CPU".
//
//   bridge  : TLM target socket. The CPU-side bridge (EMIF16, later SPI ...) binds its
//             FPGA initiator here. Addresses are the container's own address map (bytes, LE).
//   irq[i]  : interrupt outputs (FPGA pins to the CPU, e.g. fpga.irq[0] -> mcu.xint1).
//             Line i = OR of every block whose spec has irq = i.
//   clk_in  : optional clock input (Hz). Unbound -> ContainerConfig::clock_hz.
//   reset   : optional reset input (true = in reset); rising edge resets every block.
//
// Blocks come from BlockRegistry by type name. Built-ins: ip_regbank, ip_scratch_ram.
// Device-specific containers (Intel MAX 10 10M16/10M50 ...) wrap or derive from this class
// and add device limits (address space, pin count, IRQ count); see README.
#pragma once

#include <systemc>
#include <tlm>
#include <tlm_utils/simple_initiator_socket.h>
#include <tlm_utils/simple_target_socket.h>

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "dt/common/bus_router.hpp"
#include "dt/common/clock.hpp"
#include "dt/common/irq.hpp"
#include "dt/fpga/container/ip_block.hpp"
#include "dt/obs/hub.hpp"

namespace dt::fpga {

struct BlockSpec {
  std::string id;       // instance id, e.g. "regs"
  std::string type;     // registry type, e.g. "ip_regbank"
  uint64_t base = 0;    // byte address in the container map
  Params params;
  int irq = -1;         // container irq line driven by the block's irq output, -1 = none
};

struct ContainerConfig {
  double clock_hz = 100e6;            // fabric clock when clk_in is unbound
  unsigned irq_count = 4;             // number of irq[] outputs
  uint64_t addr_space = 0x10000;      // size of the container address map (bytes)
  enum class Unmapped { Error, Raz } unmapped = Unmapped::Error;  // access with no block
  std::vector<BlockSpec> blocks;
};

class FpgaContainer : public sc_core::sc_module {
 public:
  tlm_utils::simple_target_socket<FpgaContainer> bridge;
  sc_core::sc_vector<dt::common::IrqOutPort> irq;
  dt::common::ClockInPort clk_in;
  dt::common::ResetInPort reset;

  SC_HAS_PROCESS(FpgaContainer);
  FpgaContainer(sc_core::sc_module_name n, ContainerConfig cfg);
  ~FpgaContainer() override;

  IpBlock* block(const std::string& id) const;
  const std::vector<BlockSpec>& specs() const { return cfg_.blocks; }
  dt::common::BusRouter& router() { return router_; }
  double clock_hz() const { return clk_sig_.read(); }
  bool irq_level(unsigned line) const;   // current OR result (also when irq[line] is unbound)
  void reset_blocks();

 private:
  void add_block(const BlockSpec& s);
  void b_transport(tlm::tlm_generic_payload& gp, sc_core::sc_time& delay);
  unsigned transport_dbg(tlm::tlm_generic_payload& gp);
  void end_of_elaboration() override;
  void before_end_of_elaboration() override;
  void no_blocks_b_transport(tlm::tlm_generic_payload& gp, sc_core::sc_time& delay);
  void update_irqs();
  void follow_clock();

  ContainerConfig cfg_;
  dt::common::BusRouter router_;
  tlm_utils::simple_initiator_socket<FpgaContainer> to_router_;
  // An image without blocks (a part on a board whose design is not known yet): the router's
  // initiator still needs one binding; nothing is mapped, so every access is unmapped.
  std::unique_ptr<tlm_utils::simple_target_socket<FpgaContainer>> no_blocks_;
  dt::common::ClockRate clk_sig_;
  struct Inst {
    BlockSpec spec;
    std::unique_ptr<IpBlock> blk;
    std::unique_ptr<sc_core::sc_signal<bool>> irq_src;
  };
  std::vector<Inst> insts_;
  std::vector<bool> levels_;
  dt::obs::Publisher pub_;
};

ContainerConfig::Unmapped parse_unmapped(const std::string& s);

}  // namespace dt::fpga
