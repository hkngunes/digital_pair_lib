// SPDX-License-Identifier: Apache-2.0
// Block interface of the generic FPGA container (architecture doc section 5:
// "every block implements the same interface: register read/write, interrupt,
// signal ports and events").
//
// A block is an sc_module that
//   - exposes one TLM target socket (bus_socket()) seen at OFFSETS from its base (B2),
//     little-endian (B3); it should accept 8/16/32-bit accesses because the EMIF16 bridge
//     issues 16-bit (and byte-enabled) accesses,
//   - may drive one level IRQ output `irq` (I1); the container ORs blocks that share a line,
//   - reads the container clock from `clk` (Hz, C1),
//   - returns to its reset state in reset(),
//   - publishes events through its own dt::obs::Publisher.
// Signal/analog ports specific to a block (UART pins, GPIO pins ...) are declared by the
// block itself and listed in its manifest; the container does not route them.
//
// New block types are added with BlockRegistry::instance().add("ip_xxx", factory) before
// the container is constructed (see README "Yeni blok eklemek").
#pragma once

#include <systemc>
#include <tlm>

#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "dt/common/clock.hpp"
#include "dt/common/irq.hpp"

namespace dt::fpga {

// Block parameters as written in the board file (values as strings; numbers may be
// decimal or 0x-hex). Typed getters throw std::invalid_argument with the key name.
using Params = std::map<std::string, std::string>;
uint64_t param_u64(const Params& p, const std::string& key, uint64_t dflt);
double param_f64(const Params& p, const std::string& key, double dflt);
bool param_bool(const Params& p, const std::string& key, bool dflt);
std::string param_str(const Params& p, const std::string& key, const std::string& dflt);

class IpBlock : public sc_core::sc_module {
 public:
  dt::common::ClockInPort clk;   // container clock, Hz
  dt::common::IrqOutPort irq;    // optional level interrupt request

  explicit IpBlock(sc_core::sc_module_name n) : sc_core::sc_module(n), clk("clk"), irq("irq") {}
  virtual tlm::tlm_target_socket<32>& bus_socket() = 0;
  virtual uint64_t window_size() const = 0;
  virtual const char* type_name() const = 0;
  virtual void reset() {}
  double clock_hz() const { return dt::common::read_or(clk, 0.0); }
};

using BlockFactory =
    std::function<std::unique_ptr<IpBlock>(const char* inst_name, const Params& params)>;

class BlockRegistry {
 public:
  static BlockRegistry& instance();
  void add(const std::string& type, BlockFactory f);
  bool has(const std::string& type) const { return factories_.count(type) != 0; }
  std::unique_ptr<IpBlock> create(const std::string& type, const char* inst_name, const Params& p) const;
  std::vector<std::string> types() const;

 private:
  BlockRegistry();
  std::map<std::string, BlockFactory> factories_;
};

}  // namespace dt::fpga
