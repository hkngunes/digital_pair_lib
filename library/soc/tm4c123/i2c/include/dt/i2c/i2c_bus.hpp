// SPDX-License-Identifier: Apache-2.0
// Transaction-level I2C bus (rule I2C6 in dt/iface/i2c_link.hpp). PROPOSAL for
// library/common (PROPOSALS_ssi_i2c.md P-3); kept next to the TM4C123 I2C model.
//
//   masters   multi target socket: bind every master's i2c initiator here
//   slaves    multi initiator socket: bind every slave's i2c target here
//   busy      signal out: true from a START until the STOP (drive masters' bus_busy)
//
// Start is broadcast to all slaves; the ones that ACK are kept for Write/Read/Stop
// of this transfer (several ACKs = address conflict: write ACK is wired-OR, read
// data is wired-AND, event address_conflict). A Start from a master that does not
// own the bus while it is busy gets arb_lost.
#pragma once

#include <systemc>
#include <tlm>
#include <tlm_utils/multi_passthrough_initiator_socket.h>
#include <tlm_utils/multi_passthrough_target_socket.h>

#include <vector>

#include "dt/common/signal.hpp"
#include "dt/iface/i2c_link.hpp"
#include "dt/obs/hub.hpp"

namespace dt::i2c {

class I2cBus : public sc_core::sc_module {
 public:
  tlm_utils::multi_passthrough_target_socket<I2cBus, 32, tlm::tlm_base_protocol_types, 0,
                                             sc_core::SC_ZERO_OR_MORE_BOUND>
      masters;
  tlm_utils::multi_passthrough_initiator_socket<I2cBus, 32, tlm::tlm_base_protocol_types, 0,
                                                sc_core::SC_ZERO_OR_MORE_BOUND>
      slaves;
  dt::common::SignalOutPort busy;

  SC_HAS_PROCESS(I2cBus);
  explicit I2cBus(sc_core::sc_module_name name);

  dt::obs::Publisher& publisher() { return pub_; }
  bool is_busy() const { return owner_ >= 0; }

 private:
  void b_transport(int id, tlm::tlm_generic_payload& gp, sc_core::sc_time& delay);
  bool call(unsigned slave, dt::iface::I2cExtension& ext, sc_core::sc_time& delay);
  void set_busy(bool b);
  void busy_method();   // the only writer of 'busy' (masters call from their own threads)
  void start_of_simulation() override;

  int owner_ = -1;
  bool busy_val_ = false;
  sc_core::sc_event busy_ev_;
  std::vector<unsigned> selected_;
  dt::obs::Publisher pub_;
};

}  // namespace dt::i2c
