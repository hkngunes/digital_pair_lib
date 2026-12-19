// SPDX-License-Identifier: Apache-2.0
// SPI chip-select demultiplexer for frame-level SPI (spi_frame + SP1..SP6).
// PROPOSAL for library/common (PROPOSALS_ssi_i2c.md P-2); kept next to the SSI model.
//
// Boards often select SPI slaves with GPIO pins instead of the SSI's own Fss.
// The demux sits between one master (spi_in) and up to N slaves (spi_out[i]) and
// forwards each word to the slave whose cs_n[i] is low (active low, like the pin).
//   - none low: nothing is forwarded, MISO reads all ones (SP4), event no_slave_selected
//   - several low: forwarded to all, MISO = AND of the answers (open-drain-like), event cs_conflict
//   - cs_n[i] unbound: slave i is selected by the master's own Fss (forwarded when no
//     GPIO-selected slave is active)
// SpiLinkExtension is rewritten per slave: cs_begin = first word since cs_n[i] fell.
//   SP6 (proposal): when cs_n[i] rises, a zero-bit call with cs_begin = false,
//   cs_end = true closes the frame, but only for slaves listed in Params::end_marker
//   (legacy slaves such as the AS5048A would take it as an empty frame).
#pragma once

#include <systemc>
#include <tlm>
#include <tlm_utils/multi_passthrough_initiator_socket.h>
#include <tlm_utils/simple_target_socket.h>

#include <vector>

#include "dt/common/signal.hpp"
#include "dt/iface/spi_frame.hpp"
#include "dt/iface/spi_link.hpp"
#include "dt/obs/hub.hpp"

namespace dt::spi {

class SpiCsDemux : public sc_core::sc_module {
 public:
  struct Params {
    unsigned slaves = 1;
    std::vector<bool> end_marker;  // per slave, SP6 (default false)
  };

  tlm_utils::simple_target_socket<SpiCsDemux> spi_in;
  tlm_utils::multi_passthrough_initiator_socket<SpiCsDemux, 32, tlm::tlm_base_protocol_types, 0,
                                                sc_core::SC_ZERO_OR_MORE_BOUND>
      spi_out;
  sc_core::sc_vector<dt::common::SignalInPort> cs_n;

  SC_HAS_PROCESS(SpiCsDemux);
  SpiCsDemux(sc_core::sc_module_name name, const Params& p);

  dt::obs::Publisher& publisher() { return pub_; }

 private:
  void b_transport(tlm::tlm_generic_payload& gp, sc_core::sc_time& delay);
  void cs_thread(unsigned i);
  bool selected(unsigned i) const;

  Params params_;
  std::vector<bool> in_frame_;
  dt::obs::Publisher pub_;
};

}  // namespace dt::spi
