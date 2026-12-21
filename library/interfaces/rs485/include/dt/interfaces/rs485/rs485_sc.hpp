// SPDX-License-Identifier: Apache-2.0
// Common RS-485/RS-422 transceiver, SystemC component (LTC2855, ADM2682E, ADM2491E).
//
// Ports (all optional, bind only what the board uses):
//   di_frame  uart_frame target: the UART's tx_frame (frame level, one call per character)
//   ro_frame  uart_frame initiator: to the UART's rx_frame
//   di        net in:  DI / TxD pin at signal level (UART tx, or a GPIO pad)
//   ro        net out: RO / RxD pin. Driven while the receiver is on, HiZ otherwise
//   de        net in:  DE pin, high = driver on (usually a GPIO pad)
//   re_n      net in:  RE pin, low = receiver on. Boards that tie DE and RE put both on one wire
//   te        net in:  TE pin of the LTC2855 (120 ohm termination); ignored by the other parts
//   ab        net in:  receiver inputs A/B as one resolved wire (High = A-B > 0 = logic 1)
//   yz        net out: driver outputs Y/Z. Half duplex: ab and yz on the same wire
//   bus_power signal in: ADM2491E VDD2 present (false = bus side unpowered)
//
// The RS-485 line itself is a dt::common::Net shared by every node. Characters at frame level
// go to every transceiver whose ab is the wire this one's yz drives (the own node included
// when half duplex: the echo firmware has to deal with). Signal level works through the net.
#pragma once

#include <systemc>
#include <tlm>
#include <tlm_utils/simple_initiator_socket.h>
#include <tlm_utils/simple_target_socket.h>

#include <deque>
#include <string>

#include "dt/common/net.hpp"
#include "dt/common/signal.hpp"
#include "dt/interfaces/rs485/rs485_core.hpp"
#include "dt/serial/serial_frame_tlm.hpp"

namespace dt::interfaces::rs485 {

// One field per manifest parameter (manifest.yaml is the reference).
struct Params {
  Config core;
  std::string level = "auto";   // auto | frame | signal; auto = signal if `di` is connected
};

class Rs485Transceiver : public sc_core::sc_module {
 public:
  tlm_utils::simple_target_socket_optional<Rs485Transceiver> di_frame;
  tlm_utils::simple_initiator_socket_optional<Rs485Transceiver> ro_frame;
  dt::common::NetPort di, ro, de, re_n, te, ab, yz;
  dt::common::SignalInPort bus_power;

  SC_HAS_PROCESS(Rs485Transceiver);
  explicit Rs485Transceiver(sc_core::sc_module_name name, const Params& p = Params{});
  ~Rs485Transceiver() override;

  // ---- test-system hooks (same simulation clock) ----------------------------------------
  void set_de(bool v) { core_.set_de(v, now_s()); changed(); }
  void set_re_n(bool v) { core_.set_re_n(v, now_s()); changed(); }
  void set_te(bool v) { core_.set_te(v, now_s()); changed(); termination_changed(); }
  void set_bus_power(bool on) { core_.set_bus_power(on, now_s()); changed(); }
  bool driver_on() const { return core_.driver_on_at(now_s()); }
  bool receiver_on() const { return core_.receiver_on_at(now_s()); }
  bool line_terminated() const;            // any termination on this node's ab wire
  unsigned terminations_on_line() const;
  bool half_duplex() const;                // ab and yz on the same wire
  RxOut ro_state() const { return ro_out_; }
  Core& core() { return core_; }
  const Core& core() const { return core_; }

  void set_event_sink(dt::obs::EventSink s) { core_.publisher().set_local_sink(std::move(s)); }
  dt::obs::Publisher& publisher() { return core_.publisher(); }

 private:
  static double now_s() { return sc_core::sc_time_stamp().to_seconds(); }
  bool frame_mode() const { return level_ == "frame" || (level_ == "auto" && di.size() == 0); }
  void end_of_elaboration() override;
  void start_of_simulation() override;
  void run();
  void pins_method();
  void drive_method();
  void yz_apply();
  void ro_apply();
  void changed();
  void termination_changed();
  void di_b_transport(tlm::tlm_generic_payload& gp, sc_core::sc_time& delay);
  void line_frame(const dt::serial::SerialFrame& f, const Core* sender);

  Params p_;
  std::string level_;
  Core core_;
  int yz_drv_ = -1, ro_drv_ = -1, bias_drv_ = -1;
  bool registered_ = false, warned_no_line_ = false;
  int last_terms_ = -1;
  bool last_term_on_ = false;
  dt::common::Drive yz_last_ = dt::common::Drive::HiZ, ro_last_ = dt::common::Drive::HiZ;
  bool yz_init_ = false, ro_init_ = false;
  RxOut ro_out_ = RxOut::HiZ;
  std::deque<dt::common::Drive> yz_q_, ro_q_;
  sc_core::sc_event_queue yz_ev_, ro_ev_;
  sc_core::sc_event kick_, out_ev_;
};

}  // namespace dt::interfaces::rs485
