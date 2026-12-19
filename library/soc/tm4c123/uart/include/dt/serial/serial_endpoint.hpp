// SPDX-License-Identifier: Apache-2.0
// Serial endpoint: the far end of a UART line at frame level ("uart_frame").
//
// Used as the EK-TM4C123GXL debugger virtual COM port (ICDI VCP, manifest
// icdi_vcp): UART0 (PA0/PA1) -> on-board ICDI -> USB CDC on the PC. In the twin
// the endpoint is
//   * always a test-system connection (same simulation clock): send(), expect via
//     wait_for(), received text, error injection with send_frame(), and
//   * optionally bridged to the host: a pseudo-terminal (mode "pty", e.g. open
//     /dev/pts/N with screen/minicom/pyserial) or a TCP socket (mode "tcp",
//     e.g. `nc 127.0.0.1 5000`), so a person or a tool can talk to the firmware.
//
// Line settings: baud 0 = "auto" (adopt the board side's bit time from its
// frames, like a PC terminal that is set to the right speed; at signal level,
// where there is no frame to learn from, auto means default_baud); otherwise the
// endpoint samples board frames with its own baud, so a mismatch shows up as
// garbage / framing errors exactly as with a wrong terminal setting.
#pragma once

#include <systemc>
#include <tlm>
#include <tlm_utils/simple_initiator_socket.h>
#include <tlm_utils/simple_target_socket.h>

#include <cstdint>
#include <deque>
#include <functional>
#include <string>
#include <vector>

#include "dt/common/net.hpp"
#include "dt/obs/hub.hpp"
#include "dt/serial/serial_frame_tlm.hpp"

namespace dt::serial {

struct EndpointParams {
  std::string mode = "test";     // test | pty | tcp
  double baud = 0;               // 0 = auto (match the board side), else fixed
  double default_baud = 115200;  // used to send before any frame was seen in auto mode
  unsigned data_bits = 8;
  std::string parity = "N";      // N E O M S
  unsigned stop_bits = 1;
  double char_gap_s = 0;         // idle time between characters sent to the board
  // host bridge
  std::string tcp_host = "127.0.0.1";
  unsigned tcp_port = 5000;      // 0 = pick a free port (see host_port())
  std::string pty_link;          // optional symlink to the pty slave, e.g. /tmp/tm4c_uart0
  double poll_interval_s = 1e-3; // simulation time between host polls
  bool realtime = false;         // pace simulation to wall-clock time (interactive use)
  bool log_bytes = true;         // publish vcp_rx / vcp_tx events
};

class SerialEndpoint : public sc_core::sc_module {
 public:
  tlm_utils::simple_initiator_socket_optional<SerialEndpoint> tx_frame;  // to the board RX
  tlm_utils::simple_target_socket_optional<SerialEndpoint> rx_frame;     // from the board TX
  // Signal level, as on the LaunchPad: board nets PA0 (U0RX) and PA1 (U0TX) through the
  // GPIO pads. vcp_txd: the endpoint drives it (ICDI TXD -> PA0). vcp_rxd: the endpoint
  // samples it (PA1 -> ICDI RXD) and adds a weak pull-up so an unconfigured pad idles high [V-1].
  dt::common::NetPort vcp_txd;
  dt::common::NetPort vcp_rxd;

  SC_HAS_PROCESS(SerialEndpoint);
  explicit SerialEndpoint(sc_core::sc_module_name name, const EndpointParams& p = EndpointParams{});
  ~SerialEndpoint() override;

  // ---- Test-system API (same simulation clock) ------------------------------------
  void send(const std::string& bytes);                 // queued, sent at line speed
  void send_bytes(const std::vector<uint8_t>& bytes);
  void send_frame(const SerialFrame& f);               // raw frame: wrong baud, bad parity, break...
  void send_break(double duration_s);
  const std::string& received() const { return rx_text_; }  // all correctly received bytes
  void clear_received() { rx_text_.clear(); rx_errors_ = 0; }
  unsigned rx_errors() const { return rx_errors_; }
  // Block the calling SC_THREAD until `pattern` appears in received() or timeout.
  bool wait_for(const std::string& pattern, const sc_core::sc_time& timeout);
  bool tx_idle() const { return txq_.empty() && !tx_busy_; }
  double line_baud() const;                            // current sending baud
  std::function<void(uint8_t, bool error)> on_byte;    // optional per-byte callback

  // ---- Host bridge ----------------------------------------------------------------
  const std::string& pty_path() const { return pty_path_; }
  unsigned host_port() const { return bound_port_; }
  bool host_connected() const { return client_fd_ >= 0 || (mode_pty() && master_fd_ >= 0); }

  dt::obs::Publisher& publisher() { return pub_; }

 private:
  bool mode_pty() const { return p_.mode == "pty"; }
  bool mode_tcp() const { return p_.mode == "tcp"; }
  LineFormat rx_format(const SerialFrame& f) const;
  SerialFrame make_tx(uint8_t c) const;
  void rx_b_transport(tlm::tlm_generic_payload& gp, sc_core::sc_time& delay);
  void handle_rx(const Received& r, double t);
  void rx_net_thread();
  void start_of_simulation() override;
  void tx_thread();
  void host_thread();
  void open_host();
  void close_host();
  void host_write(uint8_t c);

  EndpointParams p_;
  dt::obs::Publisher pub_;
  std::deque<SerialFrame> txq_;
  bool tx_busy_ = false;
  sc_core::sc_event tx_kick_, rx_event_;
  std::string rx_text_;
  unsigned rx_errors_ = 0;
  double learned_bit_time_s_ = 0;
  int txd_id_ = -1, rxd_pull_id_ = -1;
  // host
  int master_fd_ = -1, listen_fd_ = -1, client_fd_ = -1;
  std::string pty_path_;
  unsigned bound_port_ = 0;
  double wall_start_ = -1;
};

}  // namespace dt::serial
