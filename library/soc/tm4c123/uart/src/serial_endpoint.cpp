// SPDX-License-Identifier: Apache-2.0
#include "dt/serial/serial_endpoint.hpp"

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>
#include <cmath>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <thread>

#include "dt/common/bus.hpp"

namespace dt::serial {

using namespace sc_core;
using dt::obs::Level;

namespace {
double wall_now_s() {
  using namespace std::chrono;
  return duration<double>(steady_clock::now().time_since_epoch()).count();
}
std::string hex2(unsigned v) {
  char b[8];
  std::snprintf(b, sizeof b, "0x%02X", v & 0xFFu);
  return b;
}
}  // namespace

SerialEndpoint::SerialEndpoint(sc_module_name name, const EndpointParams& p)
    : sc_module(name), tx_frame("tx_frame"), rx_frame("rx_frame"), vcp_txd("vcp_txd"), vcp_rxd("vcp_rxd"),
      p_(p), pub_(basename()) {
  if (p_.mode != "test" && p_.mode != "pty" && p_.mode != "tcp")
    SC_REPORT_ERROR(this->name(), ("mode must be test, pty or tcp, not '" + p_.mode + "'").c_str());
  if (p_.data_bits < 5 || p_.data_bits > 9) SC_REPORT_ERROR(this->name(), "data_bits must be 5..9");
  rx_frame.register_b_transport(this, &SerialEndpoint::rx_b_transport);
  SC_THREAD(tx_thread);
  SC_THREAD(host_thread);
  SC_THREAD(rx_net_thread);
  if (p_.mode != "test") open_host();
}

SerialEndpoint::~SerialEndpoint() { close_host(); }

double SerialEndpoint::line_baud() const {
  if (p_.baud > 0) return p_.baud;
  if (learned_bit_time_s_ > 0) return 1.0 / learned_bit_time_s_;
  return p_.default_baud;
}

LineFormat SerialEndpoint::rx_format(const SerialFrame& f) const {
  LineFormat fmt;
  fmt.bit_time_s = p_.baud > 0 ? 1.0 / p_.baud : f.bit_time_s;
  fmt.data_bits = p_.data_bits;
  fmt.parity = p_.parity.empty() ? 'N' : p_.parity[0];
  fmt.stop_bits = p_.stop_bits;
  return fmt;
}

SerialFrame SerialEndpoint::make_tx(uint8_t c) const {
  return make_frame(c, line_baud(), p_.data_bits, p_.parity.empty() ? 'N' : p_.parity[0], p_.stop_bits);
}

// ---- Test-system API -------------------------------------------------------------------
void SerialEndpoint::send(const std::string& bytes) {
  for (unsigned char c : bytes) txq_.push_back(make_tx(c));
  tx_kick_.notify(SC_ZERO_TIME);
}
void SerialEndpoint::send_bytes(const std::vector<uint8_t>& bytes) {
  for (uint8_t c : bytes) txq_.push_back(make_tx(c));
  tx_kick_.notify(SC_ZERO_TIME);
}
void SerialEndpoint::send_frame(const SerialFrame& f) {
  txq_.push_back(f);
  tx_kick_.notify(SC_ZERO_TIME);
}
void SerialEndpoint::send_break(double duration_s) { send_frame(make_break(duration_s, line_baud())); }

bool SerialEndpoint::wait_for(const std::string& pattern, const sc_time& timeout) {
  const sc_time end = sc_time_stamp() + timeout;
  while (rx_text_.find(pattern) == std::string::npos) {
    const sc_time now = sc_time_stamp();
    if (now >= end) return false;
    wait(end - now, rx_event_);
  }
  return true;
}

// ---- Board -> endpoint ------------------------------------------------------------------
void SerialEndpoint::rx_b_transport(tlm::tlm_generic_payload& gp, sc_time&) {
  auto* ext = gp.get_extension<SerialFrameExtension>();
  if (!ext) { gp.set_response_status(tlm::TLM_GENERIC_ERROR_RESPONSE); return; }
  const SerialFrame& f = ext->frame;
  gp.set_response_status(tlm::TLM_OK_RESPONSE);
  const double t = sc_time_stamp().to_seconds();
  if (f.is_break) {
    if (p_.log_bytes) pub_.emit(t, "vcp_break_rx", {{"duration_s", std::to_string(f.break_s)}}, Level::Info);
    ++rx_errors_;
    rx_event_.notify(SC_ZERO_TIME);
    return;
  }
  if (p_.baud <= 0 && f.bit_time_s > 0) {
    if (learned_bit_time_s_ == 0 || std::abs(learned_bit_time_s_ - f.bit_time_s) / f.bit_time_s > 1e-6) {
      learned_bit_time_s_ = f.bit_time_s;
      pub_.emit(t, "vcp_baud", {{"baud", std::to_string(1.0 / f.bit_time_s)}}, Level::Info);
    }
  }
  handle_rx(sample_frame(f, rx_format(f)), t);
}

void SerialEndpoint::handle_rx(const Received& r, double t) {
  if (!r.start_ok) return;
  const bool err = r.framing_error || r.parity_error || r.is_break;
  const uint8_t c = static_cast<uint8_t>(r.data);
  if (err) {
    ++rx_errors_;
    pub_.emit(t, r.is_break ? "vcp_break_rx" : "vcp_rx_error", {{"value", hex2(c)}, {"fe", r.framing_error ? "1" : "0"},
                                  {"pe", r.parity_error ? "1" : "0"}}, Level::Warn);
    if (r.is_break) { rx_event_.notify(SC_ZERO_TIME); return; }
  } else {
    rx_text_.push_back(static_cast<char>(c));
    if (p_.log_bytes)
      pub_.emit(t, "vcp_rx", {{"value", hex2(c)}, {"char", (c >= 32 && c < 127) ? std::string(1, char(c)) : ""}},
                Level::Info);
  }
  // A PC terminal shows what arrives, errors included (the ICDI forwards the byte).
  host_write(c);
  if (on_byte) on_byte(c, err);
  rx_event_.notify(SC_ZERO_TIME);
}

void SerialEndpoint::start_of_simulation() {
  if (vcp_txd.size() > 0) {
    txd_id_ = vcp_txd->register_driver(std::string(name()) + ".txd");
    vcp_txd->drive(txd_id_, dt::common::Drive::High);  // idle
  }
  if (vcp_rxd.size() > 0) {
    rxd_pull_id_ = vcp_rxd->register_driver(std::string(name()) + ".rxd_pullup");
    vcp_rxd->drive(rxd_pull_id_, dt::common::Drive::PullUp);  // [V-1]
  }
}

void SerialEndpoint::rx_net_thread() {
  if (vcp_rxd.size() == 0) return;
  wait(SC_ZERO_TIME);
  while (true) {
    if (vcp_rxd->level()) { wait(vcp_rxd->value_changed_event()); continue; }  // wait for a falling edge
    // Line low: start bit. Sample mid-bit with this endpoint's format.
    LineFormat fmt = rx_format(SerialFrame{});
    if (fmt.bit_time_s <= 0) fmt.bit_time_s = 1.0 / p_.default_baud;
    const double bt = fmt.bit_time_s;
    Received r;
    wait(sc_time(0.5 * bt, SC_SEC));
    r.start_ok = !vcp_rxd->level();
    if (r.start_ok) {
      bool any_one = false;
      for (unsigned i = 0; i < fmt.data_bits; ++i) {
        wait(sc_time(bt, SC_SEC));
        if (vcp_rxd->level()) { r.data |= static_cast<uint16_t>(1u << i); any_one = true; }
      }
      bool slot = false;
      if (fmt.parity != 'N') { wait(sc_time(bt, SC_SEC)); slot = vcp_rxd->level(); any_one |= slot; }
      wait(sc_time(bt, SC_SEC));
      const bool stop = vcp_rxd->level();
      any_one |= stop;
      r.is_break = !any_one;
      r.framing_error = !stop;
      if (fmt.parity != 'N' && !r.is_break) r.parity_error = slot != parity_for(r.data, fmt.data_bits, fmt.parity);
    }
    handle_rx(r, sc_time_stamp().to_seconds());
    while (!vcp_rxd->level()) wait(vcp_rxd->value_changed_event());  // back to idle
  }
}

// ---- Endpoint -> board ------------------------------------------------------------------
void SerialEndpoint::tx_thread() {
  while (true) {
    if (txq_.empty()) { wait(tx_kick_); continue; }
    SerialFrame f = txq_.front();
    txq_.pop_front();
    tx_busy_ = true;
    if (vcp_txd.size() > 0) {  // signal level: drive each bit
      if (f.is_break) {
        vcp_txd->drive(txd_id_, dt::common::Drive::Low);
        wait(sc_time(f.break_s, SC_SEC));
      } else {
        for (unsigned k = 0; k < f.bit_count(); ++k) {
          vcp_txd->drive(txd_id_, f.level_at((k + 0.5) * f.bit_time_s) ? dt::common::Drive::High : dt::common::Drive::Low);
          wait(sc_time(f.bit_time_s, SC_SEC));
        }
      }
      vcp_txd->drive(txd_id_, dt::common::Drive::High);
    } else {
      wait(sc_time(f.duration_s(), SC_SEC));  // uart_frame U1: deliver when the frame ends
    }
    if (tx_frame.size() > 0) {
      uint8_t data[2] = {static_cast<uint8_t>(f.data), static_cast<uint8_t>(f.data >> 8)};
      tlm::tlm_generic_payload gp;
      dt::common::make_access(gp, tlm::TLM_WRITE_COMMAND, 0, data, 2);
      SerialFrameExtension ext;
      ext.frame = f;
      gp.set_extension(&ext);
      sc_time d = SC_ZERO_TIME;
      tx_frame->b_transport(gp, d);
      gp.clear_extension(&ext);
    }
    if (p_.log_bytes)
      pub_.emit(sc_time_stamp().to_seconds(), f.is_break ? "vcp_break_tx" : "vcp_tx", {{"value", hex2(f.data)}},
                Level::Info);
    if (p_.char_gap_s > 0) wait(sc_time(p_.char_gap_s, SC_SEC));
    tx_busy_ = false;
  }
}

// ---- Host bridge ------------------------------------------------------------------------
void SerialEndpoint::open_host() {
  if (mode_pty()) {
    master_fd_ = posix_openpt(O_RDWR | O_NOCTTY);
    if (master_fd_ < 0 || grantpt(master_fd_) != 0 || unlockpt(master_fd_) != 0) {
      SC_REPORT_ERROR(name(), ("pty: " + std::string(std::strerror(errno))).c_str());
      return;
    }
    termios tio{};
    if (tcgetattr(master_fd_, &tio) == 0) { cfmakeraw(&tio); tcsetattr(master_fd_, TCSANOW, &tio); }
    fcntl(master_fd_, F_SETFL, fcntl(master_fd_, F_GETFL) | O_NONBLOCK);
    pty_path_ = ptsname(master_fd_);
    if (!p_.pty_link.empty()) {
      unlink(p_.pty_link.c_str());
      if (symlink(pty_path_.c_str(), p_.pty_link.c_str()) != 0)
        SC_REPORT_WARNING(name(), ("pty_link: " + std::string(std::strerror(errno))).c_str());
    }
    std::fprintf(stderr, "[%s] UART pseudo-terminal: %s%s%s\n", name(), pty_path_.c_str(),
                 p_.pty_link.empty() ? "" : " -> ", p_.pty_link.c_str());
    pub_.emit(0.0, "host_ready", {{"pty", pty_path_}, {"link", p_.pty_link}}, Level::Info);
  } else if (mode_tcp()) {
    listen_fd_ = socket(AF_INET, SOCK_STREAM, 0);
    int one = 1;
    setsockopt(listen_fd_, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
    sockaddr_in a{};
    a.sin_family = AF_INET;
    a.sin_port = htons(static_cast<uint16_t>(p_.tcp_port));
    if (inet_pton(AF_INET, p_.tcp_host.c_str(), &a.sin_addr) != 1 ||
        bind(listen_fd_, reinterpret_cast<sockaddr*>(&a), sizeof a) != 0 || listen(listen_fd_, 1) != 0) {
      SC_REPORT_ERROR(name(), ("tcp: " + std::string(std::strerror(errno))).c_str());
      return;
    }
    socklen_t len = sizeof a;
    getsockname(listen_fd_, reinterpret_cast<sockaddr*>(&a), &len);
    bound_port_ = ntohs(a.sin_port);
    fcntl(listen_fd_, F_SETFL, fcntl(listen_fd_, F_GETFL) | O_NONBLOCK);
    std::fprintf(stderr, "[%s] UART TCP bridge listening on %s:%u\n", name(), p_.tcp_host.c_str(), bound_port_);
    pub_.emit(0.0, "host_ready", {{"tcp", p_.tcp_host + ":" + std::to_string(bound_port_)}}, Level::Info);
  }
}

void SerialEndpoint::close_host() {
  if (client_fd_ >= 0) close(client_fd_);
  if (listen_fd_ >= 0) close(listen_fd_);
  if (master_fd_ >= 0) close(master_fd_);
  if (!p_.pty_link.empty() && !pty_path_.empty()) unlink(p_.pty_link.c_str());
  client_fd_ = listen_fd_ = master_fd_ = -1;
}

void SerialEndpoint::host_write(uint8_t c) {
  const int fd = mode_pty() ? master_fd_ : client_fd_;
  if (fd < 0) return;
  if (::write(fd, &c, 1) != 1 && errno != EAGAIN && errno != EIO) {
    if (mode_tcp()) {
      close(client_fd_);
      client_fd_ = -1;
      pub_.emit(sc_time_stamp().to_seconds(), "host_disconnected", {}, Level::Info);
    }
  }
}

void SerialEndpoint::host_thread() {
  if (p_.mode == "test") return;
  while (true) {
    wait(sc_time(p_.poll_interval_s, SC_SEC));
    if (p_.realtime) {  // keep simulation time <= wall-clock time
      if (wall_start_ < 0) wall_start_ = wall_now_s() - sc_time_stamp().to_seconds();
      const double ahead = sc_time_stamp().to_seconds() - (wall_now_s() - wall_start_);
      if (ahead > 0) std::this_thread::sleep_for(std::chrono::duration<double>(ahead));
    }
    if (mode_tcp() && client_fd_ < 0 && listen_fd_ >= 0) {
      const int fd = accept(listen_fd_, nullptr, nullptr);
      if (fd >= 0) {
        fcntl(fd, F_SETFL, fcntl(fd, F_GETFL) | O_NONBLOCK);
        client_fd_ = fd;
        pub_.emit(sc_time_stamp().to_seconds(), "host_connected", {}, Level::Info);
      }
    }
    const int fd = mode_pty() ? master_fd_ : client_fd_;
    if (fd < 0) continue;
    uint8_t buf[256];
    const ssize_t n = ::read(fd, buf, sizeof buf);
    if (n > 0) {
      for (ssize_t i = 0; i < n; ++i) txq_.push_back(make_tx(buf[i]));
      tx_kick_.notify(SC_ZERO_TIME);
    } else if (n == 0 && mode_tcp()) {  // peer closed
      close(client_fd_);
      client_fd_ = -1;
      pub_.emit(sc_time_stamp().to_seconds(), "host_disconnected", {}, Level::Info);
    }
  }
}

}  // namespace dt::serial
