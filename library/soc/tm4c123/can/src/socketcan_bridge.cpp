// SPDX-License-Identifier: Apache-2.0
#include "dt/can/socketcan_bridge.hpp"

#include <cerrno>
#include <cstring>

#if defined(__linux__)
#include <fcntl.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>
#define DT_HAVE_SOCKETCAN 1
#else
struct can_frame { uint32_t can_id; uint8_t can_dlc; uint8_t pad[3]; uint8_t data[8]; };
#endif

#include "dt/can/can_bus.hpp"
#include "dt/common/bus.hpp"

namespace dt::can {

using namespace sc_core;

#ifndef CAN_EFF_FLAG
#define CAN_EFF_FLAG 0x80000000U
#define CAN_RTR_FLAG 0x40000000U
#define CAN_ERR_FLAG 0x20000000U
#define CAN_SFF_MASK 0x000007FFU
#define CAN_EFF_MASK 0x1FFFFFFFU
#endif

bool SocketCanBridge::to_linux(const CanFrame& f, ::can_frame& out) {
  std::memset(&out, 0, sizeof out);
  if (f.fdf) return false;  // classic SocketCAN only: CAN FD frames are not forwarded [C-10]
  out.can_id = f.ide ? ((f.id & CAN_EFF_MASK) | CAN_EFF_FLAG) : (f.id & CAN_SFF_MASK);
  if (f.rtr) out.can_id |= CAN_RTR_FLAG;
  out.can_dlc = f.dlc > 8 ? 8 : f.dlc;  // classic SocketCAN carries 0..8 [C-10]
  for (unsigned i = 0; i < f.data_bytes(); ++i) out.data[i] = f.data[i];
  return true;
}

bool SocketCanBridge::from_linux(const ::can_frame& in, double bit_time_s, CanFrame& out) {
  if (in.can_id & CAN_ERR_FLAG) return false;  // error frames are not forwarded
  out = CanFrame{};
  out.ide = in.can_id & CAN_EFF_FLAG;
  out.rtr = in.can_id & CAN_RTR_FLAG;
  out.id = in.can_id & (out.ide ? CAN_EFF_MASK : CAN_SFF_MASK);
  out.dlc = in.can_dlc > 8 ? 8 : in.can_dlc;
  for (unsigned i = 0; i < out.data_bytes(); ++i) out.data[i] = in.data[i];
  out.bit_time_s = bit_time_s;
  return true;
}

SocketCanBridge::SocketCanBridge(sc_module_name name, const SocketCanParams& p)
    : sc_module(name), can_tx("can_tx"), can_rx("can_rx"), p_(p), pub_(basename()) {
  can_rx.register_b_transport(this, &SocketCanBridge::rx_b_transport);
  SC_THREAD(poll_thread);
}

SocketCanBridge::~SocketCanBridge() {
#ifdef DT_HAVE_SOCKETCAN
  if (fd_ >= 0) ::close(fd_);
#endif
}

void SocketCanBridge::end_of_elaboration() {
#ifdef DT_HAVE_SOCKETCAN
  fd_ = ::socket(PF_CAN, SOCK_RAW, CAN_RAW);
  if (fd_ >= 0) {
    struct ifreq ifr{};
    std::strncpy(ifr.ifr_name, p_.ifname.c_str(), IFNAMSIZ - 1);
    struct sockaddr_can addr{};
    if (::ioctl(fd_, SIOCGIFINDEX, &ifr) < 0) { ::close(fd_); fd_ = -1; }
    else {
      addr.can_family = AF_CAN;
      addr.can_ifindex = ifr.ifr_ifindex;
      if (::bind(fd_, reinterpret_cast<struct sockaddr*>(&addr), sizeof addr) < 0) { ::close(fd_); fd_ = -1; }
      else ::fcntl(fd_, F_SETFL, O_NONBLOCK);
    }
  }
  if (fd_ < 0)
    pub_.emit(0, "socket_error", {{"ifname", p_.ifname}, {"error", std::strerror(errno)}}, dt::obs::Level::Warn);
  else
    pub_.emit(0, "socket_open", {{"ifname", p_.ifname}});
#else
  pub_.emit(0, "socket_error", {{"ifname", p_.ifname}, {"error", "SocketCAN is Linux only"}}, dt::obs::Level::Warn);
#endif
}

void SocketCanBridge::send_link(CanFrameExtension& e) {
  if (can_tx.size() == 0) return;
  tlm::tlm_generic_payload gp;
  uint8_t dummy[8] = {};
  dt::common::make_access(gp, tlm::TLM_WRITE_COMMAND, 0, dummy, 8);
  gp.set_extension(&e);
  sc_time d = SC_ZERO_TIME;
  can_tx->b_transport(gp, d);
  gp.clear_extension(&e);
}

void SocketCanBridge::offer_head(Ps at) {
  if (queue_.empty()) { offered_ = false; return; }
  CanFrameExtension e;
  e.op = CanFrameExtension::Op::Offer;
  e.frame = queue_.front();
  e.at_ps = at;
  send_link(e);
  offered_ = true;
}

void SocketCanBridge::host_inject(const CanFrame& f) {
  CanFrame g = f;
  g.bit_time_s = 1.0 / p_.bitrate;  // host-side frames carry no bit time: use the configured rate
  queue_.push_back(g);
  ++n_from_host_;
  if (!offered_) offer_head(sc_now_ps());
}

void SocketCanBridge::rx_b_transport(tlm::tlm_generic_payload& gp, sc_time&) {
  auto* e = gp.get_extension<CanFrameExtension>();
  if (!e) { gp.set_response_status(tlm::TLM_GENERIC_ERROR_RESPONSE); return; }
  if (e->op == CanFrameExtension::Op::Query) {
    e->reply.ack = p_.ack;
  } else if (e->op == CanFrameExtension::Op::FrameEnd) {
    if (e->own) {
      offered_ = false;
      if (e->outcome.ok && !queue_.empty()) queue_.pop_front();
      offer_head(e->outcome.end);
    } else if (e->outcome.ok) {
      ++n_to_host_;
      if (on_host_write) on_host_write(e->frame);
#ifdef DT_HAVE_SOCKETCAN
      if (fd_ >= 0) {
        ::can_frame lf;
        if (to_linux(e->frame, lf) && ::write(fd_, &lf, sizeof lf) != static_cast<ssize_t>(sizeof lf))
          pub_.emit(sc_time_stamp().to_seconds(), "socket_write_error", {{"error", std::strerror(errno)}},
                    dt::obs::Level::Warn);
      }
#endif
    }
  }
  gp.set_response_status(tlm::TLM_OK_RESPONSE);
}

void SocketCanBridge::poll_thread() {
#ifdef DT_HAVE_SOCKETCAN
  if (fd_ < 0) return;  // no socket: nothing to poll (keeps the simulation able to end)
  while (true) {
    wait(sc_time(p_.poll_s, SC_SEC));
    ::can_frame lf;
    while (::read(fd_, &lf, sizeof lf) == static_cast<ssize_t>(sizeof lf)) {
      CanFrame f;
      if (from_linux(lf, 1.0 / p_.bitrate, f)) host_inject(f);
    }
  }
#endif
}

}  // namespace dt::can
