// SPDX-License-Identifier: Apache-2.0
// Transaction-level USB link (protocol "usb_txn"), plain C++ part.
// Proposed for library/common as dt/iface/usb_txn.hpp (PROPOSALS_can_usb.md, rules W1..W6).
//
//  W1  One call = one USB transaction as the host schedules it: a token (SETUP, OUT,
//      IN) to (address, endpoint) with its data packet, answered synchronously by the
//      addressed function with a handshake (ACK, NAK, STALL) or no answer (Timeout:
//      wrong address, not connected, PHY off). IN answers carry the data packet.
//  W2  Data toggles are explicit (data1 flag) in both directions; the device keeps
//      its own toggle state and ignores (but ACKs) a repeated OUT packet.
//  W3  Bus events are calls of their own: Reset (start / end), Sof (frame number),
//      Suspend, Resume. The device signals attach (D+ pull-up) and remote wake-up on
//      separate outputs.
//  W4  Speed: full speed (12 Mbit/s) only. Packet timing is the caller's business;
//      the host adds the bus time of each transaction.
//  W5  Low-level signalling (NRZI, bit stuffing, CRC5/16, SE0/J/K states, PID errors)
//      is not modelled; CRC errors can be injected as Timeout.
//  W6  One host, one device per link (no hubs).
#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace dt::usb {

enum class Pid : uint8_t { Setup, Out, In };
enum class Handshake : uint8_t { Ack, Nak, Stall, Timeout };
enum class BusEvent : uint8_t { ResetStart, ResetEnd, Sof, Suspend, Resume };

inline const char* handshake_name(Handshake h) {
  switch (h) { case Handshake::Ack: return "ACK"; case Handshake::Nak: return "NAK";
               case Handshake::Stall: return "STALL"; case Handshake::Timeout: return "timeout"; }
  return "?";
}

struct UsbTxn {
  Pid pid = Pid::In;
  uint8_t addr = 0;           // 0..127
  uint8_t ep = 0;             // 0..15
  bool data1 = false;         // SETUP/OUT: PID of the data packet; IN: PID of the answer
  std::vector<uint8_t> data;  // SETUP/OUT: payload; IN: answer payload (on ACK)
  Handshake result = Handshake::Timeout;

  double bus_time_s() const {  // rough full-speed time: token + data + handshake + gaps
    return (3 + 3 + data.size() + 1 + 6) * 8.0 / 12e6;
  }
};

// Standard SETUP packet (USB 2.0 chapter 9).
struct SetupPacket {
  uint8_t bmRequestType = 0, bRequest = 0;
  uint16_t wValue = 0, wIndex = 0, wLength = 0;
  std::vector<uint8_t> bytes() const {
    return {bmRequestType, bRequest, uint8_t(wValue), uint8_t(wValue >> 8), uint8_t(wIndex), uint8_t(wIndex >> 8),
            uint8_t(wLength), uint8_t(wLength >> 8)};
  }
  static SetupPacket from(const uint8_t* b) {
    SetupPacket s;
    s.bmRequestType = b[0]; s.bRequest = b[1];
    s.wValue = uint16_t(b[2] | b[3] << 8); s.wIndex = uint16_t(b[4] | b[5] << 8); s.wLength = uint16_t(b[6] | b[7] << 8);
    return s;
  }
  bool device_to_host() const { return bmRequestType & 0x80; }
};

}  // namespace dt::usb
