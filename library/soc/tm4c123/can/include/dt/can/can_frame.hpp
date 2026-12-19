// SPDX-License-Identifier: Apache-2.0
// Frame-level CAN link (protocol "can_frame"), plain C++ part.
//
// Proposed for library/common as dt/iface/can_frame.hpp (see
// library/common/PROPOSALS_can_usb.md, rules K1..K6). Until then it lives here in
// namespace dt::can, so any CAN controller model (TM4C123 C_CAN, STM32 bxCAN,
// MCP2515, FPGA IP) and the test system can share one bus.
//
//  K1  One bus transaction = one complete CAN frame on the wire (data or remote,
//      standard 11-bit or extended 29-bit identifier, DLC 0..15, max 8 data bytes).
//  K2  The frame carries the transmitter's nominal bit time; the bus computes the
//      frame duration from the exact bit-stuffed length (CRC-15 included), so bus
//      load and latency match real hardware.
//  K3  Arbitration is decided at start of frame between all frames offered at or
//      before that moment, bit by bit as on the wire (identifier, SRR/RTR, IDE).
//  K4  Every attached node answers at the ACK slot (NodeReply): ACK, no ACK
//      (silent / not ready) or error flag (active or passive). The transmitter sees
//      the combined result (FrameOutcome): ok, ACK error or a destroyed frame.
//  K5  Error confinement (TEC/REC, error passive, bus-off) is the node's job; the
//      bus only reports what happened.
//  K6  The bus is ideal (no propagation delay). Bit-level effects inside a frame
//      (hard sync, stuff error positions) are not modelled; a receiver whose bit
//      rate differs from the transmitter's by more than its tolerance flags an
//      error instead.
#pragma once

#include <array>
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

namespace dt::can {

using Ps = uint64_t;  // picoseconds

struct CanFrame {
  uint32_t id = 0;        // 11-bit (ide = false) or 29-bit (ide = true)
  bool ide = false;       // extended identifier
  bool rtr = false;       // remote frame
  uint8_t dlc = 0;        // 0..15 (9..15 mean 8 data bytes)
  std::array<uint8_t, 8> data{};
  double bit_time_s = 1e-6;  // transmitter's nominal bit time (K2)

  unsigned data_bytes() const { return rtr ? 0u : (dlc > 8 ? 8u : dlc); }
  bool operator==(const CanFrame& o) const {
    if (id != o.id || ide != o.ide || rtr != o.rtr || dlc != o.dlc) return false;
    for (unsigned i = 0; i < data_bytes(); ++i) if (data[i] != o.data[i]) return false;
    return true;
  }
  bool operator!=(const CanFrame& o) const { return !(*this == o); }

  // Arbitration field as transmitted, MSB first, left aligned in 32 bits:
  // base ID(11) | SRR or RTR | IDE | ext ID(18) | RTR(ext). Lower value wins (K3).
  uint32_t arbitration_key() const {
    if (!ide) return ((id & 0x7FFu) << 21) | (uint32_t(rtr) << 20);
    const uint32_t base = (id >> 18) & 0x7FFu, ext = id & 0x3FFFFu;
    return (base << 21) | (1u << 20) | (1u << 19) | (ext << 1) | uint32_t(rtr);
  }

  // Unstuffed bit stream SOF .. end of CRC sequence (0 = dominant).
  std::vector<uint8_t> bits_until_crc() const {
    std::vector<uint8_t> b;
    auto put = [&b](uint32_t v, int n) { for (int i = n - 1; i >= 0; --i) b.push_back((v >> i) & 1u); };
    put(0, 1);  // SOF
    if (!ide) {
      put(id & 0x7FF, 11); put(rtr, 1); put(0, 1); put(0, 1);         // ID, RTR, IDE, r0
    } else {
      put((id >> 18) & 0x7FF, 11); put(1, 1); put(1, 1);               // base ID, SRR, IDE
      put(id & 0x3FFFF, 18); put(rtr, 1); put(0, 1); put(0, 1);        // ext ID, RTR, r1, r0
    }
    put(dlc & 0xF, 4);
    for (unsigned i = 0; i < data_bytes(); ++i) put(data[i], 8);
    put(crc15(b), 15);
    return b;
  }
  static uint16_t crc15(const std::vector<uint8_t>& bits) {
    uint16_t crc = 0;
    for (uint8_t bit : bits) {
      const bool nxt = bit ^ ((crc >> 14) & 1u);
      crc = static_cast<uint16_t>((crc << 1) & 0x7FFF);
      if (nxt) crc ^= 0x4599;
    }
    return crc;
  }
  // Number of stuff bits inserted between SOF and the end of the CRC sequence.
  unsigned stuff_bits() const {
    const auto b = bits_until_crc();
    unsigned run = 0, n = 0; int last = -1;
    for (uint8_t bit : b) {
      if (bit == last) ++run; else { run = 1; last = bit; }
      if (run == 5) { ++n; last = !bit; run = 1; }  // stuff bit starts a new run
    }
    return n;
  }
  unsigned stuffed_bits_until_crc() const { return static_cast<unsigned>(bits_until_crc().size()) + stuff_bits(); }
  // Bits from SOF to the end of intermission for an error-free frame:
  // ... CRC delimiter, ACK slot, ACK delimiter, 7 EOF, 3 IFS.
  unsigned bits_ok() const { return stuffed_bits_until_crc() + 13; }

  std::string to_string() const {
    char buf[96];
    int n = std::snprintf(buf, sizeof buf, "%s%0*X%s [%u]", ide ? "x" : "", ide ? 8 : 3, id, rtr ? " R" : "", dlc);
    std::string s(buf, static_cast<size_t>(n));
    for (unsigned i = 0; i < data_bytes(); ++i) { std::snprintf(buf, sizeof buf, " %02X", data[i]); s += buf; }
    return s;
  }
};

// LEC codes (same numbering as Bosch C_CAN / TM4C CANSTS.LEC).
enum class FrameError : uint8_t { None = 0, Stuff = 1, Form = 2, Ack = 3, Bit1 = 4, Bit0 = 5, Crc = 6 };
inline const char* error_name(FrameError e) {
  switch (e) {
    case FrameError::None: return "none"; case FrameError::Stuff: return "stuff";
    case FrameError::Form: return "form"; case FrameError::Ack: return "ack";
    case FrameError::Bit1: return "bit1"; case FrameError::Bit0: return "bit0";
    case FrameError::Crc: return "crc";
  }
  return "?";
}

// What a receiving node does at the ACK slot (K4). All false = not on the bus.
struct NodeReply {
  bool ack = false;           // drives a dominant ACK
  bool error = false;         // detected an error in this frame and sends an error flag
  bool error_active = false;  // that flag is dominant (node error active) -> destroys the frame
  FrameError err = FrameError::None;
};

struct FrameOutcome {
  bool ok = false;                       // frame valid for everybody
  bool acked = false;                    // at least one dominant ACK
  FrameError tx_error = FrameError::None;  // what the transmitter detected
  FrameError rx_error = FrameError::None;  // what the other receivers detected
  int tx_node = -1;
  Ps start = 0, end = 0;                 // SOF .. end of intermission
  unsigned bits = 0;                     // duration in transmitter bit times
};

}  // namespace dt::can
