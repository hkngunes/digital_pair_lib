// SPDX-License-Identifier: Apache-2.0
// Frame-level CAN link (protocol "can_frame"), plain C++ part.
//
// Proposed for library/common as dt/iface/can_frame.hpp (see
// library/common/PROPOSALS_can_usb.md, rules K1..K6). Until then it lives here in
// namespace dt::can, so any CAN controller model (TM4C123 C_CAN, STM32 bxCAN,
// MCP2515, FPGA IP) and the test system can share one bus.
//
//  K1  One bus transaction = one complete CAN frame on the wire (data or remote,
//      standard 11-bit or extended 29-bit identifier, DLC 0..15, max 8 data bytes;
//      CAN FD frames: K9).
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
//  K9  CAN FD (ISO 11898-1:2015) frames set `fdf`; they carry up to 64 data bytes
//      (DLC 9..15 = 12, 16, 20, 24, 32, 48, 64), never a remote frame, and with
//      `brs` the data phase (ESI .. CRC sequence) runs at `data_bit_time_s`.
//      Duration counts the FD fields, dynamic stuff bits up to the CRC field, the
//      stuff count and the fixed stuff bits of the CRC field; the CRC value itself
//      is computed over unstuffed bits (only its length matters for timing).
//      A classic CAN 2.0 controller that sees an FDF frame flags a form error.
//      Classic frames are unchanged by these fields (defaults false).
#pragma once

#include <array>
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

namespace dt::can {

using Ps = uint64_t;  // picoseconds

inline unsigned fd_dlc_to_bytes(uint8_t dlc) {
  static const uint8_t t[16] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64};
  return t[dlc & 0xF];
}
// Smallest DLC that holds n bytes (CAN FD).
inline uint8_t fd_bytes_to_dlc(unsigned n) {
  for (uint8_t d = 0; d < 16; ++d) if (fd_dlc_to_bytes(d) >= n) return d;
  return 15;
}

struct CanFrame {
  uint32_t id = 0;        // 11-bit (ide = false) or 29-bit (ide = true)
  bool ide = false;       // extended identifier
  bool rtr = false;       // remote frame (classic only)
  uint8_t dlc = 0;        // 0..15 (classic: 9..15 mean 8 data bytes)
  std::array<uint8_t, 64> data{};  // classic frames use data[0..7]
  double bit_time_s = 1e-6;  // transmitter's nominal bit time (K2)
  // CAN FD (K9)
  bool fdf = false;          // FD frame format
  bool brs = false;          // bit rate switch: data phase at data_bit_time_s
  bool esi = false;          // error state indicator of the transmitter (passive)
  double data_bit_time_s = 0;  // data phase bit time (0 = same as bit_time_s)

  unsigned data_bytes() const {
    if (fdf) return fd_dlc_to_bytes(dlc);
    return rtr ? 0u : (dlc > 8 ? 8u : dlc);
  }
  double data_phase_bit_time_s() const {
    return (fdf && brs && data_bit_time_s > 0) ? data_bit_time_s : bit_time_s;
  }
  bool operator==(const CanFrame& o) const {
    if (id != o.id || ide != o.ide || rtr != o.rtr || dlc != o.dlc) return false;
    if (fdf != o.fdf || (fdf && (brs != o.brs || esi != o.esi))) return false;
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

  // ---- CAN FD (K9) ------------------------------------------------------------------
  // Unstuffed bits SOF .. last data bit, split at the bit rate switch: `nominal`
  // = SOF .. BRS, `data` = ESI .. last data bit.
  void fd_bits(std::vector<uint8_t>& nominal, std::vector<uint8_t>& data_ph) const {
    auto put = [](std::vector<uint8_t>& b, uint32_t v, int n) { for (int i = n - 1; i >= 0; --i) b.push_back((v >> i) & 1u); };
    nominal.clear(); data_ph.clear();
    put(nominal, 0, 1);  // SOF
    if (!ide) {
      put(nominal, id & 0x7FF, 11); put(nominal, 0, 1); put(nominal, 0, 1);    // ID, RRS, IDE
    } else {
      put(nominal, (id >> 18) & 0x7FF, 11); put(nominal, 1, 1); put(nominal, 1, 1);  // base, SRR, IDE
      put(nominal, id & 0x3FFFF, 18); put(nominal, 0, 1);                        // ext ID, RRS
    }
    put(nominal, 1, 1); put(nominal, 0, 1); put(nominal, brs, 1);              // FDF, res, BRS
    put(data_ph, esi, 1); put(data_ph, dlc & 0xF, 4);
    for (unsigned i = 0; i < data_bytes(); ++i) put(data_ph, data[i], 8);
  }
  static unsigned count_stuff(const std::vector<uint8_t>& b, int& last, unsigned& run) {
    unsigned n = 0;
    for (uint8_t bit : b) {
      if (bit == last) ++run; else { run = 1; last = bit; }
      if (run == 5) { ++n; last = !bit; run = 1; }
    }
    return n;
  }
  // Stuffed bit counts SOF .. end of CRC sequence for an FD frame:
  // nominal phase (SOF .. BRS) and data phase (ESI .. CRC sequence).
  void fd_phase_bits(unsigned& nominal, unsigned& data_phase) const {
    std::vector<uint8_t> a, d;
    fd_bits(a, d);
    int last = -1; unsigned run = 0;
    const unsigned s1 = count_stuff(a, last, run);
    const unsigned s2 = count_stuff(d, last, run);
    const unsigned crc_len = data_bytes() > 16 ? 21u : 17u;
    // Stuff count field: 3 gray-coded bits + parity, plus fixed stuff bits in the
    // CRC field: one before the stuff count and one after every 4 bits.
    const unsigned fixed = 1u + (4u + crc_len + 3u) / 4u;
    nominal = static_cast<unsigned>(a.size()) + s1;
    data_phase = static_cast<unsigned>(d.size()) + s2 + 4u + crc_len + fixed;
  }
  // Time SOF .. end of the CRC sequence (classic: stuffed bits x bit time).
  double time_until_crc_s() const {
    if (!fdf) return stuffed_bits_until_crc() * bit_time_s;
    unsigned n = 0, d = 0;
    fd_phase_bits(n, d);
    return n * bit_time_s + d * data_phase_bit_time_s();
  }
  // Bits SOF .. end of CRC sequence, both phases counted (diagnostics, FrameOutcome.bits).
  unsigned bits_until_crc_any() const {
    if (!fdf) return stuffed_bits_until_crc();
    unsigned n = 0, d = 0;
    fd_phase_bits(n, d);
    return n + d;
  }

  std::string to_string() const {
    char buf[96];
    int n = std::snprintf(buf, sizeof buf, "%s%0*X%s%s [%u]", ide ? "x" : "", ide ? 8 : 3, id, rtr ? " R" : "",
                          fdf ? (brs ? " FD+BRS" : " FD") : "", dlc);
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
