// SPDX-License-Identifier: Apache-2.0
// Frame-level asynchronous serial line ("uart_frame" protocol).
//
// STATUS: local definition, proposed for library/common as dt/iface/serial_frame.hpp
// (see library/common/PROPOSALS_uart.md). Kept in namespace dt::serial so that a
// later common version can coexist without an ODR clash.
//
// Why frame level: toggling a signal at every bit is slow; a UART link at frame
// level costs one TLM call per character and still keeps bit-exact timing,
// because the frame carries the sender's bit period and the receiver samples a
// reconstructed waveform (so baud mismatch, wrong word length, parity or stop
// bit errors and breaks all behave like on a real wire).
//
// Convention (uart_frame):
//  U1  One b_transport call == one character (or one break) on the line, called by
//      the transmitter at the SystemC time the LAST stop bit ends (or the break ends).
//      delay must be zero on entry; the receiver does not add delay.
//  U2  The payload carries SerialFrameExtension (serial_frame_tlm.hpp, mandatory). data_ptr holds the
//      character bits little-endian in 2 bytes (for loggers); command = TLM_WRITE.
//  U3  Lines are point to point: TX socket of one side -> RX socket of the other.
//      For a wire with several listeners use a fan-out component.
//  U4  The receiver alone decides what it sees (its own baud, format); the sender
//      describes exactly what it put on the wire.
#pragma once

#include <cstdint>

namespace dt::serial {

struct SerialFrame {
  uint16_t data = 0;          // data bits, bit 0 sent first (LSB first, as on a UART)
  uint8_t data_bits = 8;      // 5..9
  bool has_parity = false;    // a parity / 9th bit slot follows the data bits
  bool parity_bit = false;    // the level actually sent in that slot
  uint8_t stop_bits = 1;      // 1 or 2
  bool stop_ok = true;        // false: sender drove the stop bit(s) low (error injection)
  bool is_break = false;      // line held low for break_s (start/data/... ignored)
  double break_s = 0.0;       // duration of the low level for a break
  double bit_time_s = 0.0;    // sender's bit period (1 / baud)

  unsigned bit_count() const { return 1u + data_bits + (has_parity ? 1u : 0u) + stop_bits; }
  double duration_s() const { return is_break ? break_s : bit_count() * bit_time_s; }

  // Line level at time t (seconds) after the falling edge of the start bit.
  // After the frame the line idles high.
  bool level_at(double t) const {
    if (t < 0) return true;
    if (is_break) return t >= break_s;
    const long k = static_cast<long>(t / bit_time_s);
    if (k == 0) return false;                                        // start bit
    if (k <= static_cast<long>(data_bits)) return (data >> (k - 1)) & 1u;
    long i = k - 1 - data_bits;
    if (has_parity) { if (i == 0) return parity_bit; --i; }
    if (i < static_cast<long>(stop_bits)) return stop_ok;            // stop bits
    return true;                                                     // idle
  }
};

// Parity helpers. mode: 'N' none, 'E' even, 'O' odd, 'M' mark (1), 'S' space (0).
inline bool parity_for(uint16_t data, unsigned bits, char mode) {
  unsigned ones = 0;
  for (unsigned i = 0; i < bits; ++i) ones += (data >> i) & 1u;
  switch (mode) {
    case 'E': return ones & 1u;          // total number of ones (data+parity) even
    case 'O': return !(ones & 1u);
    case 'M': return true;
    case 'S': return false;
    default: return false;
  }
}

inline SerialFrame make_frame(uint16_t data, double baud, unsigned data_bits = 8, char parity = 'N',
                              unsigned stop_bits = 1) {
  SerialFrame f;
  f.data_bits = static_cast<uint8_t>(data_bits);
  f.data = static_cast<uint16_t>(data & ((1u << data_bits) - 1));
  f.has_parity = parity != 'N';
  f.parity_bit = parity_for(f.data, data_bits, parity);
  f.stop_bits = static_cast<uint8_t>(stop_bits);
  f.bit_time_s = 1.0 / baud;
  return f;
}

inline SerialFrame make_break(double duration_s, double baud) {
  SerialFrame f;
  f.is_break = true;
  f.break_s = duration_s;
  f.bit_time_s = 1.0 / baud;
  return f;
}

// Generic receiver: sample a frame mid-bit with the receiver's own format.
struct LineFormat {
  double bit_time_s = 1.0 / 115200;
  unsigned data_bits = 8;
  char parity = 'N';       // N E O M S
  unsigned stop_bits = 1;  // receivers check only the first stop bit
};
struct Received {
  bool start_ok = true;    // false: glitch, no character
  uint16_t data = 0;
  bool framing_error = false, parity_error = false, is_break = false;
};
inline Received sample_frame(const SerialFrame& f, const LineFormat& fmt) {
  Received r;
  const double t = fmt.bit_time_s;
  r.start_ok = !f.level_at(0.5 * t);
  if (!r.start_ok) return r;
  bool any_one = false;
  for (unsigned i = 0; i < fmt.data_bits; ++i)
    if (f.level_at((1.5 + i) * t)) { r.data |= static_cast<uint16_t>(1u << i); any_one = true; }
  unsigned k = 1 + fmt.data_bits;
  bool slot = false;
  if (fmt.parity != 'N') { slot = f.level_at((k + 0.5) * t); any_one |= slot; ++k; }
  const bool stop = f.level_at((k + 0.5) * t);
  any_one |= stop;
  r.is_break = !any_one;
  r.framing_error = !stop;
  if (fmt.parity != 'N' && !r.is_break) r.parity_error = slot != parity_for(r.data, fmt.data_bits, fmt.parity);
  return r;
}

}  // namespace dt::serial
