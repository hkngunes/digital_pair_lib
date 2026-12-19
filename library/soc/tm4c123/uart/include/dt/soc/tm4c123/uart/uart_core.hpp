// SPDX-License-Identifier: Apache-2.0
// TM4C123GH6PM UART behaviour, plain C++ (no SystemC).
//
// Time is passed in by the caller in picoseconds (Ps). The core is event driven:
// after any call the owner asks next_deadline() and calls advance(t) at that time.
// Outputs go through callbacks (TX line, IRQ level, RTS, uDMA requests).
//
// Behaviour sources: uart_regs.hpp header comment and VERI_SAYFASI_NOTLARI.md.
// Assumptions are tagged [U-n] and listed in that file.
#pragma once

#include <cstdint>
#include <deque>
#include <functional>
#include <limits>
#include <string>

#include "dt/obs/hub.hpp"
#include "dt/serial/serial_frame.hpp"
#include "dt/soc/tm4c123/uart/uart_regs.hpp"

namespace dt::soc::tm4c123::uart {

using Ps = uint64_t;  // picoseconds
constexpr Ps kNever = std::numeric_limits<Ps>::max();
inline Ps to_ps(double s) { return s <= 0 ? 0 : static_cast<Ps>(s * 1e12 + 0.5); }
inline double to_s(Ps p) { return static_cast<double>(p) * 1e-12; }

struct Config {
  unsigned index = 0;             // UART number 0..7 (selects flow_control default)
  bool flow_control = false;      // CTS/RTS pins exist (UART1 only on TM4C123GH6PM)
  double sysclk_hz = 16e6;        // system clock until the clock port/hook says otherwise
  unsigned rx_timeout_bits = 32;  // receive time-out period in bit times [U-7]
  uint32_t pp = RESET_PP;         // UARTPP value (9-bit / smart card support)
};

// What the receiver sampled in one character (signal or frame level).
struct RxSample {
  bool start_ok = true;   // start bit still low at its middle (else a glitch: ignored)
  uint16_t data = 0;      // data bits, bit 0 first
  bool slot = false;      // parity / 9th-bit slot value (if the slot is sampled)
  bool stop = true;       // first stop bit level (only the first is checked) [U-4]
  bool all_zero = false;  // start, data, slot and stop all low -> break
};

class Core {
 public:
  explicit Core(const Config& cfg = Config{});

  // ---- Reset / clock -----------------------------------------------------------
  void reset(Ps now);
  void set_sysclk_hz(double hz, Ps now);
  double sysclk_hz() const { return sysclk_hz_; }
  void set_piosc_hz(double hz, Ps now);  // UARTCC = 0x5 source (16 MHz nominal)
  double uart_clk_hz() const;          // per UARTCC: system clock or PIOSC
  double bit_time_s() const;           // from the LATCHED divisor; 0 if not usable
  double baud() const { const double t = bit_time_s(); return t > 0 ? 1.0 / t : 0.0; }

  // ---- Bus side (offsets in the 4 KiB window) -------------------------------------
  bool has_register(uint32_t off) const;
  uint32_t read(uint32_t off, Ps now);   // with side effects (DR pops, etc.)
  uint32_t peek(uint32_t off) const;     // no side effects
  void write(uint32_t off, uint32_t value, Ps now);

  // ---- Line side ----------------------------------------------------------------
  // Frame level: a character from the wire, called when it ends (uart_frame U1).
  void receive_frame(const dt::serial::SerialFrame& f, Ps now);
  // Signal level: the wrapper sampled the RX pin itself.
  void receive_sampled(const RxSample& s, Ps now);
  // How this receiver samples a frame with its current settings.
  RxSample sample(const dt::serial::SerialFrame& f) const;
  bool rx_enabled() const;             // UARTEN && RXE
  bool slot_sampled() const;           // parity or 9-bit slot present in RX format
  unsigned word_bits() const { return 5 + ((lcrh_ & LCRH_WLEN_MASK) >> LCRH_WLEN_SHIFT); }
  void set_cts(bool asserted, Ps now); // asserted = U1CTS pin low

  // ---- Time ---------------------------------------------------------------------
  Ps next_deadline() const;
  void advance(Ps now);

  // ---- Outputs ------------------------------------------------------------------
  // TX line: character/break begins (a break's break_s is 0 here) and ends.
  std::function<void(const dt::serial::SerialFrame&, Ps start)> on_tx_start;
  std::function<void(const dt::serial::SerialFrame&, Ps end)> on_tx_frame;
  std::function<void(bool)> on_irq;                 // level, true = asserted
  std::function<void(bool)> on_rts;                 // true = asserted (pin low)
  std::function<void(bool rx_req, bool tx_req)> on_dma;
  // µDMA burst requests (2026-12-18, PROPOSALS_udma_hib P-2): RX FIFO at/above the IFLS RX
  // level, TX FIFO at/below the IFLS TX level (FIFOs off: one character / empty).
  std::function<void(bool rx_burst, bool tx_burst)> on_dma_burst;

  dt::obs::Publisher& publisher() { return pub_; }

  // ---- Introspection for tests / panel ---------------------------------------------
  unsigned tx_fifo_count() const { return static_cast<unsigned>(tx_fifo_.size()); }
  unsigned rx_fifo_count() const { return static_cast<unsigned>(rx_fifo_.size()); }
  bool tx_shifting() const { return tx_active_; }
  bool irq_level() const { return irq_; }
  bool rts_asserted() const { return rts_; }
  uint32_t raw_interrupts() const { return ris_; }
  const Config& config() const { return cfg_; }

 private:
  unsigned depth() const { return (lcrh_ & LCRH_FEN) ? kFifoDepth : 1; }
  unsigned tx_level() const;
  unsigned rx_level() const;
  bool enabled() const { return ctl_ & CTL_UARTEN; }
  dt::serial::SerialFrame build_tx_frame(uint8_t data) const;
  void try_start_tx(Ps now);
  void finish_tx(Ps end);
  void deliver_rx(const RxSample& s, Ps now);
  void push_rx(uint16_t entry, Ps now);
  void update_outputs(Ps now);
  void write_lcrh(uint32_t v, Ps now);
  void write_ctl(uint32_t v, Ps now);
  void emit(Ps t, const std::string& type, std::map<std::string, std::string> d,
            dt::obs::Level l = dt::obs::Level::Info);
  static std::string hex(uint32_t v, int digits = 2);

  Config cfg_;
  double sysclk_hz_;
  double piosc_hz_ = kPioscHz;
  // registers
  uint32_t rsr_ = 0, ilpr_ = 0, ibrd_ = 0, fbrd_ = 0, lcrh_ = 0, ctl_ = RESET_CTL, ifls_ = RESET_IFLS,
           im_ = 0, ris_ = 0, dmactl_ = 0, addr9_ = 0, amask9_ = RESET_9BITAMASK, cc_ = 0;
  uint32_t lat_ibrd_ = 0, lat_fbrd_ = 0;   // divisor latched by an LCRH write
  // FIFOs
  std::deque<uint8_t> tx_fifo_;
  std::deque<uint16_t> rx_fifo_;           // 12-bit entries: data | FE PE BE OE
  // transmitter
  bool tx_active_ = false;
  dt::serial::SerialFrame tx_frame_;
  Ps tx_end_ = 0;
  bool brk_active_ = false;
  Ps brk_start_ = 0;
  // receiver
  bool pending_oe_ = false;               // [U-5]
  Ps rt_deadline_ = kNever;
  bool addr_matched_ = false;             // 9-bit mode
  // pins / outputs
  bool cts_ = true;                        // CTS asserted (pin low) [U-10]
  bool irq_ = false, rts_ = false, dma_rx_ = false, dma_tx_ = false;
  bool dma_rxb_ = false, dma_txb_ = false;
  dt::obs::Publisher pub_;
};

}  // namespace dt::soc::tm4c123::uart
