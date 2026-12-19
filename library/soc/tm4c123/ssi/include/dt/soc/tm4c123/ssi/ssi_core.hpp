// SPDX-License-Identifier: Apache-2.0
// TM4C123GH6PM SSI behaviour, plain C++ (no SystemC).
//
// Time is passed in by the caller in picoseconds (Ps). Master transfers are
// "word asynchronous": when the core starts a word it calls on_word_start(w) and
// the owner calls complete_word(w.seq, miso, w.end) when the simulation reaches
// w.end (the owner shifts pins or calls the SPI link in between). Timers (receive
// time-out, gap between frames) work like the UART core: ask next_deadline(),
// call advance(t) at that time.
//
// Assumptions are tagged [S-n] and listed in VERI_SAYFASI_NOTLARI.md.
#pragma once

#include <cstdint>
#include <deque>
#include <functional>
#include <limits>
#include <map>
#include <string>

#include "dt/obs/hub.hpp"
#include "dt/soc/tm4c123/ssi/ssi_regs.hpp"

namespace dt::soc::tm4c123::ssi {

using Ps = uint64_t;  // picoseconds
constexpr Ps kNever = std::numeric_limits<Ps>::max();
inline Ps to_ps(double s) { return s <= 0 ? 0 : static_cast<Ps>(s * 1e12 + 0.5); }
inline double to_s(Ps p) { return static_cast<double>(p) * 1e-12; }

enum class Format : uint8_t { Freescale = 0, Ti = 1, Microwire = 2, Reserved = 3 };
const char* format_name(Format f);

struct Config {
  unsigned index = 0;               // SSI0..SSI3
  double sysclk_hz = 16e6;          // until the clock port/hook says otherwise
  unsigned rx_timeout_clocks = 32;  // receive time-out in SSIClk periods [S-6]
  unsigned frame_gap_clocks = 1;    // idle SSIClk periods while Fss is high between frames [S-8]
};

// One word on the wire as the master starts it.
struct Word {
  uint32_t seq = 0;          // pass back to complete_word()
  uint16_t tx = 0;           // TX FIFO entry (Microwire: low 8 bits = command)
  unsigned data_bits = 8;    // DSS + 1 (Microwire: reply bits)
  unsigned wire_bits = 8;    // clocks carrying data (Microwire: 8 + 1 + data_bits)
  Format format = Format::Freescale;
  uint8_t mode = 0;          // (SPO << 1) | SPH
  bool cs_begin = true;      // Fss goes active at start (Freescale/Microwire); TI: always
  bool loopback = false;     // LBM: pins and link are not used, RX = TX
  double sclk_hz = 0;
  Ps start = 0, end = 0;     // end = last clock edge of the word
};

class Core {
 public:
  explicit Core(const Config& cfg = Config{});

  // ---- Reset / clock ------------------------------------------------------------
  void reset(Ps now);
  void set_sysclk_hz(double hz, Ps now);
  void set_piosc_hz(double hz, Ps now);
  double sysclk_hz() const { return sysclk_hz_; }
  double ssi_clk_hz() const;          // per SSICC: system clock or PIOSC
  unsigned cpsdvsr() const { return cpsr_ & 0xFE; }
  unsigned scr() const { return (cr0_ & CR0_SCR_MASK) >> CR0_SCR_SHIFT; }
  double bit_rate_hz() const;         // SSIClk / (CPSDVSR * (1 + SCR)); 0 if CPSDVSR < 2

  // ---- Bus side (offsets in the 4 KiB window) -------------------------------------
  bool has_register(uint32_t off) const;
  uint32_t read(uint32_t off, Ps now);   // side effects (DR pops)
  uint32_t peek(uint32_t off) const;     // no side effects
  void write(uint32_t off, uint32_t value, Ps now);

  // ---- Configuration view --------------------------------------------------------
  bool enabled() const { return cr1_ & CR1_SSE; }
  bool master() const { return !(cr1_ & CR1_MS); }
  bool loopback() const { return cr1_ & CR1_LBM; }
  bool slave_output_enabled() const { return !(cr1_ & CR1_SOD); }
  unsigned data_bits() const;
  Format format() const { return static_cast<Format>((cr0_ & CR0_FRF_MASK) >> CR0_FRF_SHIFT); }
  uint8_t mode() const { return static_cast<uint8_t>(((cr0_ & CR0_SPO) ? 2 : 0) | ((cr0_ & CR0_SPH) ? 1 : 0)); }

  // ---- Master ----------------------------------------------------------------------
  bool word_active() const { return active_; }
  // Fss stays low after the current word (Freescale SPH=1 with more data queued).
  bool continues_after_current() const;
  void complete_word(uint32_t seq, uint16_t miso, Ps end);

  // ---- Slave (MS=1) ----------------------------------------------------------------
  uint16_t slave_next_tx(Ps now);                 // word starts: value to shift out
  void slave_word_done(uint16_t mosi, Ps now);    // word received
  void slave_frame_active(bool active, Ps now);   // Fss asserted (BSY)
  void check_slave_clock(double sclk_hz, Ps now); // external clock vs SysClk/12

  // ---- Time --------------------------------------------------------------------------
  Ps next_deadline() const;
  void advance(Ps now);

  // ---- Outputs -----------------------------------------------------------------------
  std::function<void(const Word&)> on_word_start;
  std::function<void(bool)> on_irq;                 // level, true = asserted
  std::function<void(bool rx_req, bool tx_req)> on_dma;
  // µDMA burst requests (2026-12-18, PROPOSALS_udma_hib P-2): RX FIFO half full (>= 4),
  // TX FIFO half empty (<= 4 entries).
  std::function<void(bool rx_burst, bool tx_burst)> on_dma_burst;

  dt::obs::Publisher& publisher() { return pub_; }

  // ---- Introspection -------------------------------------------------------------------
  unsigned tx_fifo_count() const { return static_cast<unsigned>(tx_fifo_.size()); }
  unsigned rx_fifo_count() const { return static_cast<unsigned>(rx_fifo_.size()); }
  bool irq_level() const { return irq_; }
  uint32_t raw_interrupts() const { return ris_; }
  const Config& config() const { return cfg_; }

 private:
  uint16_t mask() const { return static_cast<uint16_t>((1u << data_bits()) - 1u); }
  void try_start(Ps now);
  void push_rx(uint16_t v, Ps now);
  void update_outputs(Ps now);
  void write_cr0(uint32_t v, Ps now);
  void write_cr1(uint32_t v, Ps now);
  void report_config(Ps now);
  void emit(Ps t, const std::string& type, std::map<std::string, std::string> d,
            dt::obs::Level l = dt::obs::Level::Info) const;
  static std::string hex(uint32_t v, int digits = 4);

  Config cfg_;
  double sysclk_hz_;
  double piosc_hz_ = kPioscHz;
  uint32_t cr0_ = 0, cr1_ = 0, cpsr_ = 0, im_ = 0, ris_ = RESET_RIS, dmactl_ = 0, cc_ = 0;
  std::deque<uint16_t> tx_fifo_, rx_fifo_;
  // master
  bool active_ = false;
  bool cs_low_ = false;        // Fss currently asserted by the master
  uint16_t cur_tx_ = 0;
  uint32_t seq_ = 0;
  Ps next_start_ = 0;          // earliest start of the next word (frame gap)
  bool warned_prescale_ = false;
  // slave
  bool slave_frame_ = false;
  // receive time-out
  Ps rt_deadline_ = kNever;
  // outputs
  bool irq_ = false, dma_rx_ = false, dma_tx_ = false, dma_rxb_ = false, dma_txb_ = false;
  dt::obs::Publisher pub_;
};

}  // namespace dt::soc::tm4c123::ssi
