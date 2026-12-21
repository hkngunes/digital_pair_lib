// SPDX-License-Identifier: Apache-2.0
// F2838x MCAN-A controller (Bosch M_CAN, CAN FD) with the TI MCANSS wrapper,
// plain C++ (no SystemC).
//
// Message RAM (4352 words) configured by SIDFC/XIDFC/RXF0C/RXF1C/RXBC/TXBC/TXEFC:
// standard and extended ID filter lists (range, dual, classic, priority, store to
// FIFO 0/1 or a dedicated Rx buffer, reject), global filter for non-matching and
// remote frames, Rx FIFOs (blocking or overwrite, watermark, acknowledge index),
// dedicated Rx buffers with NDAT flags, dedicated Tx buffers plus Tx FIFO or Tx
// queue (TXBAR/TXBRP/TXBTO/TXBCR/TXBCF), Tx event FIFO, CAN FD frames with bit rate
// switching (NBTP/DBTP), ESI, error confinement (ECR/PSR, error passive, bus-off),
// bus monitoring, internal and external loopback, timestamp counter, IR/IE/ILS/ILE
// with two interrupt lines and the MCANSS end-of-interrupt (EOI) pulse logic.
//
// Register and message RAM access by BYTE offset, size 1, 2 or 4 (BytePeripheral).
// Time in picoseconds; next_deadline()/advance() like the other cores. CAN link:
// dt::can K1..K9 (can_frame.hpp). Assumptions: [MC-n] in DOGRULAMA_NOTLARI.md.
#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <map>
#include <string>
#include <vector>

#include "dt/can/can_bus_core.hpp"
#include "dt/can/can_frame.hpp"
#include "dt/obs/hub.hpp"
#include "dt/soc/f28388d/byte_peripheral.hpp"
#include "dt/soc/f28388d/mcan/mcan_regs.hpp"

namespace dt::soc::f28388d::mcan {

using dt::can::CanFrame;
using dt::can::FrameError;
using dt::can::FrameOutcome;
using dt::can::kNever;
using dt::can::NodeReply;
using dt::can::to_ps;
using dt::can::to_s;

struct Config {
  std::string name = "mcana";
  double clock_hz = 40e6;           // MCAN bit clock: SYSCLK 200 MHz / 5 (C2000Ware MCAN examples)
  double bitrate_tolerance = 0.01;  // relative bit-time difference a receiver accepts
};

class Core : public BytePeripheral {
 public:
  explicit Core(const Config& cfg = Config{});

  // ---- BytePeripheral -------------------------------------------------------------------
  uint32_t read(uint32_t off, unsigned size, Ps now) override;
  void write(uint32_t off, uint32_t value, unsigned size, Ps now) override;
  uint32_t peek(uint32_t off, unsigned size) const override;
  void reset(Ps now) override;
  Ps next_deadline() const override;
  void advance(Ps now) override;
  uint32_t read32(uint32_t off, Ps now) { return read(off, 4, now); }
  void write32(uint32_t off, uint32_t v, Ps now) { write(off, v, 4, now); }

  // ---- Clock and bit timing ---------------------------------------------------------------
  void set_clock_hz(double hz, Ps now);
  double clock_hz() const { return clock_hz_; }
  double nominal_bit_time_s() const;
  double data_bit_time_s() const;

  // ---- CAN link side ------------------------------------------------------------------------
  std::function<void(bool has, const CanFrame&, bool error_passive, Ps at)> on_offer;
  NodeReply query(const CanFrame& f, Ps start);
  void frame_start(const CanFrame& f, bool own, bool lost_arbitration, Ps start);
  void frame_end(const CanFrame& f, const FrameOutcome& o, bool own, Ps now);
  int attach(dt::can::BusCore& bus, const std::string& name);

  // ---- Interrupt outputs --------------------------------------------------------------------
  std::function<void(unsigned line, bool level)> on_line;  // m_can_int0/1 levels
  std::function<void(unsigned line)> on_pie;              // MCANSS pulse towards the PIE [MC-6]

  // ---- Introspection -------------------------------------------------------------------------
  unsigned tec() const { return tec_; }
  unsigned rec() const { return rec_; }
  uint32_t ir() const { return ir_; }
  bool line(unsigned n) const { return line_[n & 1]; }
  bool in_init() const { return cccr_ & CCCR_INIT; }
  bool bus_off() const { return psr_ & PSR_BO; }
  bool error_passive() const { return tec_ >= 128 || rec_ >= 128; }
  bool loopback() const { return (cccr_ & CCCR_TEST) && (test_ & TEST_LBCK); }
  bool internal_loopback() const { return loopback() && (cccr_ & CCCR_MON); }
  uint32_t ram32(uint32_t byte_addr) const;
  uint64_t frames_sent() const { return n_tx_; }
  uint64_t frames_received() const { return n_rx_; }
  const Config& config() const { return cfg_; }
  dt::obs::Publisher& publisher() { return pub_; }

 private:
  struct Fifo { unsigned get = 0, put = 0, fill = 0; bool lost = false; };
  uint32_t reg_peek(uint32_t off) const;
  void reg_write(uint32_t off, uint32_t v, uint32_t bmask, Ps now);
  void ram_wr32(uint32_t byte_addr, uint32_t v);
  bool protected_ok(const char* reg, Ps now);
  void write_cccr(uint32_t v, Ps now);
  // Tx
  unsigned ndtb() const { return std::min(32u, (txbc_ & TXBC_NDTB_M) >> TXBC_NDTB_S); }
  unsigned tfqs() const { return std::min(32u - ndtb(), (txbc_ & TXBC_TFQS_M) >> TXBC_TFQS_S); }
  uint32_t tx_configured_mask() const;
  uint32_t tx_elem_addr(unsigned buf) const;
  CanFrame frame_from_buffer(unsigned buf) const;
  int best_tx_buffer() const;
  bool can_send() const;
  bool active(Ps now) const;
  void update_candidate(Ps now);
  void tx_success(unsigned buf, const CanFrame& f, Ps now);
  void tx_failed(unsigned buf, FrameError err, Ps now);
  void tx_remove(unsigned buf, Ps now);
  void store_tx_event(unsigned buf, const CanFrame& f, Ps now);
  uint32_t txfqs() const;
  // Rx
  bool receive(const CanFrame& f, Ps now);
  bool store_fifo(unsigned n, const CanFrame& f, uint32_t fidx, bool anmf, Ps now);
  bool store_buffer(unsigned idx, const CanFrame& f, uint32_t fidx, Ps now);
  void write_rx_element(uint32_t addr, unsigned data_bytes, const CanFrame& f, uint32_t fidx, bool anmf, Ps now);
  uint32_t fifo_status(unsigned n) const;
  void fifo_ack(unsigned n, unsigned idx, Ps now);
  // errors, time, interrupts
  void count_error(bool tx, FrameError err, bool data_phase, Ps now);
  void set_lec(FrameError e, bool data_phase);
  void update_error_state(Ps now);
  void raise(uint32_t bits, Ps now);
  void update_irq(Ps now);
  uint16_t timestamp(Ps now) const;
  Ps tsc_tick_ps() const;  // 0 = counter stopped
  void emit(Ps t, const std::string& type, std::map<std::string, std::string> d,
            dt::obs::Level l = dt::obs::Level::Info);

  Config cfg_;
  double clock_hz_;
  Ps now_ = 0;  // time of the latest call (TSCV reads)
  std::vector<uint8_t> ram_;
  std::map<uint32_t, uint32_t> ecc_;  // ECC aggregator registers: stored only [MC-9]
  // MCANSS
  uint32_t ss_ctrl_ = 0, ss_ie_ = 0, ss_irs_ = 0, ss_ext_presc_ = 0;
  bool eoi_wait_[2] = {false, false};
  // M_CAN registers
  uint32_t dbtp_ = RESET_DBTP, test_ = 0, rwd_ = 0, cccr_ = RESET_CCCR, nbtp_ = RESET_NBTP, tscc_ = 0;
  uint32_t tocc_ = RESET_TOCC, psr_ = RESET_PSR, tdcr_ = 0, ir_ = 0, ie_ = 0, ils_ = 0, ile_ = 0;
  uint32_t gfc_ = 0, sidfc_ = 0, xidfc_ = 0, xidam_ = RESET_XIDAM, hpms_ = 0, ndat_[2] = {0, 0};
  uint32_t rxfc_[2] = {0, 0}, rxbc_ = 0, rxesc_ = 0, txbc_ = 0, txesc_ = 0;
  uint32_t txbrp_ = 0, txbto_ = 0, txbcf_ = 0, txbtie_ = 0, txbcie_ = 0, txefc_ = 0;
  uint32_t cancel_req_ = 0;  // TXBCR bits of a buffer in flight
  unsigned tec_ = 0, rec_ = 0, cel_ = 0;
  Fifo rxf_[2], txef_;
  unsigned tx_fifo_get_ = 0, tx_fifo_put_ = 0;  // Tx FIFO indices (absolute buffer numbers)
  Ps tsc_epoch_ = 0;                            // TSCV = 0 at this time
  uint64_t tsc_wraps_ = 0;                      // counter wraps already reported (IR.TSW)
  uint16_t sof_ts_ = 0;                         // timestamp captured at the frame start
  bool line_[2] = {false, false};
  // link state
  int offered_buf_ = -1;
  CanFrame offered_frame_;
  bool offered_passive_ = false;
  int tx_buf_ = -1;
  bool participating_ = false, flagged_ = false;
  FrameError flag_err_ = FrameError::None;
  Ps sync_at_ = 0;
  Ps recover_at_ = kNever;
  Ps lb_end_ = kNever;
  int lb_buf_ = -1;
  CanFrame lb_frame_;
  uint64_t n_tx_ = 0, n_rx_ = 0;
  dt::obs::Publisher pub_;
};

}  // namespace dt::soc::f28388d::mcan
