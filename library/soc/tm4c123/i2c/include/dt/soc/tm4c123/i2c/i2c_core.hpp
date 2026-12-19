// SPDX-License-Identifier: Apache-2.0
// TM4C123GH6PM I2C behaviour (master and slave of one module), plain C++.
//
// Master: a write to I2CMCS becomes a short list of bus phases (Start, Write,
// Read, Stop). The owner runs them one by one:
//     while (auto op = core.master_next_op()) {
//       wait op->duration; result = link(op);   // may take longer (clock stretching)
//       core.master_op_done(result, now);
//     }
// Slave: the owner (link target side) calls slave_start / slave_write_byte /
// slave_read_request / slave_master_ack / slave_stop, and stretches the clock
// while slave_rx_pending() or slave_tx_pending() is true (the firmware has not
// read or written I2CSDR yet). on_slave_service fires when that changes.
//
// Time is in picoseconds (Ps). Assumptions [I-n] are in VERI_SAYFASI_NOTLARI.md.
#pragma once

#include <cstdint>
#include <functional>
#include <limits>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "dt/obs/hub.hpp"
#include "dt/soc/tm4c123/i2c/i2c_regs.hpp"

namespace dt::soc::tm4c123::i2c {

using Ps = uint64_t;
constexpr Ps kNever = std::numeric_limits<Ps>::max();
inline Ps to_ps(double s) { return s <= 0 ? 0 : static_cast<Ps>(s * 1e12 + 0.5); }
inline double to_s(Ps p) { return static_cast<double>(p) * 1e-12; }

struct Config {
  unsigned index = 0;
  double sysclk_hz = 16e6;
};

enum class OpKind : uint8_t { Start, Write, Read, Stop };

struct BusOp {
  OpKind kind = OpKind::Start;
  uint8_t addr = 0;          // Start
  bool read = false;         // Start
  bool repeated = false;     // Start: repeated START
  bool master_code = false;  // Start: Hs-mode master code (NACK expected)
  uint8_t data = 0;          // Write
  bool ack = false;          // Read: master ACKs this byte
  bool high_speed = false;
  double scl_hz = 0;
  Ps duration = 0;           // time on the wire before the link call (I2C3)
};

struct BusResult {
  bool ack = false;          // Start / Write
  uint8_t data = 0xFF;       // Read
  bool arb_lost = false;
  bool timed_out = false;
};

class Core {
 public:
  explicit Core(const Config& cfg = Config{});

  // ---- Reset / clock ---------------------------------------------------------
  void reset(Ps now);
  void set_sysclk_hz(double hz, Ps now);
  double sysclk_hz() const { return sysclk_hz_; }
  double scl_hz(bool high_speed = false) const;   // from I2CMTPR

  // ---- Registers ---------------------------------------------------------------
  bool has_register(uint32_t off) const;
  uint32_t read(uint32_t off, Ps now);
  uint32_t peek(uint32_t off) const;
  void write(uint32_t off, uint32_t value, Ps now);

  // ---- Master --------------------------------------------------------------------
  bool master_enabled() const { return mcr_ & MCR_MFE; }
  bool loopback() const { return mcr_ & MCR_LPBK; }
  bool master_busy() const { return busy_; }
  bool high_speed_active() const { return hs_mode_; }
  std::optional<BusOp> master_next_op();
  void master_op_done(const BusResult& r, Ps now);
  double clock_timeout_s() const;                 // 0 = off (I2CMCLKOCNT = 0)
  void set_bus_busy(bool other_master_owns_bus, Ps now);
  void set_pins_ok(bool ok) { pins_ok_ = ok; }    // GPIO routes SCL/SDA [I-11]
  bool pins_ok() const { return pins_ok_; }
  std::function<void()> on_master_job;            // a command was accepted

  // ---- Slave -----------------------------------------------------------------------
  bool slave_enabled() const { return (mcr_ & MCR_SFE) && (scsr_da_ != 0); }
  bool slave_start(uint8_t addr, bool read, Ps now);   // returns address ACK
  void slave_write_byte(uint8_t data, Ps now);          // byte from the master: RREQ
  bool slave_rx_pending() const { return rreq_; }
  bool slave_rx_ack() const;                            // ACK given once serviced
  void slave_read_request(Ps now);                      // master wants a byte: TREQ
  bool slave_tx_pending() const { return treq_; }
  uint8_t slave_tx_byte() const { return sdr_tx_; }
  void slave_master_ack(bool ack, Ps now);
  void slave_stop(Ps now);
  void slave_abort(const char* why, Ps now);            // stretch timed out, reset, disable
  bool slave_addressed() const { return sstate_ != SState::Idle; }
  std::function<void()> on_slave_service;               // RREQ/TREQ cleared or slave disabled

  // ---- Outputs / introspection ----------------------------------------------------
  std::function<void(bool)> on_irq;
  bool irq_level() const { return irq_; }
  dt::obs::Publisher& publisher() { return pub_; }
  const Config& config() const { return cfg_; }

 private:
  enum class MState { Idle, Tx, Rx, Err };
  enum class SState { Idle, Write, Read };
  void start_command(uint32_t cmd, Ps now);
  void finish_job(Ps now);
  void update_irq(Ps now);
  void report_scl(Ps now);
  void emit(Ps t, const std::string& type, std::map<std::string, std::string> d,
            dt::obs::Level l = dt::obs::Level::Info) const;
  static std::string hex(uint32_t v, int digits = 2);

  Config cfg_;
  double sysclk_hz_;
  // master registers
  uint32_t msa_ = 0, mdr_ = 0, mtpr_ = RESET_MTPR, mimr_ = 0, mris_ = 0, mcr_ = 0, mclkocnt_ = 0, mcr2_ = 0;
  uint32_t status_err_ = 0;   // ERROR/ADRACK/DATACK/ARBLST/CLKTO of the last command
  bool busy_ = false;
  MState mstate_ = MState::Idle;
  std::vector<BusOp> ops_;
  size_t op_idx_ = 0;
  bool job_stop_ = false, job_skip_data_ = false;
  bool hs_mode_ = false;      // after a master code, until STOP
  bool bus_busy_other_ = false;
  bool pins_ok_ = true;
  // slave registers
  uint32_t soar_ = 0, soar2_ = 0, simr_ = 0, sris_ = 0, sackctl_ = 0, pc_ = 0;
  uint32_t scsr_da_ = 0;
  bool rreq_ = false, treq_ = false, fbr_ = false, oar2sel_ = false, first_ = false;
  uint8_t sdr_rx_ = 0, sdr_tx_ = 0;
  SState sstate_ = SState::Idle;
  bool irq_ = false;
  dt::obs::Publisher pub_;
};

}  // namespace dt::soc::tm4c123::i2c
