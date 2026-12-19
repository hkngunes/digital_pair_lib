// SPDX-License-Identifier: Apache-2.0
// TM4C123GH6PM CAN controller behaviour (Bosch C_CAN), plain C++ (no SystemC).
//
// 32 message objects in message RAM, reached only through the two interface
// register sets IF1/IF2 (CRQ starts a transfer, CMSK selects the parts and the
// direction). Transmission priority = lowest message number. Reception: first
// matching object, FIFO chaining with EOB. Error confinement with TEC/REC, error
// warning/passive, bus-off and recovery. Test modes: loopback, silent, both.
//
// Time is passed in picoseconds by the caller; after any call the owner asks
// next_deadline() and calls advance(t) at that time. The CAN link side follows
// dt::can rules K1..K6 (can_frame.hpp): the owner forwards on_offer to a
// dt::can::BusCore (or the SystemC CanBus) and calls query/frame_start/frame_end.
// Assumptions are tagged [C-n] (VERI_SAYFASI_NOTLARI.md).
#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <map>
#include <string>

#include "dt/can/can_bus_core.hpp"
#include "dt/can/can_frame.hpp"
#include "dt/obs/hub.hpp"
#include "dt/soc/tm4c123/can/can_regs.hpp"

namespace dt::soc::tm4c123::can {

using dt::can::CanFrame;
using dt::can::FrameError;
using dt::can::FrameOutcome;
using dt::can::kNever;
using dt::can::NodeReply;
using dt::can::Ps;
using dt::can::to_ps;
using dt::can::to_s;

struct Config {
  unsigned index = 0;               // CAN0 / CAN1
  double sysclk_hz = 16e6;          // CAN module clock = system clock
  double bitrate_tolerance = 0.01;  // relative bit-time difference a receiver accepts [C-3]
};

// One message object in message RAM, kept in IF register image form.
struct MsgObject {
  uint16_t msk1 = 0, msk2 = 0, arb1 = 0, arb2 = 0, mctl = 0;
  std::array<uint8_t, 8> data{};
  bool msgval() const { return arb2 & ARB2_MSGVAL; }
  bool dir_tx() const { return arb2 & ARB2_DIR; }
  bool xtd() const { return arb2 & ARB2_XTD; }
  uint32_t id() const { return xtd() ? ((uint32_t(arb2 & ARB2_ID_M) << 16) | arb1) : ((arb2 & ARB2_ID_M) >> 2); }
  uint8_t dlc() const { return mctl & MCTL_DLC_M; }
  bool has(uint32_t bit) const { return mctl & bit; }
};

class Core {
 public:
  explicit Core(const Config& cfg = Config{});

  // ---- Reset / clock -------------------------------------------------------------
  void reset(Ps now);
  void set_sysclk_hz(double hz, Ps now);
  double sysclk_hz() const { return sysclk_hz_; }
  unsigned prescaler() const { return (((brpe_ & 0xF) << 6) | (bit_ & BIT_BRP_M)) + 1; }
  unsigned tq_per_bit() const { return 3 + ((bit_ & BIT_TSEG1_M) >> BIT_TSEG1_S) + ((bit_ & BIT_TSEG2_M) >> BIT_TSEG2_S); }
  double bit_time_s() const { return sysclk_hz_ > 0 ? prescaler() * tq_per_bit() / sysclk_hz_ : 0.0; }
  double bitrate() const { const double t = bit_time_s(); return t > 0 ? 1.0 / t : 0.0; }
  double sample_point() const;  // fraction of the bit (diagnostics only)

  // ---- Bus side (offsets in the 4 KiB window) ---------------------------------------
  bool has_register(uint32_t off) const;
  uint32_t read(uint32_t off, Ps now);   // STS read clears the status interrupt
  uint32_t peek(uint32_t off) const;     // no side effects
  void write(uint32_t off, uint32_t value, Ps now);

  // ---- CAN link side (dt::can K1..K6) -------------------------------------------------
  // Candidate frame changed: has = false means withdraw. `at` = earliest SOF time.
  std::function<void(bool has, const CanFrame&, bool error_passive, Ps at)> on_offer;
  NodeReply query(const CanFrame& f, Ps start);
  void frame_start(const CanFrame& f, bool own, bool lost_arbitration, Ps start);
  void frame_end(const CanFrame& f, const FrameOutcome& o, bool own, Ps now);
  // Convenience: attach this controller to a plain C++ bus (core-level tests, tools).
  int attach(dt::can::BusCore& bus, const std::string& name);

  // ---- Time ------------------------------------------------------------------------
  Ps next_deadline() const;
  void advance(Ps now);

  // ---- Outputs ---------------------------------------------------------------------
  std::function<void(bool)> on_irq;

  // ---- Introspection (tests / panel) -------------------------------------------------
  unsigned tec() const { return tec_; }
  unsigned rec() const { return rec_; }
  uint32_t sts() const { return sts_; }
  uint32_t int_id() const;
  bool irq_level() const { return irq_; }
  bool in_init() const { return ctl_ & CTL_INIT; }
  bool bus_off() const { return sts_ & STS_BOFF; }
  bool error_passive() const { return tec_ >= 128 || rec_ >= 128; }
  bool loopback() const { return (ctl_ & CTL_TEST) && (tst_ & TST_LBACK); }
  bool silent() const { return (ctl_ & CTL_TEST) && (tst_ & TST_SILENT); }
  const MsgObject& object(unsigned n) const { return obj_[(n - 1) & 31]; }  // 1..32
  uint64_t frames_sent() const { return n_tx_; }
  uint64_t frames_received() const { return n_rx_; }
  const Config& config() const { return cfg_; }
  dt::obs::Publisher& publisher() { return pub_; }

 private:
  struct IfRegs { uint32_t crq = RESET_CRQ, cmsk = 0, msk1 = RESET_MSK, msk2 = RESET_MSK, arb1 = 0, arb2 = 0,
                  mctl = 0; std::array<uint32_t, 4> d{}; };
  bool active(Ps now) const;     // participates on the bus (not INIT / bus-off / syncing)
  bool can_send() const;
  unsigned best_tx_object() const;
  CanFrame frame_from(unsigned n) const;
  void update_candidate(Ps now);
  void transfer(unsigned ifn, uint32_t mnum, Ps now);
  void write_ctl(uint32_t v, Ps now);
  bool receive(const CanFrame& f, Ps now);
  bool matches(const MsgObject& o, const CanFrame& f) const;
  void own_done(bool ok, FrameError err, Ps now);
  void rx_done(const CanFrame& f, bool ok, FrameError err, Ps now);
  void set_lec(FrameError e) { sts_ = (sts_ & ~STS_LEC_M) | static_cast<uint32_t>(e); }
  void update_error_state(Ps now);
  void update_irq(Ps now);
  void emit(Ps t, const std::string& type, std::map<std::string, std::string> d,
            dt::obs::Level l = dt::obs::Level::Info);

  Config cfg_;
  double sysclk_hz_;
  // registers
  uint32_t ctl_ = RESET_CTL, sts_ = 0, bit_ = RESET_BIT, tst_ = 0, brpe_ = 0;
  unsigned tec_ = 0, rec_ = 0;
  IfRegs if_[2];
  std::array<MsgObject, kObjects> obj_{};
  bool status_int_ = false;
  bool irq_ = false;
  // link state
  unsigned offered_obj_ = 0;     // object currently offered to the bus (1..32, 0 = none)
  CanFrame offered_frame_;
  bool offered_passive_ = false;
  unsigned tx_obj_ = 0;          // object of the frame in flight
  bool participating_ = false;   // answered the ACK slot of the current frame
  bool flagged_ = false;         // we flagged an error in the current frame
  FrameError flag_err_ = FrameError::None;
  Ps sync_at_ = 0;               // bus integration: 11 recessive bits after INIT cleared
  Ps recover_at_ = kNever;       // bus-off recovery end
  Ps lb_end_ = kNever;           // loopback self-transmission end
  unsigned lb_obj_ = 0;
  CanFrame lb_frame_;
  uint64_t n_tx_ = 0, n_rx_ = 0;
  dt::obs::Publisher pub_;
};

}  // namespace dt::soc::tm4c123::can
