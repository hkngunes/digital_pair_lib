// SPDX-License-Identifier: Apache-2.0
// F2838x DCAN controller (CAN-A / CAN-B), plain C++ (no SystemC).
//
// Bosch D_CAN with the TI C2000 wrapper: 32 message objects reached through the
// interface register sets IF1/IF2 (IFnCMD starts a transfer when its message
// number byte is written) and the read-only IF3 (automatic update on reception).
// Transmission priority = lowest object number; reception: first matching object,
// FIFO chaining with EOB; remote frames; TEC/REC error confinement, error
// warning/passive, bus-off with manual or automatic (ABO) recovery; loopback,
// external loopback, silent; two interrupt lines INT0/INT1 (IP_MUX21 routes each
// object), and the C2000 global interrupt flags (GLB_INT_EN/FLG/CLR) that feed
// the PIE. The message-object behaviour follows the TM4C123 C_CAN model of this
// library (library/soc/tm4c123/can), adapted to the D_CAN register layout.
//
// Register access is by BYTE offset with size 1, 2 or 4 (BytePeripheral). Time is
// passed in picoseconds; after any call the owner asks next_deadline() and calls
// advance(t) at that time. The CAN link side follows dt::can K1..K9 (can_frame.hpp).
// Assumptions are tagged [DC-n] (DOGRULAMA_NOTLARI.md).
#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <map>
#include <string>

#include "dt/can/can_bus_core.hpp"
#include "dt/can/can_frame.hpp"
#include "dt/obs/hub.hpp"
#include "dt/soc/f28388d/byte_peripheral.hpp"
#include "dt/soc/f28388d/dcan/dcan_regs.hpp"

namespace dt::soc::f28388d::dcan {

using dt::can::CanFrame;
using dt::can::FrameError;
using dt::can::FrameOutcome;
using dt::can::kNever;
using dt::can::NodeReply;
using dt::can::to_ps;
using dt::can::to_s;

struct Config {
  std::string name = "cana";
  double clock_hz = 200e6;          // CAN bit clock: SYSCLK (CLKSRCCTL2 CANxBCLKSEL = 0) [C2KW device.h]
  double bitrate_tolerance = 0.01;  // relative bit-time difference a receiver accepts
};

// One message object in message RAM, in IF register image form (32-bit D_CAN layout).
struct MsgObject {
  uint32_t msk = RESET_MSK, arb = 0, mctl = 0;
  std::array<uint8_t, 8> data{};
  bool msgval() const { return arb & ARB_MSGVAL; }
  bool dir_tx() const { return arb & ARB_DIR; }
  bool xtd() const { return arb & ARB_XTD; }
  uint32_t id() const { return xtd() ? (arb & ARB_ID_M) : ((arb >> ARB_STD_ID_S) & 0x7FF); }
  uint8_t dlc() const { return mctl & MCTL_DLC_M; }
  bool has(uint32_t bit) const { return mctl & bit; }
};

class Core : public BytePeripheral {
 public:
  explicit Core(const Config& cfg = Config{});

  // ---- BytePeripheral (byte offsets in the 8 KiB frame) -------------------------------
  uint32_t read(uint32_t off, unsigned size, Ps now) override;
  void write(uint32_t off, uint32_t value, unsigned size, Ps now) override;
  uint32_t peek(uint32_t off, unsigned size) const override;
  void reset(Ps now) override;
  Ps next_deadline() const override;
  void advance(Ps now) override;
  // 32-bit register convenience (tests, tools).
  uint32_t read32(uint32_t off, Ps now) { return read(off, 4, now); }
  void write32(uint32_t off, uint32_t v, Ps now) { write(off, v, 4, now); }

  // ---- Clock ---------------------------------------------------------------------------
  void set_clock_hz(double hz, Ps now);
  double clock_hz() const { return clock_hz_; }
  unsigned prescaler() const { return (((btr_ & BTR_BRPE_M) >> BTR_BRPE_S) << 6 | (btr_ & BTR_BRP_M)) + 1; }
  unsigned tq_per_bit() const { return 3 + ((btr_ & BTR_TSEG1_M) >> BTR_TSEG1_S) + ((btr_ & BTR_TSEG2_M) >> BTR_TSEG2_S); }
  double bit_time_s() const { return clock_hz_ > 0 ? prescaler() * tq_per_bit() / clock_hz_ : 0.0; }
  double bitrate() const { const double t = bit_time_s(); return t > 0 ? 1.0 / t : 0.0; }
  double sample_point() const;

  // ---- CAN link side (dt::can K1..K9) ---------------------------------------------------
  std::function<void(bool has, const CanFrame&, bool error_passive, Ps at)> on_offer;
  NodeReply query(const CanFrame& f, Ps start);
  void frame_start(const CanFrame& f, bool own, bool lost_arbitration, Ps start);
  void frame_end(const CanFrame& f, const FrameOutcome& o, bool own, Ps now);
  int attach(dt::can::BusCore& bus, const std::string& name);

  // ---- Interrupt outputs ---------------------------------------------------------------
  // Raw module lines CANINT0 / CANINT1 (level, after CTL.IE0 / CTL.IE1).
  std::function<void(unsigned line, bool level)> on_line;
  // C2000 wrapper: a GLB_INT_FLG bit went 0 -> 1 = one PIE interrupt request [DC-6].
  std::function<void(unsigned line)> on_pie;

  // ---- Introspection --------------------------------------------------------------------
  unsigned tec() const { return tec_; }
  unsigned rec() const { return rec_; }
  uint32_t es() const { return es_; }
  uint32_t int0_id() const;
  uint32_t int1_id() const;
  bool line(unsigned n) const { return line_[n & 1]; }
  uint32_t glb_flags() const { return glb_flg_; }
  bool in_init() const { return ctl_ & CTL_INIT; }
  bool bus_off() const { return es_ & ES_BOFF; }
  bool error_passive() const { return tec_ >= 128 || rec_ >= 128; }
  bool test_mode(uint32_t bit) const { return (ctl_ & CTL_TEST) && (test_ & bit); }
  bool loopback() const { return test_mode(TEST_LBACK); }
  bool ext_loopback() const { return test_mode(TEST_EXL); }
  bool silent() const { return test_mode(TEST_SILENT); }
  const MsgObject& object(unsigned n) const { return obj_[(n - 1) & 31]; }  // 1..32
  uint64_t frames_sent() const { return n_tx_; }
  uint64_t frames_received() const { return n_rx_; }
  const Config& config() const { return cfg_; }
  dt::obs::Publisher& publisher() { return pub_; }

 private:
  struct IfRegs { uint32_t cmd = RESET_CMD, msk = RESET_MSK, arb = 0, mctl = 0; std::array<uint8_t, 8> d{}; };
  uint32_t reg_peek(uint32_t off) const;              // 32-bit aligned register value
  void reg_write(uint32_t off, uint32_t v, uint32_t bmask, Ps now);
  void soft_reset(Ps now);
  bool active(Ps now) const;
  bool can_send() const;
  unsigned best_tx_object() const;
  CanFrame frame_from(unsigned n) const;
  void update_candidate(Ps now);
  void transfer(unsigned ifn, Ps now);
  void if3_update(unsigned n, Ps now);
  void write_ctl(uint32_t v, Ps now);
  bool receive(const CanFrame& f, Ps now);
  bool matches(const MsgObject& o, const CanFrame& f) const;
  void store_frame(MsgObject& o, const CanFrame& f);
  void own_done(bool ok, FrameError err, Ps now);
  void rx_done(const CanFrame& f, bool ok, FrameError err, Ps now);
  void set_lec(FrameError e) { es_ = (es_ & ~ES_LEC_M) | static_cast<uint32_t>(e); }
  void update_error_state(Ps now);
  void update_irq(Ps now);
  void emit(Ps t, const std::string& type, std::map<std::string, std::string> d,
            dt::obs::Level l = dt::obs::Level::Info);

  Config cfg_;
  double clock_hz_;
  uint32_t ctl_ = RESET_CTL, es_ = RESET_ES, btr_ = RESET_BTR, test_ = 0, ram_init_ = 0;
  uint32_t glb_en_ = 0, glb_flg_ = 0, abotr_ = 0, ip_mux_ = 0, if3_upd_ = 0;
  unsigned tec_ = 0, rec_ = 0;
  IfRegs if_[3];          // IF1, IF2, IF3 (IF3 cmd field = IF3OBS)
  std::array<MsgObject, kObjects> obj_{};
  bool status_int_ = false;
  bool line_[2] = {false, false};
  // link state
  unsigned offered_obj_ = 0;
  CanFrame offered_frame_;
  bool offered_passive_ = false;
  unsigned tx_obj_ = 0;
  bool participating_ = false, flagged_ = false;
  FrameError flag_err_ = FrameError::None;
  Ps sync_at_ = 0;
  Ps recover_at_ = kNever;   // bus-off recovery end
  Ps abo_at_ = kNever;       // auto bus-on: recovery start
  Ps lb_end_ = kNever;       // internal loopback self-transmission end
  unsigned lb_obj_ = 0;
  CanFrame lb_frame_;
  uint64_t n_tx_ = 0, n_rx_ = 0;
  dt::obs::Publisher pub_;
};

}  // namespace dt::soc::f28388d::dcan
