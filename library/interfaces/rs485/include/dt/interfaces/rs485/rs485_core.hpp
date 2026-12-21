// SPDX-License-Identifier: Apache-2.0
// Common RS-485/RS-422 transceiver model, plain C++ core (no SystemC).
//
// One model, three part variants (VERI_SAYFASI_NOTLARI.md):
//   LTC2855   full duplex, 20 Mbps, TE pin (120 ohm termination), low-power shutdown
//   ADM2682E  isolated (isoPower), half/full duplex, 16 Mbps, true fail-safe (-30 mV threshold)
//   ADM2491E  isolated, half/full duplex, 16 Mbps, +-200 mV threshold, separate VDD2 bus supply
//
// What the core decides (the SystemC class only moves values across):
//   * when the driver and the receiver are really on, from DE, RE and TE with the part's
//     enable/disable times (and the 8 us wake-up of the LTC2855 from shutdown),
//   * what the receiver output is for a given line state (fail-safe rules per part),
//   * what a character sent by the UART looks like on the line when DE changes during it
//     (bits sent while the driver is off read as the idle level 1: the classic "DE released
//     before the last stop bit" bug),
//   * collisions of two frames on one line, and characters faster than the part allows.
//
// Line convention: the differential pair is one resolved wire (dt::common::Net in the
// SystemC class). High = A-B positive = logic 1 (mark, idle), Low = logic 0, Floating = no
// driver, Conflict = two drivers disagree. Y/Z (driver) and A/B (receiver) are separate
// ports so full duplex works; half duplex boards put both on the same wire.
#pragma once

#include <cstdint>
#include <string>
#include <utility>
#include <vector>

#include "dt/obs/hub.hpp"
#include "dt/serial/serial_frame.hpp"

namespace dt::interfaces::rs485 {

enum class Part : uint8_t { LTC2855, ADM2682E, ADM2491E };

// Datasheet values per part (sources in VERI_SAYFASI_NOTLARI.md). Times in seconds.
struct Variant {
  const char* name;
  double max_bps;              // fastest data rate in the datasheet
  double driver_delay_s;       // DI -> Y/Z propagation (typical)
  double receiver_delay_s;     // A/B -> RO propagation (typical, or max where no typ is given)
  double driver_enable_s;      // DE rising -> driver on (max)
  double driver_disable_s;     // DE falling -> driver off (max)
  double receiver_enable_s;    // RE falling -> RO driven (max)
  double receiver_disable_s;   // RE rising -> RO high-Z (max)
  bool has_te;                 // TE pin, integrated 120 ohm termination
  double te_delay_s;           // TE -> termination on/off
  bool has_shutdown;           // low-power shutdown when DE=0, RE=1 (and TE=0)
  double shutdown_entry_s;     // condition must hold this long
  double wake_s;               // enable time out of shutdown (driver and receiver)
  bool failsafe_terminated;    // idle terminated bus (A-B = 0 V) reads 1; false: indeterminate
  bool isolated;
  bool has_vdd2;               // separate bus-side supply pin (VDD2) the board must power
};

const Variant& variant(Part p);
// Accepts the base name or a full ordering number, any case: "ltc2855", "LTC2855HDE#PBF",
// "ADM2682EBRIZ", "ADM2491EBRWZ-REEL7". false if the part is not one of the three.
bool parse_part(const std::string& s, Part& out);
const char* to_string(Part p);

enum class Line : uint8_t { Low = 0, High, Floating, Conflict };    // same order as NetState
enum class RxOut : uint8_t { HiZ = 0, High, Low, Indeterminate };

struct Config {
  Part part = Part::LTC2855;
  bool de = false, re_n = false, te = false;   // pin levels at power-on / when unconnected
  bool bus_side_powered = true;                // ADM2491E VDD2 (others: ignored)
  bool external_termination = false;           // 120 ohm resistor on the board at this node
  bool failsafe_bias = false;                  // bias resistors at this node (idle line pulled to 1)
  bool prop_delays = true;                     // apply DI->Y/Z and A/B->RO delays at signal level
  bool indeterminate_high = false;             // what RO shows when the datasheet says "indeterminate"
};

// Result of putting a UART character on the line.
enum class TxResult : uint8_t { Sent, Truncated, NotSent };
// Result of a character arriving at a receiver.
enum class RxResult : uint8_t { Delivered, Collision, ReceiverOff, NoBusPower };

class Core {
 public:
  explicit Core(const Config& c = Config{});

  const Config& config() const { return cfg_; }
  const Variant& var() const { return variant(cfg_.part); }

  // ---- pins (time in seconds) ----------------------------------------------------------
  void set_de(bool v, double t);
  void set_re_n(bool v, double t);
  void set_te(bool v, double t);
  void set_bus_power(bool on, double t);
  bool de() const { return de_; }
  bool re_n() const { return re_n_; }
  bool te() const { return te_; }
  bool bus_power() const { return vdd2_; }

  // ---- effective state (after enable/disable delays) ---------------------------------
  bool driver_on_at(double t) const;     // includes VDD2 for the ADM2491E
  bool receiver_on_at(double t) const;
  bool termination_on_at(double t) const;   // TE (with tRTEN) or external resistor
  bool in_shutdown_at(double t) const;
  // Earliest time > t at which one of the effective states above changes, or -1.
  double next_change_s(double t) const;

  // ---- signal level ------------------------------------------------------------------
  // Receiver output for a line state; `terminated` = at least one termination on the line.
  RxOut receiver_output(Line line, bool terminated, double t) const;
  bool rx_level(RxOut o) const { return o == RxOut::High || (o == RxOut::Indeterminate && cfg_.indeterminate_high); }

  // ---- frame level (uart_frame) ------------------------------------------------------
  // The UART finished sending `f` at t_end (U1). `on_line` is what the line carried.
  TxResult transmit(const dt::serial::SerialFrame& f, double t_end, dt::serial::SerialFrame& on_line);
  // A character from `sender` (the sending node's Core; this = own echo) ended at t_end.
  // `out` is what RO shows (a collision corrupts it).
  RxResult receive(const dt::serial::SerialFrame& f, double t_end, const void* sender,
                   dt::serial::SerialFrame& out);

  // ---- counters --------------------------------------------------------------------
  unsigned tx_count() const { return tx_count_; }
  unsigned rx_count() const { return rx_count_; }
  unsigned collisions() const { return collisions_; }
  unsigned truncated() const { return truncated_; }
  unsigned dropped_tx() const { return dropped_tx_; }

  dt::obs::Publisher& publisher() { return pub_; }

 private:
  using History = std::vector<std::pair<double, bool>>;   // (time, state), time order
  static bool at(const History& h, double t, bool dflt);
  static void set_future(History& h, double t_change, double t_effect, bool v);
  static double next_after(const History& h, double t);
  void update_shutdown_tracking(double t);
  void speed_check(const dt::serial::SerialFrame& f, double t);

  Config cfg_;
  dt::obs::Publisher pub_;
  bool de_, re_n_, te_, vdd2_;
  History drv_, rcv_, term_, vdd2_hist_;
  double idle_since_ = -1;   // DE=0, RE=1, TE=0 since (shutdown candidate)
  // last character seen by this receiver (collision detection)
  double last_rx_start_ = -1, last_rx_end_ = -1;
  const void* last_sender_ = nullptr;
  uint16_t last_rx_data_ = 0;
  bool speed_warned_ = false;
  unsigned tx_count_ = 0, rx_count_ = 0, collisions_ = 0, truncated_ = 0, dropped_tx_ = 0;
};

}  // namespace dt::interfaces::rs485
