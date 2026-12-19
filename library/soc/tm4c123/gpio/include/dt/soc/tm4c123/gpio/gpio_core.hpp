// SPDX-License-Identifier: Apache-2.0
// TM4C123GH6PM GPIO port model: register file, pad logic and interrupt logic.
// Plain C++ (no SystemC). gpio_sc.hpp wraps it as a SystemC/TLM-2.0 module
// that follows library/common (bus B1..B8, irq I1..I3, net S2, clock C2).
//
// Sources and assumptions: VERI_SAYFASI_NOTLARI.md. In comments:
//   [S-n] = source list entry, [G-n] = model assumption not checked against
//   the TI datasheet PDF.
#pragma once

#include <cstdint>
#include <functional>
#include <map>
#include <string>

#include "dt/obs/hub.hpp"

namespace dt::soc::tm4c123::gpio {

// Mirrors dt::common::Drive / NetState (net.hpp) without pulling in SystemC.
enum class PadDrive : uint8_t { HiZ = 0, PullDown, PullUp, Low, High };
enum class PadState : uint8_t { Low = 0, High, Floating, Conflict };
const char* to_string(PadDrive d);
const char* to_string(PadState s);
// Same resolution rule as dt::common::Net (for tests without SystemC).
PadState resolve(PadDrive a, PadDrive b);

// Register offsets inside the 4 KB port window [S-2].
namespace reg {
constexpr uint32_t DATA = 0x000;     // 0x000..0x3FC, address bits [9:2] are the bit mask [S-1]
constexpr uint32_t DATA_END = 0x3FC;
constexpr uint32_t DIR = 0x400, IS = 0x404, IBE = 0x408, IEV = 0x40C, IM = 0x410;
constexpr uint32_t RIS = 0x414, MIS = 0x418, ICR = 0x41C, AFSEL = 0x420;
constexpr uint32_t DR2R = 0x500, DR4R = 0x504, DR8R = 0x508, ODR = 0x50C;
constexpr uint32_t PUR = 0x510, PDR = 0x514, SLR = 0x518, DEN = 0x51C;
constexpr uint32_t LOCK = 0x520, CR = 0x524, AMSEL = 0x528, PCTL = 0x52C;
constexpr uint32_t ADCCTL = 0x530, DMACTL = 0x534;
constexpr uint32_t ID_FIRST = 0xFD0, ID_LAST = 0xFFC;   // PeriphID4..7, PeriphID0..3, PCellID0..3
constexpr uint32_t LOCK_KEY = 0x4C4F434B;               // "LOCK" [S-2]
}  // namespace reg

// Static description of one port. PortConfig::tm4c123('F') gives the
// TM4C123GH6PM values; fields can be overridden from the board file.
struct PortConfig {
  char port = 'A';
  uint8_t pin_mask = 0xFF;       // implemented pins (PE: 0x3F, PF: 0x1F) [S-1]
  uint8_t commit_locked = 0x00;  // pins whose GPIOCR bit resets to 0 [S-1]
  // Reset values of the commit-protected registers [G-1]
  uint8_t afsel_reset = 0, den_reset = 0, pur_reset = 0, pdr_reset = 0;
  uint32_t pctl_reset = 0;
  uint32_t apb_base = 0;         // informational: the router maps the windows [S-1]
  uint32_t ahb_base = 0;
  int irq = -1;                  // NVIC interrupt number [S-3]
  bool floating_reads_high = false;  // value of a floating input with no pull [G-7]
  bool reserved_access_faults = false;  // reserved offsets: false = read 0 / ignore write [G-10]

  static PortConfig tm4c123(char port);  // throws std::invalid_argument for other letters
};

enum class Aperture { Apb, Ahb, Debug };
// ClockGated/WrongAperture -> TLM_GENERIC_ERROR_RESPONSE, Reserved -> TLM_ADDRESS_ERROR_RESPONSE (bus B5)
enum class BusResult { Ok, ClockGated, WrongAperture, Reserved };

class Port {
 public:
  explicit Port(const PortConfig& cfg, std::string source = "gpio");

  void reset(double t_s);
  const PortConfig& config() const { return cfg_; }

  // ---- bus side ---------------------------------------------------------------
  // offset = window offset, word aligned (0..0xFFC). mask = byte lanes written.
  BusResult read(uint32_t offset, uint32_t& value, double t_s, Aperture ap = Aperture::Apb);
  BusResult write(uint32_t offset, uint32_t value, uint32_t mask, double t_s, Aperture ap = Aperture::Apb);
  uint32_t peek(uint32_t offset) const;  // no checks, no events (transport_dbg)

  // Gating inputs from system control [G-5][G-6].
  void set_clock_enabled(bool on) { clock_enabled_ = on; }   // RCGCGPIO bit
  void set_ahb_selected(bool on) { ahb_selected_ = on; }     // GPIOHBCTL bit
  bool clock_enabled() const { return clock_enabled_; }
  bool ahb_selected() const { return ahb_selected_; }

  // ---- pad side -----------------------------------------------------------------
  // Resolved state of the board net at the pad (includes this port's own drive).
  void set_pad(unsigned pin, PadState s, double t_s);
  PadState pad(unsigned pin) const { return pad_[pin]; }
  PadDrive drive(unsigned pin) const { return drive_[pin]; }  // what the MCU puts on the net
  uint8_t digital_input() const { return din_; }              // after DEN gating

  // Alternate function: the peripheral selected by PCTL code pmc drives pin.
  // Effective only while AFSEL[pin]=1 and PCTL[pin]=pmc [G-3].
  void set_alt_output(unsigned pin, uint8_t pmc, PadDrive d, double t_s);
  uint8_t pctl_of(unsigned pin) const { return (pctl_ >> (4 * pin)) & 0xF; }
  bool afsel_of(unsigned pin) const { return (afsel_ >> pin) & 1u; }

  // ---- interrupt side -------------------------------------------------------------
  uint8_t ris() const { return ris_; }
  uint8_t mis() const { return ris_ & im_; }
  bool irq() const { return mis() != 0; }
  bool adc_trigger() const { return (ris_ & adcctl_) != 0; }  // [G-9]
  bool dma_request() const { return (ris_ & dmactl_) != 0; }  // [G-9]

  // ---- observability ----------------------------------------------------------------
  dt::obs::Publisher& publisher() { return pub_; }
  void set_event_sink(dt::obs::EventSink sink) { pub_.set_local_sink(std::move(sink)); }
  // Called after any change of drive(), digital_input(), irq(), adc_trigger(), dma_request().
  void set_change_callback(std::function<void()> cb) { on_change_ = std::move(cb); }

 private:
  void update(double t_s);
  BusResult check(uint32_t offset, double t_s, Aperture ap, bool is_write);
  uint32_t read_reg(uint32_t offset, bool& reserved) const;
  void write_committed(const char* name, uint8_t& r, uint8_t v, uint8_t m, double t_s);
  void emit(double t_s, const char* type, std::map<std::string, std::string> d, dt::obs::Level l);

  PortConfig cfg_;
  uint8_t pins_;
  uint8_t data_ = 0, dir_ = 0, is_ = 0, ibe_ = 0, iev_ = 0, im_ = 0, ris_ = 0, afsel_ = 0;
  uint8_t dr2r_ = 0, dr4r_ = 0, dr8r_ = 0, odr_ = 0, pur_ = 0, pdr_ = 0, slr_ = 0, den_ = 0;
  bool locked_ = true;
  uint8_t cr_ = 0, amsel_ = 0, adcctl_ = 0, dmactl_ = 0;
  uint32_t pctl_ = 0;
  PadState pad_[8];
  PadDrive drive_[8];
  PadDrive alt_[8][16];
  uint8_t din_ = 0;
  bool irq_prev_ = false, adc_prev_ = false, dma_prev_ = false;
  bool clock_enabled_ = true, ahb_selected_ = false;
  bool in_update_ = false;
  dt::obs::Publisher pub_;
  std::function<void()> on_change_;
};

}  // namespace dt::soc::tm4c123::gpio
