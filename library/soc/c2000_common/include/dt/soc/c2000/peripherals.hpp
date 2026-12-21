// SPDX-License-Identifier: Apache-2.0
// C2000 core peripherals shared by the C28x device models: PIE, CPU timers, SCI,
// watchdog. Register offsets and bit fields come from TI C2000Ware driverlib (hw_pie.h,
// hw_cputimer.h, hw_sci.h, hw_sysctl.h); F2837xD and F2838x use the same layout
// (C2000Ware f2838x hw_memmap.h / hw_ints.h). Behaviour details that are not in those
// headers are listed in DOGRULAMA_NOTLARI.md.
#pragma once

#include <array>
#include <cstdint>
#include <deque>
#include <functional>
#include <string>

#include "dt/soc/c2000/periph.hpp"

namespace dt::soc::c2000 {

// ------------------------------------------------------------------ PIE
// 12 groups x 16 interrupts; vector table 0x0D00..0x0EBF (224 vectors).
// Vector index for INTx.y: y<=8 -> 32 + (x-1)*8 + (y-1); y>8 -> 128 + (x-1)*8 + (y-9)
// (consistent with the INT_xxx ids in driverlib hw_ints.h).
class Pie : public Peripheral {
 public:
  Pie();
  const char* kind() const override { return "pie"; }
  uint16_t read(uint32_t off, const BusCtx& c) override;      // PIECTRL frame (0x0CE0, 26 regs)
  void write(uint32_t off, uint16_t v, const BusCtx& c) override;
  void reset() override;
  // Vector table RAM (0x0D00..0x0EFF), EALLOW protected.
  uint16_t vec_read(uint32_t off) const { return off < table_.size() ? table_[off] : 0; }
  void vec_write(uint32_t off, uint16_t v, const BusCtx& c);
  // Peripheral side: rising edge of an interrupt in group 1..12, index 1..16.
  void raise(unsigned group, unsigned index);
  // CPU side: the CPU took INTn (1..12): pick the vector, clear the flag.
  uint32_t vector_fetch(unsigned cpu_vec);
  bool enabled() const { return ctrl_ & 1; }
  static unsigned vector_index(unsigned group, unsigned index);

  std::function<void(unsigned cpu_int)> to_cpu;   // raise CPU INTx (edge into IFR)
  std::function<void(const std::string&)> on_protected_write;

 private:
  void evaluate(unsigned group);
  uint16_t ctrl_ = 0, ack_ = 0;
  std::array<uint16_t, 12> ier_{}, ifr_{};
  std::array<uint16_t, 0x200> table_{};
};

// PIE vector table as a bus frame (0x0D00..0x0EFF) for the device's frame table.
class PieVectorFrame : public Peripheral {
 public:
  explicit PieVectorFrame(Pie& p) : pie_(p) {}
  const char* kind() const override { return "pie_vectors"; }
  uint16_t read(uint32_t off, const BusCtx&) override { return pie_.vec_read(off); }
  void write(uint32_t off, uint16_t v, const BusCtx& c) override { pie_.vec_write(off, v, c); }
 private:
  Pie& pie_;
};

// ------------------------------------------------------------------ CPU timers
// TIM counts down every (TDDR+1) timer-clock periods; at zero the next tick reloads
// TIM from PRD and sets TIF (period = (PRD+1)*(TDDR+1) ticks). TSS stops, TRB
// reloads TIM and the prescaler. TIF is cleared by writing 1. TIE enables the
// interrupt (timer0 -> PIE 1.7, timer1 -> INT13, timer2 -> INT14).
class CpuTimer : public Peripheral {
 public:
  explicit CpuTimer(unsigned n) : n_(n) { reset(); }
  const char* kind() const override { return "cputimer"; }
  uint16_t read(uint32_t off, const BusCtx& c) override;
  void write(uint32_t off, uint16_t v, const BusCtx& c) override;
  void reset() override;
  void advance(uint64_t ps) override;
  uint64_t ps_to_event() const override;
  void set_clock_hz(double hz) { clk_hz_ = hz; }
  double clock_hz() const { return clk_hz_; }
  uint32_t tim() const { return tim_; }
  std::function<void()> on_interrupt;
  std::function<void()> on_tint;   // TINT pulse whether or not TIE is set (ADC trigger, M6) [A-CU3]

 private:
  void tick(uint64_t n);
  unsigned n_;
  uint32_t tim_ = 0xFFFFFFFF, prd_ = 0xFFFFFFFF;
  uint16_t tcr_ = 0, tddr_ = 0, psc_ = 0;   // tddr/psc are 16-bit (TPRH:TPR)
  double clk_hz_ = 10e6;
  double phase_ = 0.0;                       // fractional timer-clock ticks
};

// ------------------------------------------------------------------ SCI
struct SciFrame {          // one character on the line (frame level)
  uint16_t data = 0;
  uint8_t data_bits = 8;
  bool parity_en = false, parity_even = false;
  uint8_t stop_bits = 1;
  bool parity_ok = true, stop_ok = true, is_break = false;
  double bit_time_s = 0.0;
};

class Sci : public Peripheral {
 public:
  explicit Sci(char name) : name_(name) { reset(); }
  const char* kind() const override { return "sci"; }
  uint16_t read(uint32_t off, const BusCtx& c) override;
  void write(uint32_t off, uint16_t v, const BusCtx& c) override;
  void reset() override;
  void advance(uint64_t ps) override;
  uint64_t ps_to_event() const override;
  void set_lspclk_hz(double hz) { lspclk_hz_ = hz; }
  double baud() const;
  // External side: a character arrives on SCIRXD.
  void receive(const SciFrame& f);
  std::function<void(const SciFrame&)> on_tx;      // character left SCITXD (frame complete)
  std::function<void()> on_rx_irq, on_tx_irq;      // pulses to PIE (9.x / 8.x)
  char name() const { return name_; }

 private:
  bool in_reset() const { return !(ctl1_ & 0x20); }         // SWRESET = 0
  bool fifo_on() const { return (fftx_ & 0x4000) && (fftx_ & 0x8000); }   // SCIFFENA & SCIRST
  unsigned char_bits() const { return (ccr_ & 7) + 1; }
  uint64_t frame_ps() const;
  void start_tx_if_idle();
  void update_irqs();
  void rx_char(uint16_t data, bool fe, bool pe);
  SciFrame make_frame(uint16_t data) const;

  char name_;
  uint16_t ccr_ = 0, ctl1_ = 0, hbaud_ = 0, lbaud_ = 0, ctl2_ = 0, rxst_ = 0;
  uint16_t rxbuf_ = 0, txbuf_ = 0, fftx_ = 0, ffrx_ = 0, ffct_ = 0, pri_ = 0;
  bool txbuf_full_ = false, shift_busy_ = false;
  uint16_t shift_data_ = 0;
  uint64_t shift_left_ps_ = 0;
  std::deque<uint16_t> txfifo_, rxfifo_;    // rx entries: data | FE<<15 | PE<<14
  double lspclk_hz_ = 2.5e6;
  bool txint_level_ = false, rxint_level_ = false;
};

// ------------------------------------------------------------------ watchdog
// WD frame 0x7000 (SCSR 0x22, WDCNTR 0x23, WDKEY 0x25, WDCR 0x29, WDWCR 0x2A).
// WDCLK = INTOSC1 / 512 / prescaler (WDCR.WDPS, 0 and 1 -> /1, n -> /2^(n-1)).
// Reset state: enabled. Counter overflow -> reset (or WDINT if SCSR.WDENINT).
class Watchdog : public RegBank16 {
 public:
  Watchdog();
  void reset() override;
  void advance(uint64_t ps) override;
  uint64_t ps_to_event() const override;
  void set_intosc1_hz(double hz) { osc_hz_ = hz; }
  bool enabled() const { return !(get(0x29) & 0x40); }
  std::function<void()> on_reset_request;     // watchdog reset (XRSn)
  std::function<void()> on_interrupt;         // WAKEINT
 private:
  double wdclk_hz() const;
  uint16_t cntr_ = 0;
  uint16_t key_state_ = 0;
  double phase_ = 0.0;
  double osc_hz_ = 10e6;
};

}  // namespace dt::soc::c2000
