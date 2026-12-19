// SPDX-License-Identifier: Apache-2.0
// TM4C123GH6PM micro-DMA controller behaviour, plain C++ (no SystemC).
//
// 32 channels, channel control table in system memory (DMACTLBASE, 1 KiB aligned; primary
// structures at +16*ch, alternate at +0x200+16*ch), modes stop/basic/auto/ping-pong/
// memory scatter-gather/peripheral scatter-gather, two priority levels (PRIOSET, then lower
// channel number wins), arbitration every 2^ARBSIZE transfers, burst (req) and single
// (sreq) requests, USEBURST, REQMASK, software requests (SWREQ), channel mapping (CHMAPn,
// legacy CHASGN), completion status (CHIS) and bus-error status (ERRCLR).
//
// The controller is a bus initiator: control structures and data are read/written through
// the mem_read / mem_write callbacks (the SystemC wrapper sends them to the BusRouter, so
// the CPU sees the control words the uDMA wrote back, exactly as TivaWare expects).
//
// Request convention (library/common/PROPOSALS_udma_hib.md, R1..R6): per source a burst
// request and a single request line, each a level or a pulse; a rising edge is latched as
// pending, a high level keeps requesting at every arbitration. Completion of a peripheral
// channel pulses that source's done line; a software channel pulses the uDMA software
// interrupt (NVIC 46). A bus error disables the channel and holds the error interrupt
// (NVIC 47) until ERRCLR is written.
//
// Time is in picoseconds. step() performs one arbitration (up to 2^R transfers of one
// channel) and returns how long it took; the wrapper waits that long before the next one.
#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <string>

#include "dt/obs/hub.hpp"
#include "dt/soc/tm4c123/udma/udma_regs.hpp"

namespace dt::soc::tm4c123::udma {

using Ps = uint64_t;
inline Ps to_ps(double s) { return s <= 0 ? 0 : static_cast<Ps>(s * 1e12 + 0.5); }
inline double to_s(Ps p) { return static_cast<double>(p) * 1e-12; }

struct Config {
  double clk_hz = 16e6;              // system clock (PIOSC after reset) while clk_hz is unbound
  unsigned arb_overhead_cycles = 4;  // per arbitration besides the bus accesses [D-9]
  unsigned element_cycles = 1;       // per transferred element besides the bus accesses [D-9]
  uint32_t waitstat_reset = 0x03C3CF00;  // DMAWAITSTAT value [D-7]
};

struct StepResult {
  bool did = false;  // an arbitration was performed
  int channel = -1;
  unsigned transfers = 0;
  Ps duration = 0;   // bus delays + modelled cycles (>= 1 clock cycle when did)
};

class Core {
 public:
  explicit Core(const Config& cfg = Config{});
  dt::obs::Publisher& publisher() { return pub_; }
  const Config& config() const { return cfg_; }

  void reset();
  void set_clk_hz(double hz) { clk_hz_ = hz; }
  double clk_hz() const { return clk_hz_; }

  // ---- registers (offsets in the 4 KiB window) -----------------------------------------
  bool has_register(uint32_t off) const;
  uint32_t read(uint32_t off, Ps now);
  uint32_t peek(uint32_t off) const;
  void write(uint32_t off, uint32_t value, Ps now);

  // ---- request inputs (source index, see udma_regs.hpp) --------------------------------
  void set_burst_request(unsigned src, bool level);   // rising edge latched as pending
  void set_single_request(unsigned src, bool level);
  void pulse_burst_request(unsigned src) { set_burst_request(src, true); set_burst_request(src, false); }
  void pulse_single_request(unsigned src) { set_single_request(src, true); set_single_request(src, false); }

  // ---- engine ----------------------------------------------------------------------------
  bool has_work() const;            // master enabled and some channel requesting (or running auto)
  StepResult step(Ps now);          // one arbitration; no-op if !has_work()

  // Bus initiator (required for transfers). size = 1, 2 or 4 bytes. delay += access time.
  // Return false on a bus error (any non-OK TLM response).
  std::function<bool(uint32_t addr, unsigned size, uint32_t& value, Ps& delay)> mem_read;
  std::function<bool(uint32_t addr, unsigned size, uint32_t value, Ps& delay)> mem_write;

  // Outputs (time = the moment the completion happens: now + accumulated delay).
  std::function<void(unsigned src, Ps at)> on_done;      // peripheral channel complete (pulse)
  std::function<void(unsigned ch, Ps at)> on_sw_done;    // software channel complete -> NVIC 46 (pulse)
  std::function<void(bool level, Ps at)> on_error_irq;   // NVIC 47 level

  // ---- inspection (tests, observability) ---------------------------------------------
  bool master_enabled() const { return masten_; }
  uint32_t ctlbase() const { return ctlbase_; }
  uint32_t enabled() const { return ena_; }
  uint32_t alt() const { return alt_; }
  uint32_t useburst() const { return useburst_; }
  uint32_t chis() const { return chis_; }
  bool error() const { return err_; }
  int source_of(unsigned ch) const;             // current mapping, kSoftware if none
  unsigned encoding_of(unsigned ch) const { return (map_[ch / 8] >> ((ch % 8) * 4)) & 0xF; }
  uint64_t transfers_done() const { return xfers_; }
  bool burst_pending(unsigned src) const { return breq_pend_[src]; }

 private:
  enum class Kind { None, Software, Burst, Single, Continue };
  Kind request_of(unsigned ch) const;
  int pick(Kind& kind) const;
  void complete(unsigned ch, Ps at);
  void bus_error(unsigned ch, uint32_t addr, Ps at);
  Ps cycles(uint64_t n) const;
  uint32_t struct_addr(unsigned ch, bool alt) const { return ctlbase_ + (alt ? ALT_OFFSET : 0) + ch * 16; }

  Config cfg_;
  double clk_hz_;
  dt::obs::Publisher pub_;

  bool masten_ = false, err_ = false;
  uint32_t ctlbase_ = 0, useburst_ = 0, reqmask_ = 0, ena_ = 0, alt_ = 0, prio_ = 0, chis_ = 0,
           swreq_ = 0;
  uint32_t map_[4] = {};
  uint32_t running_ = 0;   // auto / memory scatter-gather cycle in progress (needs no new request)
  uint32_t sg_go_ = 0;     // peripheral scatter-gather: alternate task follows the copy at once [D-5]
  std::array<bool, kNumSources> breq_lvl_{}, breq_pend_{}, sreq_lvl_{}, sreq_pend_{};
  uint64_t xfers_ = 0;
};

}  // namespace dt::soc::tm4c123::udma
