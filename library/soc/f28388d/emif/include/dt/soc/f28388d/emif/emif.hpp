// SPDX-License-Identifier: Apache-2.0
// F2838x EMIF1 / EMIF2 controller, plain C++ (no SystemC), as C2000 peripherals.
//
//  Emif         register frame (EMIF1 0x47000, EMIF2 0x47800; dt::soc::c2000::Peripheral)
//               plus the CPU data path of the chip-select windows: cpu_access() is the
//               DeviceBase ExtMem hook (word address, 16-bit data). It decodes the chip
//               select, applies EMIFxCONFIG master select and access protection, runs
//               the asynchronous (CS2..CS4, ASYNC_CSx_CR / ASYNC_WCCR, extended wait,
//               timeout -> INT_RAW.AT) or SDRAM (CS0, SDRAM_CR/TR, open rows per bank,
//               TOTAL_SDRAM_AR/ACTR) cycle and returns how long it took in picoseconds.
//  EmifConfig   EMIFxCONFIG frame (EMIF1 0x5F4C0, EMIF2 0x5F4E0): LOCK, COMMIT, MSEL
//               (with key), ACCPROT0. EALLOW protected.
//  ExtDevice    what sits on a chip select: byte-addressed (CS window offset x 2), with
//               optional EMxWAIT cycles. SramDevice is a plain async SRAM / SDRAM array.
//               The EMIF16 FPGA bridge can be put behind a chip select through a device
//               that forwards to its TLM socket (README, "FPGA köprüsü").
// Assumptions: [EM-n] in DOGRULAMA_NOTLARI.md.
#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <map>
#include <string>
#include <vector>

#include "dt/obs/hub.hpp"
#include "dt/soc/c2000/periph.hpp"
#include "dt/soc/f28388d/emif/emif_regs.hpp"

namespace dt::soc::f28388d::emif {

using Ps = uint64_t;

class ExtDevice {
 public:
  virtual ~ExtDevice() = default;
  // `off` = byte offset inside the chip-select window (C28x word offset x 2).
  // `wait` = EMxWAIT cycles the device holds the access (honoured with CR.EW).
  virtual bool read(uint32_t off, uint8_t* d, unsigned n, unsigned& wait) = 0;
  virtual bool write(uint32_t off, const uint8_t* d, unsigned n, unsigned& wait) = 0;
  // Debugger view: no time, no side effects. false = nothing to show (open bus).
  virtual bool debug(uint32_t /*off*/, uint8_t* /*d*/, unsigned /*n*/, bool /*write*/) { return false; }
};

class SramDevice : public ExtDevice {
 public:
  explicit SramDevice(uint32_t bytes, unsigned wait_cycles = 0) : mem_(bytes, 0), wait_(wait_cycles) {}
  bool read(uint32_t off, uint8_t* d, unsigned n, unsigned& wait) override {
    for (unsigned k = 0; k < n; ++k) d[k] = mem_[(off + k) % mem_.size()];  // address lines wrap
    wait = wait_;
    return true;
  }
  bool write(uint32_t off, const uint8_t* d, unsigned n, unsigned& wait) override {
    for (unsigned k = 0; k < n; ++k) mem_[(off + k) % mem_.size()] = d[k];
    wait = wait_;
    return true;
  }
  bool debug(uint32_t off, uint8_t* d, unsigned n, bool write) override {
    for (unsigned k = 0; k < n; ++k) {
      uint8_t& m = mem_[(off + k) % mem_.size()];
      if (write) m = d[k]; else d[k] = m;
    }
    return true;
  }
  std::vector<uint8_t>& mem() { return mem_; }
  void set_wait(unsigned w) { wait_ = w; }
 private:
  std::vector<uint8_t> mem_;
  unsigned wait_;
};

enum class Master : uint8_t { Cpu1, Cpu2, Dma1, Dma2 };

struct Config {
  unsigned index = 1;            // 1 = EMIF1, 2 = EMIF2
  double emif_clk_hz = 100e6;    // EMxCLK: SYSCLK 200 MHz / 2 (PERCLKDIVSEL.EMIFxCLKDIV) [C2KW examples]
  bool cs0_window_at_0x200000 = false;  // EMIF1 0x200000..0x2FFFFF reaches CS0 instead of CS2 [EM-2]
};

class Emif : public dt::soc::c2000::Peripheral {
 public:
  explicit Emif(const Config& cfg = Config{});
  const char* kind() const override { return cfg_.index == 2 ? "emif2" : "emif1"; }

  // ---- register frame (word offsets, 16-bit accesses) ----------------------------------
  uint16_t read(uint32_t off, const dt::soc::c2000::BusCtx& c) override;
  void write(uint32_t off, uint16_t v, const dt::soc::c2000::BusCtx& c) override;
  void reset() override;
  uint32_t reg32(uint32_t off) const;          // whole register (tests, bridge wiring)

  // ---- chip-select data path ------------------------------------------------------------
  void attach(unsigned cs, ExtDevice* dev) { dev_[cs & 7] = dev; }
  // DeviceBase ExtMem: true = access completed (also when nothing answered: open bus 0xFFFF).
  bool cpu_access(uint32_t waddr, uint16_t& v, bool write, Master m = Master::Cpu1, bool fetch = false,
                  Ps* cost_ps = nullptr);
  // Debugger access (no protection, no time, no side effects): reads 0xFFFF when nothing answers.
  bool debug_access(uint32_t waddr, uint16_t& v, bool write);
  bool in_window(uint32_t waddr) const;
  // C28x word address of the first window of a chip select (0 = none).
  uint32_t cs_base(unsigned cs) const;
  const std::vector<Window>& windows() const { return windows_; }

  // ---- EMIF16 bridge / board wiring ------------------------------------------------------
  uint32_t cs_cr(unsigned cs) const { return cs >= 2 && cs <= 4 ? cs_cr_[cs - 2] : 0; }
  uint32_t wccr() const { return wccr_; }
  std::function<void(unsigned cs, uint32_t cs_cr, uint32_t wccr)> on_async_config;  // CS_CR / WCCR changed
  void async_timeout_pulse() { raise(INT_AT); }  // bridge `at_pulse` -> INT_RAW.AT
  void wait_rise() { raise(1u << INT_WR_S); }    // rising edge on EMxWAIT -> INT_RAW.WR
  // Where the events go. Unset: publisher() (dt::obs::Hub, source emif1/emif2). Set: the chip
  // model reports them with its own source and clock; `trace` then enables emif_access.
  std::function<void(const std::string& type, std::map<std::string, std::string> d, dt::obs::Level l)> on_event;
  std::function<bool()> trace;
  std::function<void(bool)> on_irq;              // INT_MSK != 0 (no PIE line in C2000Ware, EM-6)
  void set_emif_clk_hz(double hz) { clk_hz_ = hz; }
  double emif_clk_hz() const { return clk_hz_; }

  // ---- master select / protection (set by EmifConfig) ---------------------------------
  void set_msel(uint32_t m) { msel_ = m & 3; }
  void set_accprot(uint32_t p) { accprot_ = p & 7; }
  // May this CPU (or its DMA) write EMIF registers and chip-select windows? EMIF1: CPU1 unless
  // CPU2 grabbed it (EMIF1MSEL); EMIF2: CPU1 [EM-4, EM-8].
  bool owns(Master m) const;
  uint32_t msel() const { return msel_; }
  uint32_t accprot() const { return accprot_; }
  uint64_t violations() const { return violations_; }

  uint64_t accesses() const { return n_access_; }
  dt::obs::Publisher& publisher() { return pub_; }
  void set_time_s(double t) { now_s_ = t; }      // event timestamps (owner's clock)

 private:
  struct Decoded { unsigned cs = 0; uint32_t off_bytes = 0; bool ok = false; };
  Decoded decode(uint32_t waddr) const;
  bool allowed(Master m, bool write, bool fetch, uint32_t waddr);
  Ps async_cycle(unsigned cs, uint32_t off, uint8_t* d, unsigned n, bool write);
  Ps sdram_cycle(uint32_t off, uint8_t* d, unsigned n, bool write);
  void write32(uint32_t off, uint32_t v, uint32_t mask, bool high_half);
  void raise(uint32_t bits);
  void update_irq();
  void emit(const std::string& type, std::map<std::string, std::string> d, dt::obs::Level l = dt::obs::Level::Info);

  Config cfg_;
  double clk_hz_;
  std::vector<Window> windows_;
  std::array<ExtDevice*, 8> dev_{};
  uint32_t wccr_ = async::kWccrReset, sdram_cr_ = RESET_SDRAM_CR, sdram_rcr_ = RESET_SDRAM_RCR;
  uint32_t cs_cr_[3] = {async::kCsCrReset, async::kCsCrReset, async::kCsCrReset};
  uint32_t sdram_tr_ = RESET_SDRAM_TR, ext_tmng_ = RESET_SDR_EXT_TMNG, sdram_ar_ = 0, sdram_actr_ = 0;
  uint32_t int_raw_ = 0, int_mask_ = 0;
  uint32_t msel_ = MSEL_CPU1_NG, accprot_ = 0;
  bool irq_ = false;
  bool sdram_init_ = false;
  std::array<int64_t, 4> open_row_{{-1, -1, -1, -1}};
  int last_dir_ = -1;    // -1 none, 0 read, 1 write (turnaround)
  int last_cs_ = -1;
  uint64_t n_access_ = 0, violations_ = 0;
  std::array<bool, 8> reported_open_{};
  double now_s_ = 0;
  dt::obs::Publisher pub_;
};

class EmifConfig : public dt::soc::c2000::Peripheral {
 public:
  explicit EmifConfig(Emif& e) : emif_(e) {}
  const char* kind() const override { return emif_.kind()[4] == '2' ? "emif2config" : "emif1config"; }
  uint16_t read(uint32_t off, const dt::soc::c2000::BusCtx& c) override;
  void write(uint32_t off, uint16_t v, const dt::soc::c2000::BusCtx& c) override;
  void reset() override;
  // Which CPU writes (MSEL grab rules [EM-4]); the device sets it before CPU2 accesses.
  void set_writer(Master m) { writer_ = m; }
  std::function<void(const std::string& reg)> on_protected_write;

 private:
  Emif& emif_;
  uint32_t lock_ = 0, commit_ = 0, msel_lo_ = 0;
  bool msel_lo_valid_ = false;
  Master writer_ = Master::Cpu1;
};

// ---- one CPU's bus frames of an EMIF that both C28x CPUs see (EMIF1) ------------------------
// Registers: every CPU reads them; writes reach the EMIF only from the CPU that holds it [EM-8].
class EmifRegsPort : public dt::soc::c2000::Peripheral {
 public:
  EmifRegsPort(Emif& e, Master m) : e_(e), m_(m) {}
  const char* kind() const override { return e_.kind(); }
  uint16_t read(uint32_t off, const dt::soc::c2000::BusCtx& c) override { return e_.read(off, c); }
  void write(uint32_t off, uint16_t v, const dt::soc::c2000::BusCtx& c) override {
    if (c.debug || e_.owns(m_)) e_.write(off, v, c);
    else if (on_denied) on_denied();
  }
  std::function<void()> on_denied;
 private:
  Emif& e_;
  Master m_;
};

// EMIFxCONFIG: EMIF1MSEL depends on which CPU writes it [EM-4].
class EmifConfigPort : public dt::soc::c2000::Peripheral {
 public:
  EmifConfigPort(EmifConfig& c, Master m) : c_(c), m_(m) {}
  const char* kind() const override { return c_.kind(); }
  uint16_t read(uint32_t off, const dt::soc::c2000::BusCtx& c) override { return c_.read(off, c); }
  void write(uint32_t off, uint16_t v, const dt::soc::c2000::BusCtx& c) override {
    c_.set_writer(m_);
    c_.on_protected_write = on_protected_write;
    c_.write(off, v, c);
  }
  std::function<void(const std::string& reg)> on_protected_write;
 private:
  EmifConfig& c_;
  Master m_;
};

}  // namespace dt::soc::f28388d::emif
