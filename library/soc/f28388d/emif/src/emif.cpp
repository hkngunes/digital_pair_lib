// SPDX-License-Identifier: Apache-2.0
#include "dt/soc/f28388d/emif/emif.hpp"

#include <algorithm>
#include <cstdio>

namespace dt::soc::f28388d::emif {

namespace {
std::string hex(uint32_t v, int digits = 8) {
  char b[16];
  std::snprintf(b, sizeof b, "0x%0*X", digits, v);
  return b;
}
const char* master_name(Master m) {
  switch (m) { case Master::Cpu1: return "cpu1"; case Master::Cpu2: return "cpu2";
               case Master::Dma1: return "dma1"; case Master::Dma2: return "dma2"; }
  return "?";
}
}  // namespace

Emif::Emif(const Config& cfg) : cfg_(cfg), clk_hz_(cfg.emif_clk_hz), pub_(cfg.index == 2 ? "emif2" : "emif1") {
  if (cfg_.index == 2) {
    windows_.assign(std::begin(kEmif2Windows), std::end(kEmif2Windows));
  } else {
    windows_.assign(std::begin(kEmif1Windows), std::end(kEmif1Windows));
    if (cfg_.cs0_window_at_0x200000) windows_[2].cs = 0;
  }
}

void Emif::emit(const std::string& type, std::map<std::string, std::string> d, dt::obs::Level l) {
  if (on_event) { on_event(type, std::move(d), l); return; }
  if (pub_.enabled(l)) pub_.emit(now_s_, type, std::move(d), l);
}

bool Emif::owns(Master m) const {
  const bool cpu2_side = m == Master::Cpu2 || m == Master::Dma2;
  if (cfg_.index == 2) return !cpu2_side;
  return cpu2_side == (msel_ == MSEL_CPU2_G);
}

void Emif::reset() {
  wccr_ = async::kWccrReset;
  sdram_cr_ = RESET_SDRAM_CR; sdram_rcr_ = RESET_SDRAM_RCR; sdram_tr_ = RESET_SDRAM_TR; ext_tmng_ = RESET_SDR_EXT_TMNG;
  for (auto& c : cs_cr_) c = async::kCsCrReset;
  sdram_ar_ = sdram_actr_ = 0;
  int_raw_ = int_mask_ = 0;
  sdram_init_ = false;
  open_row_ = {{-1, -1, -1, -1}};
  last_dir_ = last_cs_ = -1;
  reported_open_ = {};
  update_irq();
}

uint32_t Emif::reg32(uint32_t off) const {
  switch (off & ~1u) {
    case RCSR: return RESET_RCSR;
    case ASYNC_WCCR: return wccr_;
    case SDRAM_CR: return sdram_cr_ & ~SDCR_BIT_11_9_LOCK;  // the lock bit reads 0 [EM-1]
    case SDRAM_RCR: return sdram_rcr_;
    case ASYNC_CS2_CR: return cs_cr_[0];
    case ASYNC_CS3_CR: return cs_cr_[1];
    case ASYNC_CS4_CR: return cs_cr_[2];
    case SDRAM_TR: return sdram_tr_;
    case TOTAL_SDRAM_AR: return sdram_ar_;
    case TOTAL_SDRAM_ACTR: return sdram_actr_;
    case SDR_EXT_TMNG: return ext_tmng_;
    case INT_RAW: return int_raw_;
    case INT_MSK: return int_raw_ & int_mask_;
    case INT_MSK_SET: case INT_MSK_CLR: return int_mask_;
    default: return 0;
  }
}

uint16_t Emif::read(uint32_t off, const dt::soc::c2000::BusCtx&) {
  const uint32_t v = reg32(off);
  return uint16_t((off & 1) ? v >> 16 : v);
}

void Emif::write(uint32_t off, uint16_t v, const dt::soc::c2000::BusCtx& c) {
  if (c.debug) return;
  const bool hi = off & 1;
  write32(off & ~1u, hi ? uint32_t(v) << 16 : v, hi ? 0xFFFF0000u : 0xFFFFu, hi);
}

void Emif::write32(uint32_t off, uint32_t v, uint32_t m, bool hi) {
  auto merge = [v, m](uint32_t cur, uint32_t wmask) { return (cur & ~(m & wmask)) | (v & m & wmask); };
  auto async_changed = [this](unsigned cs) {
    if (on_async_config) on_async_config(cs, cs_cr_[cs - 2], wccr_);
  };
  switch (off) {
    case ASYNC_WCCR:
      wccr_ = merge(wccr_, async::WCCR_MAX_EXT_WAIT_M | async::WCCR_WP0);
      for (unsigned cs = 2; cs <= 4; ++cs) async_changed(cs);
      return;
    case ASYNC_CS2_CR: case ASYNC_CS3_CR: case ASYNC_CS4_CR: {
      const unsigned cs = 2 + (off - ASYNC_CS2_CR) / 2;
      if (cfg_.index == 2 && cs != 2) return;  // EMIF2 has CS2 only
      cs_cr_[cs - 2] = merge(cs_cr_[cs - 2], 0xFFFFFFFFu);
      const unsigned asize = cs_cr_[cs - 2] & async::CR_ASIZE_M;
      if (asize == 3 || (cfg_.index == 2 && asize == 2))
        emit("invalid_data_width", {{"cs", std::to_string(cs)}, {"asize", std::to_string(asize)}}, dt::obs::Level::Warn);
      async_changed(cs);
      return;
    }
    case SDRAM_CR: {
      uint32_t wm = SDCR_WMASK;
      if (!hi && !(v & SDCR_BIT_11_9_LOCK)) wm &= ~SDCR_CL_M;  // CAS latency only with BIT_11_9_LOCK [C2KW emif.h]
      const uint32_t old = sdram_cr_;
      sdram_cr_ = merge(sdram_cr_, wm);
      if ((sdram_cr_ ^ old) & SDCR_SR) emit(sdram_cr_ & SDCR_SR ? "sdram_self_refresh_enter" : "sdram_self_refresh_exit", {});
      if ((sdram_cr_ ^ old) & SDCR_PD) emit(sdram_cr_ & SDCR_PD ? "sdram_power_down_enter" : "sdram_power_down_exit", {});
      if (hi) {  // complete 32-bit write: the EMIF runs the SDRAM initialisation sequence [EM-3]
        sdram_init_ = true;
        open_row_ = {{-1, -1, -1, -1}};
        emit("sdram_init", {{"sdram_cr", hex(sdram_cr_)}});
      }
      return;
    }
    case SDRAM_RCR: sdram_rcr_ = merge(sdram_rcr_, 0x1FFF); return;
    case SDRAM_TR: sdram_tr_ = merge(sdram_tr_, SDTR_WMASK); return;
    case SDR_EXT_TMNG: ext_tmng_ = merge(ext_tmng_, 0x1F); return;
    case INT_RAW: int_raw_ &= ~(v & m & INT_ALL); update_irq(); return;
    case INT_MSK: int_raw_ &= ~(v & m & INT_ALL & int_mask_); update_irq(); return;  // [EM-7]
    case INT_MSK_SET: int_mask_ |= v & m & INT_ALL; update_irq(); return;
    case INT_MSK_CLR: int_mask_ &= ~(v & m & INT_ALL); update_irq(); return;
    default: return;  // RCSR, TOTAL_SDRAM_* read only
  }
}

void Emif::raise(uint32_t bits) {
  int_raw_ |= bits & INT_ALL;
  update_irq();
}

void Emif::update_irq() {
  const bool lvl = (int_raw_ & int_mask_) != 0;
  if (lvl == irq_) return;
  irq_ = lvl;
  emit("irq_change", {{"level", lvl ? "1" : "0"}}, dt::obs::Level::Debug);
  if (on_irq) on_irq(lvl);
}

// ---------------------------------------------------------------------------------
bool Emif::in_window(uint32_t a) const {
  for (const auto& w : windows_) if (a - w.base < w.words) return true;
  return false;
}

Emif::Decoded Emif::decode(uint32_t a) const {
  Decoded d;
  for (const auto& w : windows_) {
    if (a - w.base >= w.words) continue;
    d.ok = true;
    d.cs = w.cs;
    uint32_t base = w.base;
    // EMIF1 CS2 is one 2M-word window 0x100000..0x2FFFFF unless 0x200000 maps CS0 [EM-2].
    if (cfg_.index == 1 && w.cs == 2 && w.base == 0x00200000u) base = 0x00100000u;
    d.off_bytes = (a - base) * 2u;
    return d;
  }
  return d;
}

bool Emif::allowed(Master m, bool write, bool fetch, uint32_t a) {
  const char* why = nullptr;
  const bool cpu2_side = m == Master::Cpu2 || m == Master::Dma2;
  if (cfg_.index == 2) {
    if (cpu2_side) why = "EMIF2 belongs to CPU1";
  } else if (write && !owns(m)) {   // the CPU that does not hold EMIF1 may read it, not write it [EM-8]
    why = cpu2_side ? "EMIF1 not grabbed by CPU2 (MSEL)" : "EMIF1 grabbed by CPU2";
  }
  if (!why) {
    const bool dma = m == Master::Dma1 || m == Master::Dma2;
    if (fetch && (accprot_ & ACCPROT_FETCH)) why = "fetch protection";
    else if (write && !dma && (accprot_ & ACCPROT_CPUWR)) why = "CPU write protection";
    else if (write && dma && (accprot_ & ACCPROT_DMAWR)) why = "DMA write protection";
  }
  if (!why) return true;
  ++violations_;
  emit("emif_access_violation", {{"address", hex(a)}, {"master", master_name(m)}, {"write", write ? "1" : "0"},
                                 {"reason", why}}, dt::obs::Level::Warn);
  return false;
}

bool Emif::cpu_access(uint32_t waddr, uint16_t& v, bool write, Master m, bool fetch, Ps* cost) {
  if (cost) *cost = 0;
  const Decoded d = decode(waddr);
  if (!d.ok) return false;
  if (!allowed(m, write, fetch, waddr)) {
    if (!write) v = 0;  // [EM-5]
    return true;
  }
  ++n_access_;
  uint8_t b[2] = {uint8_t(v), uint8_t(v >> 8)};
  const Ps t = d.cs == 0 ? sdram_cycle(d.off_bytes, b, 2, write) : async_cycle(d.cs, d.off_bytes, b, 2, write);
  if (!write) v = uint16_t(b[0] | (b[1] << 8));
  if (cost) *cost = t;
  if (on_event ? (trace && trace()) : pub_.enabled(dt::obs::Level::Trace))
    emit("emif_access", {{"cs", std::to_string(d.cs)}, {"offset", hex(d.off_bytes)}, {"write", write ? "1" : "0"},
                         {"value", hex(v, 4)}, {"ps", std::to_string(t)}}, dt::obs::Level::Trace);
  return true;
}

uint32_t Emif::cs_base(unsigned cs) const {
  for (const auto& w : windows_) if (w.cs == cs) return w.base;
  return 0;
}

bool Emif::debug_access(uint32_t waddr, uint16_t& v, bool write) {
  const Decoded d = decode(waddr);
  if (!d.ok) return false;
  uint8_t b[2] = {uint8_t(v), uint8_t(v >> 8)};
  const bool ok = dev_[d.cs] && dev_[d.cs]->debug(d.off_bytes, b, 2, write);
  if (!write) v = ok ? uint16_t(b[0] | (b[1] << 8)) : 0xFFFF;
  return true;
}

Ps Emif::async_cycle(unsigned cs, uint32_t off, uint8_t* d, unsigned n, bool write) {
  const async::AsyncCsConfig c = async::AsyncCsConfig::decode(cs_cr_[cs - 2]);
  const async::WaitConfig w = async::WaitConfig::decode(wccr_);
  unsigned width = 2;
  if (c.asize == async::DataWidth::Bits8) width = 1;
  else if (c.asize == async::DataWidth::Bits32 && cfg_.index == 1) width = 4;
  const unsigned bus_cycles = width >= n ? 1 : (n + width - 1) / width;  // 32-bit bus: byte enables
  unsigned wait = 0;
  ExtDevice* dev = dev_[cs];
  bool ok = false;
  if (dev) ok = write ? dev->write(off, d, n, wait) : dev->read(off, d, n, wait);
  if (!dev || !ok) {
    if (!write) d[0] = d[1] = 0xFF;  // nothing drives the bus [EM-5]
    if (!reported_open_[cs]) {
      reported_open_[cs] = true;
      emit("emif_open_bus", {{"cs", std::to_string(cs)}, {"offset", hex(off)}}, dt::obs::Level::Warn);
    }
  }
  uint64_t cycles = uint64_t(bus_cycles) * (write ? c.write_cycles() : c.read_cycles());
  if (wait) {
    if (!c.ew) {
      emit("emif_wait_ignored", {{"cs", std::to_string(cs)}, {"wait_cycles", std::to_string(wait)}}, dt::obs::Level::Debug);
    } else if (wait > w.timeout_cycles()) {
      cycles += w.timeout_cycles();
      raise(INT_AT);
      emit("emif_timeout", {{"cs", std::to_string(cs)}, {"offset", hex(off)}}, dt::obs::Level::Warn);
    } else {
      cycles += wait;
    }
  }
  const int dir = write ? 1 : 0;
  if (last_dir_ >= 0 && (last_dir_ != dir || last_cs_ != int(cs))) cycles += c.turnaround_cycles();
  last_dir_ = dir;
  last_cs_ = int(cs);
  return clk_hz_ > 0 ? Ps(double(cycles) * 1e12 / clk_hz_ + 0.5) : 0;
}

Ps Emif::sdram_cycle(uint32_t off, uint8_t* d, unsigned n, bool write) {
  if (!sdram_init_ && !reported_open_[7]) {
    reported_open_[7] = true;
    emit("sdram_not_initialised", {{"offset", hex(off)}}, dt::obs::Level::Warn);
  }
  const unsigned width = (cfg_.index == 2 || (sdram_cr_ & SDCR_NM)) ? 2 : 4;
  const unsigned colbits = 8 + (sdram_cr_ & SDCR_PAGESIZE_M);
  const unsigned bankbits = std::min(2u, (sdram_cr_ & SDCR_IBANK_M) >> SDCR_IBANK_S);
  const uint32_t word = off / width;
  const unsigned bank = (word >> colbits) & ((1u << bankbits) - 1);
  const int64_t row = word >> (colbits + bankbits);
  const unsigned t_rp = ((sdram_tr_ >> SDTR_T_RP_S) & 7) + 1, t_rcd = ((sdram_tr_ >> SDTR_T_RCD_S) & 7) + 1;
  const unsigned t_wr = ((sdram_tr_ >> SDTR_T_WR_S) & 7) + 1, cl = (sdram_cr_ & SDCR_CL_M) >> SDCR_CL_S;
  uint64_t cycles = write ? t_wr : cl + 1;
  if (open_row_[bank] != row) {
    cycles += t_rcd + (open_row_[bank] >= 0 ? t_rp : 0);  // precharge the old row, activate the new one
    open_row_[bank] = row;
    ++sdram_actr_;
  }
  if (sdram_cr_ & SDCR_SR) cycles += (ext_tmng_ & 0x1F) + 1;  // leave self refresh for the access [EM-3]
  if (sdram_cr_ & SDCR_PD) cycles += 1;
  ++sdram_ar_;
  unsigned wait = 0;
  ExtDevice* dev = dev_[0];
  const bool ok = dev && (write ? dev->write(off, d, n, wait) : dev->read(off, d, n, wait));
  if (!ok && !write) d[0] = d[1] = 0xFF;
  if (!ok && !reported_open_[0]) {
    reported_open_[0] = true;
    emit("emif_open_bus", {{"cs", "0"}, {"offset", hex(off)}}, dt::obs::Level::Warn);
  }
  last_dir_ = write ? 1 : 0;
  last_cs_ = 0;
  return clk_hz_ > 0 ? Ps(double(cycles) * 1e12 / clk_hz_ + 0.5) : 0;
}

// ---------------------------------------------------------------------------------
void EmifConfig::reset() {
  lock_ = commit_ = 0;
  msel_lo_valid_ = false;
  emif_.set_msel(MSEL_CPU1_NG);
  emif_.set_accprot(0);
}

uint16_t EmifConfig::read(uint32_t off, const dt::soc::c2000::BusCtx&) {
  switch (off) {
    case CFG_LOCK: return uint16_t(lock_);
    case CFG_COMMIT: return uint16_t(commit_);
    case CFG_MSEL: return uint16_t(emif_.kind()[4] == '2' ? 0 : emif_.msel());  // key reads 0
    case CFG_ACCPROT0: return uint16_t(emif_.accprot());
    default: return 0;
  }
}

void EmifConfig::write(uint32_t off, uint16_t v, const dt::soc::c2000::BusCtx& c) {
  const bool emif2 = emif_.kind()[4] == '2';
  auto name = [off]() -> std::string {
    switch (off) { case CFG_LOCK: return "EMIFxLOCK"; case CFG_COMMIT: return "EMIFxCOMMIT";
                   case CFG_MSEL: case CFG_MSEL + 1: return "EMIF1MSEL"; case CFG_ACCPROT0: return "EMIFxACCPROT0"; }
    return "reserved";
  };
  if (!c.eallow && !c.debug) {  // MEMCFG registers are EALLOW protected
    if (on_protected_write) on_protected_write(name());
    return;
  }
  // [EM-4] COMMIT freezes ACCPROT0 and MSEL; LOCK freezes COMMIT (C2000Ware EMIF examples).
  switch (off) {
    case CFG_LOCK: lock_ = v & 1u; return;
    case CFG_COMMIT: if (!lock_) commit_ = v & 1u; return;
    case CFG_ACCPROT0: if (!commit_) emif_.set_accprot(v & (emif2 ? 0x3u : 0x7u)); return;
    case CFG_MSEL:
      if (emif2) return;
      msel_lo_ = v;
      msel_lo_valid_ = true;
      return;
    case CFG_MSEL + 1: {
      if (emif2 || !msel_lo_valid_) return;
      msel_lo_valid_ = false;
      const uint32_t val = (uint32_t(v) << 16) | msel_lo_;
      if ((val & 0xFFFFFFF0u) != kMselKey || commit_) return;
      const uint32_t want = val & 3u, cur = emif_.msel();
      const bool cpu2 = writer_ == Master::Cpu2 || writer_ == Master::Dma2;
      // A CPU may only grab or release for itself, and only while the other CPU has not grabbed it.
      const bool ok = cpu2 ? (cur != MSEL_CPU1_G && (want == MSEL_CPU2_G || want == MSEL_CPU1_NG))
                           : (cur != MSEL_CPU2_G && want != MSEL_CPU2_G);
      if (ok) emif_.set_msel(want);
      return;
    }
    default: return;
  }
}

}  // namespace dt::soc::f28388d::emif
