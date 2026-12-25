// SPDX-License-Identifier: Apache-2.0
// TM4C123GH6PM System Control core model. See sysctl_core.hpp and
// VERI_SAYFASI_NOTLARI.md (sources [SVD]/[TW]/[DS]/[UG] and assumptions A-n).
#include "dt/soc/tm4c123/sysctl/sysctl_core.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>

namespace dt::soc::tm4c123::sysctl {

using namespace bits;
using dt::obs::Level;

namespace {
std::string hex32(uint32_t v) {
  char b[16];
  std::snprintf(b, sizeof b, "0x%08X", v);
  return b;
}
std::string num(double v) {
  char b[32];
  std::snprintf(b, sizeof b, "%.6g", v);
  return b;
}
inline bool bit(uint32_t v, unsigned b) { return (v >> b) & 1u; }
}  // namespace

// The TM4C123 PLL runs its VCO at 400 MHz. MINT/MFRAC/N/Q are chosen by the
// hardware from RCC.XTAL and are read-only (PLLFREQ0/1) [DS 5.2.5].
// fVCO = fXTAL / ((Q+1)(N+1)) * (MINT + MFRAC/1024)  [TW SysCtlClockGet uses the same formula].
// The 16 MHz values (MINT=50, N=1) match the LaunchPad; the rule used for the
// other crystals (N = ceil(fXTAL/8 MHz) - 1) is assumption A-6.
PllParams pll_params_for_xtal(uint32_t xtal) {
  PllParams p;
  if (xtal < kXtalMinPll || xtal > kXtalMaxPll) return p;
  const double fx = kXtalHz[xtal];
  const unsigned n = static_cast<unsigned>(std::ceil(fx / 8e6)) - 1u;
  const double fin = fx / (n + 1);
  const double mdiv = 400e6 / fin;
  unsigned mint = static_cast<unsigned>(std::floor(mdiv));
  unsigned mfrac = static_cast<unsigned>(std::lround((mdiv - mint) * 1024.0));
  if (mfrac >= 1024) { ++mint; mfrac -= 1024; }
  p.mint = mint; p.mfrac = mfrac; p.n = n; p.q = 0; p.valid = true;
  return p;
}

Core::Core(const Config& cfg) : cfg_(cfg) {
  for (auto& row : ready_at_) row.fill(kNever);
  reset_registers();
  resc_ = cfg_.resc_after_por;
  update(0.0);
}

// ---------------------------------------------------------------------------------
// Register map
// ---------------------------------------------------------------------------------
namespace {
struct Named { uint32_t off; const char* name; };
constexpr Named kFixed[] = {
    {reg::DID0, "DID0"}, {reg::DID1, "DID1"}, {reg::DC0, "DC0"}, {reg::DC1, "DC1"},
    {reg::DC2, "DC2"}, {reg::DC3, "DC3"}, {reg::DC4, "DC4"}, {reg::DC5, "DC5"},
    {reg::DC6, "DC6"}, {reg::DC7, "DC7"}, {reg::DC8, "DC8"}, {reg::PBORCTL, "PBORCTL"},
    {reg::SRCR0, "SRCR0"}, {reg::SRCR1, "SRCR1"}, {reg::SRCR2, "SRCR2"}, {reg::RIS, "RIS"},
    {reg::IMC, "IMC"}, {reg::MISC, "MISC"}, {reg::RESC, "RESC"}, {reg::RCC, "RCC"},
    {reg::GPIOHBCTL, "GPIOHBCTL"}, {reg::RCC2, "RCC2"}, {reg::MOSCCTL, "MOSCCTL"},
    {reg::RCGC0, "RCGC0"}, {reg::RCGC1, "RCGC1"}, {reg::RCGC2, "RCGC2"},
    {reg::SCGC0, "SCGC0"}, {reg::SCGC1, "SCGC1"}, {reg::SCGC2, "SCGC2"},
    {reg::DCGC0, "DCGC0"}, {reg::DCGC1, "DCGC1"}, {reg::DCGC2, "DCGC2"},
    {reg::DSLPCLKCFG, "DSLPCLKCFG"}, {reg::SYSPROP, "SYSPROP"}, {reg::PIOSCCAL, "PIOSCCAL"},
    {reg::PIOSCSTAT, "PIOSCSTAT"}, {reg::PLLFREQ0, "PLLFREQ0"}, {reg::PLLFREQ1, "PLLFREQ1"},
    {reg::PLLSTAT, "PLLSTAT"}, {reg::SLPPWRCFG, "SLPPWRCFG"}, {reg::DSLPPWRCFG, "DSLPPWRCFG"},
    {reg::DC9, "DC9"}, {reg::NVMSTAT, "NVMSTAT"}, {reg::LDOSPCTL, "LDOSPCTL"},
    {reg::LDODPCTL, "LDODPCTL"}};
struct Block { uint32_t base; const char* prefix; };
constexpr Block kBlocks[] = {{reg::PP_BASE, "PP"}, {reg::SR_BASE, "SR"}, {reg::RCGC_BASE, "RCGC"},
                             {reg::SCGC_BASE, "SCGC"}, {reg::DCGC_BASE, "DCGC"}, {reg::PR_BASE, "PR"}};
// Names of the per-peripheral registers, e.g. "RCGCGPIO" (static storage).
struct BlockNames {
  std::string n[6][kNumClasses];
  BlockNames() {
    for (unsigned b = 0; b < 6; ++b)
      for (unsigned c = 0; c < kNumClasses; ++c) {
        std::string s = kClasses[c].name;
        for (auto& ch : s) ch = static_cast<char>(std::toupper(static_cast<unsigned char>(ch)));
        n[b][c] = std::string(kBlocks[b].prefix) + s;
      }
  }
};
const BlockNames& block_names() { static BlockNames b; return b; }
}  // namespace

bool Core::block_offset(uint32_t off, uint32_t base, unsigned& c) const {
  if (off < base || off >= base + 0x100) return false;
  for (unsigned i = 0; i < kNumClasses; ++i)
    if (base + kClasses[i].offset == off) { c = i; return true; }
  return false;
}

const char* Core::reg_name(uint32_t off) const {
  for (const auto& f : kFixed) if (f.off == off) return f.name;
  for (unsigned b = 0; b < 6; ++b) {
    unsigned c;
    if (block_offset(off, kBlocks[b].base, c)) return block_names().n[b][c].c_str();
  }
  if (is_pp_gap(off)) return "PP_absent";
  return "";
}

// PP words 0x300..0x35C of modules this part does not have read 0 on the board, no bus fault (A-17).
// peek() returns 0 for them through its final default.
bool Core::is_pp_gap(uint32_t off) const {
  unsigned c;
  return off >= reg::PP_BASE && off <= reg::PP_BASE + 0x5C && !(off & 3u) && !block_offset(off, reg::PP_BASE, c);
}

bool Core::is_mapped(uint32_t off) const { return reg_name(off)[0] != '\0'; }

std::vector<uint32_t> Core::mapped_offsets() const {
  std::vector<uint32_t> v;
  for (const auto& f : kFixed) v.push_back(f.off);
  for (const auto& b : kBlocks)
    for (const auto& c : kClasses) v.push_back(b.base + c.offset);
  for (uint32_t off = reg::PP_BASE; off <= reg::PP_BASE + 0x5C; off += 4)
    if (is_pp_gap(off)) v.push_back(off);
  std::sort(v.begin(), v.end());
  return v;
}

uint32_t Core::legacy_read(const uint32_t (&block)[kNumClasses], const LegacyBit* tbl, size_t n,
                           uint32_t extra) const {
  uint32_t v = extra;
  for (size_t i = 0; i < n; ++i)
    if (bit(block[static_cast<unsigned>(tbl[i].p)], tbl[i].inst)) v |= 1u << tbl[i].bit;
  return v;
}

void Core::legacy_write(uint32_t (&block)[kNumClasses], const LegacyBit* tbl, size_t n, uint32_t& extra,
                        uint32_t extra_mask, uint32_t v) {
  for (size_t i = 0; i < n; ++i) {
    uint32_t& r = block[static_cast<unsigned>(tbl[i].p)];
    const uint32_t m = 1u << tbl[i].inst;
    r = bit(v, tbl[i].bit) ? (r | m) : (r & ~m);
  }
  extra = v & extra_mask;
}

#define LEG(t) t, sizeof(t) / sizeof(t[0])

uint32_t Core::peek(uint32_t off) const {
  switch (off) {
    case reg::DID0: return cfg_.did0;
    case reg::DID1: return cfg_.did1;
    case reg::DC0: return cfg_.dc0;
    case reg::DC1: return cfg_.dc1;
    case reg::DC2: return cfg_.dc2;
    case reg::DC3: return cfg_.dc3;
    case reg::DC4: return cfg_.dc4;
    case reg::DC5: return cfg_.dc5;
    case reg::DC6: return cfg_.dc6;
    case reg::DC7: return cfg_.dc7;
    case reg::DC8: return cfg_.dc8;
    case reg::DC9: return cfg_.dc9;
    case reg::NVMSTAT: return cfg_.nvmstat;
    case reg::PBORCTL: return pborctl_;
    case reg::SRCR0: return legacy_read(sr_, LEG(kLegacy0), 0);
    case reg::SRCR1: return legacy_read(sr_, LEG(kLegacy1), srcr1x_);
    case reg::SRCR2: return legacy_read(sr_, LEG(kLegacy2), 0);
    case reg::RIS: return ris_ & INT_MASK;
    case reg::IMC: return imc_;
    case reg::MISC: return ris_ & imc_ & INT_MASK;
    case reg::RESC: return resc_;
    case reg::RCC: return rcc_;
    case reg::GPIOHBCTL: return gpiohbctl_;
    case reg::RCC2: return rcc2_;
    case reg::MOSCCTL: return moscctl_;
    case reg::RCGC0: return legacy_read(rcgc_, LEG(kLegacy0), rcgc0x_);
    case reg::RCGC1: return legacy_read(rcgc_, LEG(kLegacy1), rcgc1x_);
    case reg::RCGC2: return legacy_read(rcgc_, LEG(kLegacy2), 0);
    case reg::SCGC0: return legacy_read(scgc_, LEG(kLegacy0), 0);
    case reg::SCGC1: return legacy_read(scgc_, LEG(kLegacy1), scgc1x_);
    case reg::SCGC2: return legacy_read(scgc_, LEG(kLegacy2), 0);
    case reg::DCGC0: return legacy_read(dcgc_, LEG(kLegacy0), 0);
    case reg::DCGC1: return legacy_read(dcgc_, LEG(kLegacy1), dcgc1x_);
    case reg::DCGC2: return legacy_read(dcgc_, LEG(kLegacy2), 0);
    case reg::DSLPCLKCFG: return dslpclkcfg_;
    case reg::SYSPROP: return cfg_.sysprop;
    case reg::PIOSCCAL: return piosccal_;
    case reg::PIOSCSTAT: {
      const uint32_t dt = cfg_.piosc_default_trim & 0x7F;
      const uint32_t ct = (piosccal_ & PIOSCCAL_UTEN) ? (piosccal_ & PIOSCCAL_UT_M) : dt;
      return ct | pioscstat_ | (dt << PIOSCSTAT_DT_S);
    }
    case reg::PLLFREQ0: {
      const PllParams p = pll_params_for_xtal((rcc_ & RCC_XTAL_M) >> RCC_XTAL_S);
      return p.mint | (p.mfrac << PLLFREQ0_MFRAC_S);
    }
    case reg::PLLFREQ1: {
      const PllParams p = pll_params_for_xtal((rcc_ & RCC_XTAL_M) >> RCC_XTAL_S);
      return p.n | (p.q << PLLFREQ1_Q_S);
    }
    case reg::PLLSTAT: return pll_locked_ ? PLLSTAT_LOCK : 0u;
    case reg::SLPPWRCFG: return slppwrcfg_;
    case reg::DSLPPWRCFG: return dslppwrcfg_;
    case reg::LDOSPCTL: return ldospctl_;
    case reg::LDODPCTL: return ldodpctl_;
    default: break;
  }
  unsigned c;
  if (block_offset(off, reg::PP_BASE, c)) return present_mask(static_cast<Periph>(c));
  if (block_offset(off, reg::SR_BASE, c)) return sr_[c];
  if (block_offset(off, reg::RCGC_BASE, c)) return rcgc_[c];
  if (block_offset(off, reg::SCGC_BASE, c)) return scgc_[c];
  if (block_offset(off, reg::DCGC_BASE, c)) return dcgc_[c];
  if (block_offset(off, reg::PR_BASE, c)) {
    uint32_t v = 0;
    for (unsigned i = 0; i < kClasses[c].count; ++i)
      if (per_[c][i].ready) v |= 1u << i;
    return v;
  }
  return 0;
}

uint32_t Core::read(uint32_t off, double now_s) {
  advance(now_s);
  return peek(off);
}

void Core::write(uint32_t off, uint32_t v, double now_s) {
  advance(now_s);
  bool ignored = false;
  switch (off) {
    case reg::PBORCTL: pborctl_ = v & 0x6u; break;
    case reg::SRCR0: { uint32_t d = 0; legacy_write(sr_, LEG(kLegacy0), d, 0, v); break; }
    case reg::SRCR1: legacy_write(sr_, LEG(kLegacy1), srcr1x_, kLegacyExtra1, v); break;
    case reg::SRCR2: { uint32_t dummy = 0; legacy_write(sr_, LEG(kLegacy2), dummy, 0, v); break; }
    case reg::IMC: imc_ = v & INT_MASK; break;
    case reg::MISC: ris_ &= ~(v & INT_MASK); break;   // write 1 to clear [DS]
    case reg::RESC: resc_ = v & RESC_MASK; break;     // TivaWare clears with &= ~cause
    case reg::RCC: rcc_ = (rcc_ & ~RCC_WMASK) | (v & RCC_WMASK); break;
    case reg::GPIOHBCTL: gpiohbctl_ = (cfg_.gpiohbctl_reset & ~0x3Fu) | (v & 0x3Fu); ++gen_; break;  // (A-16)
    case reg::RCC2: rcc2_ = (rcc2_ & ~RCC2_WMASK) | (v & RCC2_WMASK); break;
    case reg::MOSCCTL: moscctl_ = v & (MOSCCTL_CVAL | MOSCCTL_MOSCIM | MOSCCTL_NOXTAL); break;
    case reg::RCGC0: legacy_write(rcgc_, LEG(kLegacy0), rcgc0x_, kLegacyExtraRcgc0, v); break;
    case reg::RCGC1: legacy_write(rcgc_, LEG(kLegacy1), rcgc1x_, kLegacyExtra1, v); break;
    case reg::RCGC2: { uint32_t d = 0; legacy_write(rcgc_, LEG(kLegacy2), d, 0, v); break; }
    case reg::SCGC0: { uint32_t d = 0; legacy_write(scgc_, LEG(kLegacy0), d, 0, v); break; }
    case reg::SCGC1: legacy_write(scgc_, LEG(kLegacy1), scgc1x_, kLegacyExtra1, v); break;
    case reg::SCGC2: { uint32_t d = 0; legacy_write(scgc_, LEG(kLegacy2), d, 0, v); break; }
    case reg::DCGC0: { uint32_t d = 0; legacy_write(dcgc_, LEG(kLegacy0), d, 0, v); break; }
    case reg::DCGC1: legacy_write(dcgc_, LEG(kLegacy1), dcgc1x_, kLegacyExtra1, v); break;
    case reg::DCGC2: { uint32_t d = 0; legacy_write(dcgc_, LEG(kLegacy2), d, 0, v); break; }
    case reg::DSLPCLKCFG: dslpclkcfg_ = v & (DSLP_D_M | DSLP_O_M | DSLP_PIOSCPD); break;
    case reg::PIOSCCAL:
      piosccal_ = v & (PIOSCCAL_UT_M | PIOSCCAL_UTEN);
      if (v & PIOSCCAL_CAL) {  // calibration needs the 32.768 kHz clock (A-9)
        const uint32_t cr = cfg_.hib_osc_hz > 0 ? 1u : 2u;  // 1 = pass, 2 = fail
        pioscstat_ = cr << PIOSCSTAT_CR_S;
        emit(now_s, "piosc_calibration", {{"result", cr == 1 ? "pass" : "fail"}}, Level::Debug);
      }
      break;
    case reg::SLPPWRCFG: slppwrcfg_ = v; break;
    case reg::DSLPPWRCFG: dslppwrcfg_ = v; break;
    case reg::LDOSPCTL: ldospctl_ = v; break;
    case reg::LDODPCTL: ldodpctl_ = v; break;
    default: {
      unsigned c;
      if (block_offset(off, reg::SR_BASE, c)) sr_[c] = v & present_mask(static_cast<Periph>(c));
      else if (block_offset(off, reg::RCGC_BASE, c)) rcgc_[c] = v & present_mask(static_cast<Periph>(c));
      else if (block_offset(off, reg::SCGC_BASE, c)) scgc_[c] = v & present_mask(static_cast<Periph>(c));
      else if (block_offset(off, reg::DCGC_BASE, c)) dcgc_[c] = v & present_mask(static_cast<Periph>(c));
      else ignored = true;  // read-only (ID, DC, RIS, PLLSTAT, PP, PR ...) or unmapped
    }
  }
  if (pub_.enabled(Level::Debug))
    emit(now_s, ignored ? "write_ignored" : "register_write",
         {{"reg", reg_name(off)}, {"offset", hex32(off)}, {"value", hex32(v)}}, Level::Debug);
  update(now_s);
  advance(now_s);  // zero-delay timers (e.g. pr_delay_cycles = 0)
}

// ---------------------------------------------------------------------------------
// Time and state machine
// ---------------------------------------------------------------------------------
double Core::next_deadline() const {
  double t = std::min({mosc_ready_at_, pll_lock_at_, usbpll_lock_at_});
  for (unsigned c = 0; c < kNumClasses; ++c)
    for (unsigned i = 0; i < kClasses[c].count; ++i) t = std::min(t, ready_at_[c][i]);
  return t;
}

void Core::advance(double now_s) {
  for (int guard = 0; guard < 10000; ++guard) {
    const double t = next_deadline();
    if (!(t <= now_s)) return;
    fire_timers(t);
  }
}

void Core::fire_timers(double t) {
  if (mosc_ready_at_ <= t) {
    mosc_ready_at_ = kNever;
    mosc_ready_ = true;
    ris_ |= INT_MOSCPUP;
    emit(t, "mosc_ready", {{"hz", num(cfg_.mosc_hz)}});
  }
  if (pll_lock_at_ <= t) {
    pll_lock_at_ = kNever;
    pll_locked_ = true;
    ris_ |= INT_PLLL;
    emit(t, "pll_lock", {{"ref_hz", num(pll_key_.ref_hz)}});
  }
  if (usbpll_lock_at_ <= t) {
    usbpll_lock_at_ = kNever;
    usbpll_locked_ = true;
    ris_ |= INT_USBPLLL;
    emit(t, "usbpll_lock", {});
  }
  for (unsigned c = 0; c < kNumClasses; ++c)
    for (unsigned i = 0; i < kClasses[c].count; ++i)
      if (ready_at_[c][i] <= t) {
        ready_at_[c][i] = kNever;
        per_[c][i].ready = true;
        ++gen_;
        emit(t, "periph_ready", {{"periph", kClasses[c].instance_names[i]}}, Level::Debug);
      }
  update(t);
}

uint32_t Core::eff_oscsrc() const {
  return (rcc2_ & RCC2_USERCC2) ? (rcc2_ & RCC2_OSCSRC2_M) >> RCC2_OSCSRC2_S
                                : (rcc_ & RCC_OSCSRC_M) >> RCC_OSCSRC_S;
}
bool Core::eff_bypass() const {
  return (rcc2_ & RCC2_USERCC2) ? (rcc2_ & RCC2_BYPASS2) != 0 : (rcc_ & RCC_BYPASS) != 0;
}
bool Core::eff_pwrdn() const {
  return (rcc2_ & RCC2_USERCC2) ? (rcc2_ & RCC2_PWRDN2) != 0 : (rcc_ & RCC_PWRDN) != 0;
}

double Core::osc_hz(uint32_t src) const {
  switch (src) {
    case OSC_MOSC:
      if (mosc_on_) return cfg_.mosc_hz;
      // MOSC failed while validated with MOSCIM=1: hardware keeps running on PIOSC (A-10).
      if (mof_reported_ && (moscctl_ & MOSCCTL_MOSCIM)) return cfg_.piosc_hz;
      return 0.0;
    case OSC_PIOSC: return cfg_.piosc_hz;
    case OSC_PIOSC_DIV4: return cfg_.piosc_hz / 4.0;
    case OSC_LFIOSC: return cfg_.lfiosc_hz;
    case OSC_32K: return (rcc2_ & RCC2_USERCC2) ? cfg_.hib_osc_hz : 0.0;
    default: return 0.0;  // reserved codes 4..6
  }
}

void Core::compute_clocks() {
  ClockState c;
  c.piosc_hz = cfg_.piosc_hz;
  c.lfiosc_hz = cfg_.lfiosc_hz;
  c.hib_hz = cfg_.hib_osc_hz;
  c.mosc_hz = mosc_on_ ? cfg_.mosc_hz : 0.0;
  c.pll_locked = pll_locked_;
  c.usbpll_locked = usbpll_locked_;

  const uint32_t src = eff_oscsrc();
  const double osc = osc_hz(src);
  static const char* kSrcName[8] = {"mosc", "piosc", "piosc/4", "lfiosc", "rsvd4", "rsvd5", "rsvd6", "32k"};
  const uint32_t xtal = (rcc_ & RCC_XTAL_M) >> RCC_XTAL_S;
  if (pll_key_.powered && pll_key_.ref_hz > 0) {
    const PllParams p = pll_params_for_xtal(xtal);
    if (p.valid)
      c.pll_vco_hz = pll_key_.ref_hz / ((p.q + 1.0) * (p.n + 1.0)) * (p.mint + p.mfrac / 1024.0);
  }

  const bool use2 = (rcc2_ & RCC2_USERCC2) != 0;
  const uint32_t div = use2 ? (rcc2_ & RCC2_SYSDIV2_M) >> RCC2_SYSDIV2_S : (rcc_ & RCC_SYSDIV_M) >> RCC_SYSDIV_S;
  std::string warn;
  double sys = 0.0;
  if (mode_ == PowerMode::DeepSleep) {
    // DSLPCLKCFG: O selects the source (0 = keep the run-mode oscillator, PLL off), D divides (A-11).
    const uint32_t o = (dslpclkcfg_ & DSLP_O_M) >> DSLP_O_S;
    const uint32_t d = (dslpclkcfg_ & DSLP_D_M) >> DSLP_D_S;
    double s = 0.0;
    switch (o) {
      case 0: s = osc; break;
      case 1: s = cfg_.piosc_hz; break;
      case 3: s = cfg_.lfiosc_hz; break;
      case 7: s = cfg_.hib_osc_hz; break;
      default: s = 0.0; break;
    }
    sys = s / (d + 1.0);
    c.source = "deepsleep(" + std::to_string(o) + ")/" + std::to_string(d + 1);
  } else if (!eff_bypass() && pll_locked_ && c.pll_vco_hz > 0) {
    // PLL in use: the system divider is always applied [TW SysCtlClockGet].
    if (use2 && (rcc2_ & RCC2_DIV400)) {
      const uint32_t div7 = (rcc2_ >> 22) & 0x7Fu;  // SYSDIV2:SYSDIV2LSB
      sys = c.pll_vco_hz / (div7 + 1.0);
      c.source = "pll(" + std::string(kSrcName[src & 7]) + ")400/" + std::to_string(div7 + 1);
    } else {
      sys = (c.pll_vco_hz / 2.0) / (div + 1.0);
      c.source = "pll(" + std::string(kSrcName[src & 7]) + ")200/" + std::to_string(div + 1);
    }
  } else {
    if (!eff_bypass()) {
      // PLL selected but not locked (or no valid reference): run from the PLL
      // input until it locks (A-3).
      warn = pll_key_.powered && pll_key_.ref_hz > 0 && pll_params_for_xtal(xtal).valid
                 ? "pll_selected_before_lock"
                 : "pll_selected_without_valid_reference";
    }
    const bool usediv = (rcc_ & RCC_USESYSDIV) != 0;
    sys = usediv ? osc / (div + 1.0) : osc;
    c.source = std::string(kSrcName[src & 7]) + (usediv ? "/" + std::to_string(div + 1) : "");
  }
  if (mode_ == PowerMode::Sleep) c.source += " (sleep)";
  c.sysclk_hz = sys;
  if (rcc_ & RCC_USEPWMDIV) {
    const uint32_t pd = std::min<uint32_t>((rcc_ & RCC_PWMDIV_M) >> RCC_PWMDIV_S, 5);
    c.pwm_hz = sys / static_cast<double>(2u << pd);
  } else {
    c.pwm_hz = sys;
  }
  if (warn.empty() && sys > cfg_.max_sysclk_hz * (1 + 1e-9)) warn = "sysclk_above_maximum";
  if (warn.empty() && src == OSC_MOSC && mosc_on_ && xtal < 27 && kXtalHz[xtal] != cfg_.mosc_hz)
    warn = "xtal_field_does_not_match_crystal";
  if (warn.empty() && osc <= 0.0 && mode_ != PowerMode::DeepSleep) warn = "selected_oscillator_not_running";
  if (warn != last_warning_) {
    last_warning_ = warn;
    if (!warn.empty()) pending_warning_ = warn;
  }
  clk_ = c;
}

void Core::request_reset(uint32_t cause) { pending_reset_ |= cause; }

void Core::update(double now_s) {
  if (in_update_) return;
  in_update_ = true;

  // 1) Main oscillator. It runs when MOSCDIS = 0 or when it is the selected
  //    source (A-12: Valvano's PLL_Init never clears MOSCDIS and works on hardware).
  const uint32_t src = eff_oscsrc();
  const bool want_mosc = !(rcc_ & RCC_MOSCDIS) || src == OSC_MOSC;
  const bool mosc_on = want_mosc && cfg_.mosc_hz > 0 && !mosc_failed_;
  if (mosc_on != mosc_on_) {
    mosc_on_ = mosc_on;
    mosc_ready_ = false;
    mosc_ready_at_ = mosc_on ? now_s + cfg_.mosc_startup_s : kNever;
    emit(now_s, mosc_on ? "mosc_start" : "mosc_stop", {}, Level::Debug);
  }
  // MOSC validation (MOSCCTL.CVAL): a missing or failed crystal raises MOFRIS and,
  // with MOSCIM = 0, resets the device with RESC.MOSCFAIL (A-10).
  const bool fault = want_mosc && (moscctl_ & MOSCCTL_CVAL) && (cfg_.mosc_hz <= 0 || mosc_failed_);
  if (fault && !mof_reported_) {
    mof_reported_ = true;
    ris_ |= INT_MOF;
    emit(now_s, "mosc_fault", {{"action", (moscctl_ & MOSCCTL_MOSCIM) ? "interrupt" : "reset"}}, Level::Warn);
    if (!(moscctl_ & MOSCCTL_MOSCIM)) { request_reset(RESC_MOSCFAIL); pending_reset_t_ = now_s; }
  }
  if (!fault) mof_reported_ = false;

  // 2) PLL: re-lock whenever power, reference or XTAL changes (A-2).
  PllKey k;
  k.powered = !eff_pwrdn();
  k.src = src;
  k.xtal = (rcc_ & RCC_XTAL_M) >> RCC_XTAL_S;
  k.ref_hz = src == OSC_MOSC ? (mosc_on_ ? cfg_.mosc_hz : 0.0) : src == OSC_PIOSC ? cfg_.piosc_hz : 0.0;
  if (k != pll_key_) {
    const bool was = pll_locked_;
    pll_key_ = k;
    pll_locked_ = false;
    const bool can_lock = k.powered && k.ref_hz > 0 && pll_params_for_xtal(k.xtal).valid;
    pll_lock_at_ = can_lock ? now_s + cfg_.pll_lock_s : kNever;
    if (was) emit(now_s, "pll_unlock", {});
  }

  // 3) USB PLL (needs the MOSC, A-2).
  const bool usb_on = !(rcc2_ & RCC2_USBPWRDN) && mosc_on_;
  if (usb_on != usbpll_on_) {
    usbpll_on_ = usb_on;
    usbpll_locked_ = false;
    usbpll_lock_at_ = usb_on ? now_s + cfg_.usbpll_lock_s : kNever;
  }

  // 4) Clock tree.
  const ClockState old = clk_;
  compute_clocks();
  if (clk_ != old) {
    ++gen_;
    emit(now_s, "clock_change",
         {{"sysclk_hz", num(clk_.sysclk_hz)}, {"source", clk_.source},
          {"pwm_hz", num(clk_.pwm_hz)}, {"pll_locked", clk_.pll_locked ? "1" : "0"}});
    for (auto& fn : clock_listeners_) fn(clk_);
  }
  if (!pending_warning_.empty()) {
    emit(now_s, "config_warning", {{"reason", pending_warning_}, {"sysclk_hz", num(clk_.sysclk_hz)}},
         Level::Warn);
    pending_warning_.clear();
  }

  // 5) Peripheral gating, reset and ready.
  for (unsigned c = 0; c < kNumClasses; ++c) {
    for (unsigned i = 0; i < kClasses[c].count; ++i) {
      PeriphState& s = per_[c][i];
      const PeriphState before = s;
      s.present = true;
      const bool run = bit(rcgc_[c], i);
      bool gate = run;
      if (mode_ != PowerMode::Run && (rcc_ & RCC_ACG))
        gate = bit(mode_ == PowerMode::Sleep ? scgc_[c] : dcgc_[c], i);
      s.clk_en = gate;
      s.in_reset = bit(sr_[c], i) || reset_hold_;
      const bool want_ready = run && !s.in_reset;  // A-5
      if (!want_ready) {
        s.ready = false;
        ready_at_[c][i] = kNever;
      } else if (!s.ready && ready_at_[c][i] == kNever) {
        const double hz = clk_.sysclk_hz;
        ready_at_[c][i] = now_s + (hz > 0 ? cfg_.pr_delay_cycles / hz : 0.0);
      }
      if (s.clk_en != before.clk_en || s.in_reset != before.in_reset || s.ready != before.ready) {
        ++gen_;
        if (s.clk_en != before.clk_en)
          emit(now_s, "periph_clock", {{"periph", kClasses[c].instance_names[i]}, {"enabled", s.clk_en ? "1" : "0"}},
               Level::Debug);
        if (s.in_reset != before.in_reset && !reset_hold_)
          emit(now_s, "periph_reset", {{"periph", kClasses[c].instance_names[i]}, {"held", s.in_reset ? "1" : "0"}});
      }
    }
  }

  // 6) Interrupt line.
  if (irq() != last_irq_) {
    last_irq_ = irq();
    ++gen_;
    emit(now_s, "irq_change", {{"level", last_irq_ ? "1" : "0"}, {"ris", hex32(ris_)}}, Level::Debug);
  }

  in_update_ = false;
  if (pending_reset_) {
    const uint32_t cause = pending_reset_;
    pending_reset_ = 0;
    if (reset_req_) reset_req_(cause);
    else system_reset(cause, pending_reset_t_);
  }
}

void Core::reset_registers() {
  rcc_ = cfg_.rcc_reset;
  rcc2_ = cfg_.rcc2_reset;
  moscctl_ = 0; ris_ = 0; imc_ = 0; pborctl_ = 0;
  gpiohbctl_ = cfg_.gpiohbctl_reset;
  dslpclkcfg_ = cfg_.dslpclkcfg_reset;
  piosccal_ = 0; pioscstat_ = 0;
  slppwrcfg_ = dslppwrcfg_ = ldospctl_ = ldodpctl_ = 0;
  for (unsigned c = 0; c < kNumClasses; ++c) { rcgc_[c] = scgc_[c] = dcgc_[c] = sr_[c] = 0; }
  rcgc0x_ = rcgc1x_ = scgc1x_ = dcgc1x_ = srcr1x_ = 0;
  mode_ = PowerMode::Run;
  mosc_on_ = mosc_ready_ = false;
  mosc_ready_at_ = kNever;
  mof_reported_ = false;
  pll_key_ = PllKey{};
  pll_locked_ = false;
  pll_lock_at_ = kNever;
  usbpll_on_ = usbpll_locked_ = false;
  usbpll_lock_at_ = kNever;
  for (auto& row : ready_at_) row.fill(kNever);
  for (unsigned c = 0; c < kNumClasses; ++c)
    for (unsigned i = 0; i < kMaxInstances; ++i) per_[c][i] = PeriphState{};
  last_warning_.clear();
  pending_warning_.clear();
}

void Core::system_reset(uint32_t cause_bits, double now_s) {
  const uint32_t old = resc_;
  reset_registers();
  resc_ = (cause_bits & RESC_POR) ? cfg_.resc_after_por : ((old | cause_bits) & RESC_MASK);
  ++gen_;
  emit(now_s, "system_reset", {{"cause", hex32(cause_bits)}, {"resc", hex32(resc_)}});
  update(now_s);
}

void Core::set_reset_hold(bool on, double now_s) {
  advance(now_s);
  reset_hold_ = on;
  update(now_s);
}

void Core::set_power_mode(PowerMode m, double now_s) {
  advance(now_s);
  if (m == mode_) return;
  mode_ = m;
  emit(now_s, "power_mode", {{"mode", m == PowerMode::Run ? "run" : m == PowerMode::Sleep ? "sleep" : "deepsleep"}},
       Level::Debug);
  update(now_s);
}

void Core::set_mosc_failed(bool failed, double now_s) {
  advance(now_s);
  mosc_failed_ = failed;
  update(now_s);
}

PeriphState Core::periph(Periph p, unsigned inst) const {
  const unsigned c = static_cast<unsigned>(p);
  if (c >= kNumClasses || inst >= kClasses[c].count) return PeriphState{};
  return per_[c][inst];
}

}  // namespace dt::soc::tm4c123::sysctl
