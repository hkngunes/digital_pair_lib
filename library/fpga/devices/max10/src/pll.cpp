// SPDX-License-Identifier: Apache-2.0
#include "dt/fpga/max10/pll.hpp"

#include <cmath>
#include <cstdio>

namespace dt::fpga::max10 {

namespace {
std::string mhz(double f) { char b[32]; std::snprintf(b, sizeof b, "%.6g MHz", f / 1e6); return b; }
}

PllSolution solve_pll(double fin, const std::vector<double>& req, double tol_ppm, const PllLimits& L) {
  PllSolution best;
  best.worst_ppm = 1e300;
  if (req.empty()) { best.error = "no output frequency requested"; return best; }
  if (req.size() > L.outputs) {
    best.error = "PLL has " + std::to_string(L.outputs) + " outputs (c0..c" + std::to_string(L.outputs - 1) +
                 "), " + std::to_string(req.size()) + " requested";
    return best;
  }
  if (fin < L.fin_min || fin > L.fin_max) {
    best.error = "input clock " + mhz(fin) + " outside " + mhz(L.fin_min) + ".." + mhz(L.fin_max);
    return best;
  }
  for (double r : req)
    if (r <= 0 || r > L.fout_max) {
      best.error = "output " + mhz(r) + " outside 0.." + mhz(L.fout_max);
      return best;
    }
  for (unsigned n = 1; n <= L.n_max; ++n) {
    const double pfd = fin / n;
    if (pfd < L.fpfd_min) break;
    if (pfd > L.fpfd_max) continue;
    for (unsigned m = 1; m <= L.m_max; ++m) {
      const double vco = pfd * m;
      if (vco > L.fvco_max) break;
      if (vco < L.fvco_min) continue;
      PllSolution s;
      s.n = n; s.m = m; s.fvco = vco; s.worst_ppm = 0;
      for (double r : req) {
        unsigned c = static_cast<unsigned>(std::lround(vco / r));
        if (c < 1) c = 1;
        if (c > L.c_max) c = L.c_max;
        const double f = vco / c;
        s.c.push_back(c);
        s.out_hz.push_back(f);
        s.worst_ppm = std::fmax(s.worst_ppm, std::fabs(f - r) / r * 1e6);
      }
      if (s.worst_ppm < best.worst_ppm - 1e-9) best = s;
      if (best.worst_ppm < 1e-6) { best.ok = true; return best; }
    }
  }
  if (best.n == 0) {
    best.error = "no N/M gives a VCO in " + mhz(L.fvco_min) + ".." + mhz(L.fvco_max) + " from " + mhz(fin);
    return best;
  }
  best.ok = best.worst_ppm <= tol_ppm;
  if (!best.ok) {
    char b[160];
    std::snprintf(b, sizeof b, "closest is %.1f ppm off (N=%u M=%u VCO %s); allowed %.1f ppm (tolerance_ppm)",
                  best.worst_ppm, best.n, best.m, mhz(best.fvco).c_str(), tol_ppm);
    best.error = b;
  }
  return best;
}

}  // namespace dt::fpga::max10
