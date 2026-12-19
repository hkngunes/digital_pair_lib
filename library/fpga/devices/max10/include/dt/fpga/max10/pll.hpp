// SPDX-License-Identifier: Apache-2.0
// MAX 10 PLL as a clock generator: finds integer N, M, C0..C4 counters for the requested
// output frequencies within the PLL's frequency limits. Plain C++.
//   f_pfd = f_in / N,  f_vco = f_pfd * M,  f_out[k] = f_vco / C[k]
// Limits are datasheet-style defaults (M-7, not verified against the MAX 10 datasheet).
#pragma once

#include <string>
#include <vector>

namespace dt::fpga::max10 {

struct PllLimits {
  double fin_min = 5e6, fin_max = 472.5e6;
  double fpfd_min = 5e6, fpfd_max = 325e6;
  double fvco_min = 600e6, fvco_max = 1300e6;
  double fout_max = 472.5e6;
  unsigned n_max = 512, m_max = 512, c_max = 512;
  unsigned outputs = 5;          // c0..c4
};

struct PllSolution {
  bool ok = false;
  std::string error;             // filled when !ok
  unsigned n = 0, m = 0;
  std::vector<unsigned> c;       // one per requested output
  double fvco = 0;
  std::vector<double> out_hz;    // achieved
  double worst_ppm = 0;          // largest |achieved - requested| / requested
};

PllSolution solve_pll(double fin_hz, const std::vector<double>& out_hz, double tolerance_ppm = 0,
                      const PllLimits& lim = {});

}  // namespace dt::fpga::max10
