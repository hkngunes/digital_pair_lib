// SPDX-License-Identifier: Apache-2.0
// F28379D peripheral building blocks. They are the shared C2000 ones
// (library/soc/c2000_common, dt/soc/c2000/periph.hpp); this header keeps the old names
// in dt::soc::f28379d.
#pragma once

#include "dt/soc/c2000/periph.hpp"

namespace dt::soc::f28379d {

using c2000::BusCtx;
using c2000::IrqId;
using c2000::IrqRaise;
using c2000::kPsPerS;
using c2000::Peripheral;
using c2000::RegBank16;
using c2000::StorageFrame;

}  // namespace dt::soc::f28379d
