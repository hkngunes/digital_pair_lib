// SPDX-License-Identifier: Apache-2.0
// Host replacement of C2000Ware inc/hw_types.h (see c2kw_shim.hpp). Note: on the
// C28x uint8_t is 16 bits wide; on the host it stays 8 bits, which driverlib's
// CAN/EMIF/MCAN code does not depend on (data buffers are uint16_t).
#ifndef HW_TYPES_H
#define HW_TYPES_H
#include <stdbool.h>
#include <stdint.h>
// TI hw_types.h float types (epwm.h, adc.h use float32_t, M6)
#ifndef C2000_IEEE754_TYPES
#define C2000_IEEE754_TYPES
typedef float float32_t;
typedef double float64_t;
#endif
extern "C++" {
#include "c2kw_shim.hpp"
}
#define HWREG(x) (dtshim::Reg<4>{(uint32_t)(x)})
#define HWREGH(x) (dtshim::Reg<2>{(uint32_t)(x)})
#define HWREG_BP(x) (dtshim::Reg<4>{(uint32_t)(x)})
#define HWREGB(x) (dtshim::Reg<1>{(uint32_t)(x)})
#define HWREGBITW(address, mask, value) \
  (HWREG(address) = ((uint32_t)(HWREG(address)) & ~(uint32_t)(mask)) | ((uint32_t)(value) & (uint32_t)(mask)))
#define HWREGBITR(address, mask) ((uint32_t)(HWREG(address)) & (uint32_t)(mask))
#define HWREGBITHW(address, mask, value) \
  (HWREGH(address) = ((uint16_t)(HWREGH(address)) & ~(uint16_t)(mask)) | ((uint16_t)(value) & (uint16_t)(mask)))
#define HWREGBITHR(address, mask) ((uint16_t)(HWREGH(address)) & (uint16_t)(mask))
#endif
