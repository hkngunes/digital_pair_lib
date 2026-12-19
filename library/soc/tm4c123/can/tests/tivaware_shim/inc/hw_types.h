// Host-side replacement for TivaWare inc/hw_types.h (test only).
// Every HWREG/HWREGH/HWREGB access becomes a call into the emulator models, so
// unmodified TI driverlib sources (can.c) can run on the host against them.
// The test defines dt_shim_read / dt_shim_write (address decode to the models).
// NOTE: written but NOT compiled or run in the authoring environment (running
// downloaded third-party code was not allowed there); see VERI_SAYFASI_NOTLARI.md.
#ifndef DT_TIVAWARE_SHIM_HW_TYPES_H
#define DT_TIVAWARE_SHIM_HW_TYPES_H
#include <stdbool.h>
#include <stdint.h>

uint32_t dt_shim_read(uint32_t addr, unsigned size);
void dt_shim_write(uint32_t addr, unsigned size, uint32_t value);

struct DtShimReg {
  uint32_t a; unsigned n;
  operator uint32_t() const { return dt_shim_read(a, n); }
  DtShimReg& operator=(uint32_t v) { dt_shim_write(a, n, v); return *this; }
  DtShimReg& operator=(const DtShimReg& o) { dt_shim_write(a, n, static_cast<uint32_t>(o)); return *this; }
  DtShimReg& operator|=(uint32_t v) { return *this = (static_cast<uint32_t>(*this) | v); }
  DtShimReg& operator&=(uint32_t v) { return *this = (static_cast<uint32_t>(*this) & v); }
  DtShimReg& operator^=(uint32_t v) { return *this = (static_cast<uint32_t>(*this) ^ v); }
};

#define HWREG(x) (DtShimReg{static_cast<uint32_t>((uintptr_t)(x)), 4})
#define HWREGH(x) (DtShimReg{static_cast<uint32_t>((uintptr_t)(x)), 2})
#define HWREGB(x) (DtShimReg{static_cast<uint32_t>((uintptr_t)(x)), 1})
#define CLASS_IS_TM4C123 1
#define CLASS_IS_TM4C129 0
#endif
