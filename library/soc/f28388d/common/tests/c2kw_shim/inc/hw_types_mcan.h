// SPDX-License-Identifier: Apache-2.0
// Host replacement of C2000Ware inc/hw_types_mcan.h: the *_RAW accessors go to the
// shim address map (c2kw_shim.hpp); the macros are the same as TI's.
#ifndef HW_TYPES_H_
#define HW_TYPES_H_
#include <stdint.h>
extern "C++" {
#include "c2kw_shim.hpp"
}
static inline uint32_t HW_RD_REG32_RAW(uint32_t addr) { return dtshim::world().read(addr, 4); }
static inline void HW_WR_REG32_RAW(uint32_t addr, uint32_t value) { dtshim::world().write(addr, value, 4); }
static inline uint16_t HW_RD_REG16_RAW(uint32_t addr) { return (uint16_t)dtshim::world().read(addr, 2); }
static inline void HW_WR_REG16_RAW(uint32_t addr, uint16_t value) { dtshim::world().write(addr, value, 2); }
static inline void HW_WR_FIELD32_RAW(uint32_t addr, uint32_t mask, uint32_t shift, uint32_t value) {
  uint32_t v = HW_RD_REG32_RAW(addr);
  v = (v & ~mask) | ((value << shift) & mask);
  HW_WR_REG32_RAW(addr, v);
}
static inline void HW_WR_FIELD16_RAW(uint32_t addr, uint16_t mask, uint32_t shift, uint16_t value) {
  uint16_t v = HW_RD_REG16_RAW(addr);
  v = (uint16_t)((v & ~mask) | ((value << shift) & mask));
  HW_WR_REG16_RAW(addr, v);
}
static inline uint32_t HW_RD_FIELD32_RAW(uint32_t addr, uint32_t mask, uint32_t shift) {
  return (HW_RD_REG32_RAW(addr) & mask) >> shift;
}
static inline uint16_t HW_RD_FIELD16_RAW(uint32_t addr, uint16_t mask, uint32_t shift) {
  return (uint16_t)((HW_RD_REG16_RAW(addr) & mask) >> shift);
}
#define HW_RD_REG32(addr) (uint32_t)(HW_RD_REG32_RAW((uint32_t)(addr)))
#define HW_WR_REG32(addr, value) (HW_WR_REG32_RAW((uint32_t)(addr), (uint32_t)(value)))
#define HW_RD_REG16(addr) (HW_RD_REG16_RAW((uint32_t)(addr)))
#define HW_WR_REG16(addr, value) (HW_WR_REG16_RAW((uint32_t)(addr), (uint16_t)(value)))
#define HW_GET_FIELD(regVal, REG_FIELD) (((regVal) & (uint32_t)REG_FIELD##_MASK) >> (uint32_t)REG_FIELD##_SHIFT)
#define HW_SET_FIELD32(regVal, REG_FIELD, fieldVal) \
  ((regVal) = ((regVal) & (uint32_t)(~(uint32_t)REG_FIELD##_MASK)) | \
              ((((uint32_t)(fieldVal)) << (uint32_t)REG_FIELD##_SHIFT) & (uint32_t)REG_FIELD##_MASK))
#define HW_SET_FIELD16(regVal, REG_FIELD, fieldVal) \
  ((regVal) = ((regVal) & (uint16_t)(~(uint16_t)REG_FIELD##_MASK)) | \
              ((((uint16_t)(fieldVal)) << (uint16_t)REG_FIELD##_SHIFT) & (uint16_t)REG_FIELD##_MASK))
#define HW_WR_FIELD32(regAddr, REG_FIELD, fieldVal) \
  (HW_WR_FIELD32_RAW((uint32_t)(regAddr), (uint32_t)REG_FIELD##_MASK, (uint32_t)REG_FIELD##_SHIFT, (uint32_t)(fieldVal)))
#define HW_WR_FIELD16(regAddr, REG_FIELD, fieldVal) \
  (HW_WR_FIELD16_RAW((uint32_t)(regAddr), (uint16_t)REG_FIELD##_MASK, (uint32_t)REG_FIELD##_SHIFT, (uint16_t)(fieldVal)))
#define HW_RD_FIELD32(regAddr, REG_FIELD) \
  (HW_RD_FIELD32_RAW((uint32_t)(regAddr), (uint32_t)REG_FIELD##_MASK, (uint32_t)REG_FIELD##_SHIFT))
#define HW_RD_FIELD16(regAddr, REG_FIELD) \
  (HW_RD_FIELD16_RAW((uint32_t)(regAddr), (uint16_t)REG_FIELD##_MASK, (uint32_t)REG_FIELD##_SHIFT))
#endif
