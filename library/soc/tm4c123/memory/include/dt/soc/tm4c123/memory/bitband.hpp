// SPDX-License-Identifier: Apache-2.0
// Cortex-M4 bit-banding address arithmetic [ARM v7-M ARM B3.5.3, DS? 2.4.5]:
//   alias = alias_base + (byte_offset * 32) + (bit_number * 4)
// Reads of an alias word return 0 or 1; writes of bit 0 set/clear the bit with
// a read-modify-write of the bit-band region.
//
// On TM4C123 both regions are bit-banded: SRAM 0x20000000 -> alias 0x22000000,
// peripherals 0x40000000 -> alias 0x42000000. The SystemC bridge
// (Tm4c123Memory::bitband_*) uses these helpers; a CPU model that implements
// bit-banding itself can use them too and simply not map the bridge windows.
#pragma once

#include <cstdint>

namespace dt::soc::tm4c123::memory {

struct BitbandRef {
  uint32_t region_offset;  // offset of the (len-aligned) target access in the bit-band region
  unsigned bit;            // bit inside that access, 0..len*8-1
};

// alias_offset: offset from the alias base. len: 1, 2 or 4 (same access size is
// used on the region, A-21). Returns the region access.
inline BitbandRef bitband_ref(uint32_t alias_offset, unsigned len) {
  const uint32_t word_index = alias_offset >> 2;
  const uint32_t byte_off = word_index >> 3;
  const unsigned bit_in_byte = word_index & 7u;
  const uint32_t aligned = byte_off & ~(static_cast<uint32_t>(len) - 1u);
  return {aligned, (byte_off - aligned) * 8u + bit_in_byte};
}

inline uint32_t bitband_alias_address(uint32_t alias_base, uint32_t byte_offset, unsigned bit) {
  return alias_base + byte_offset * 32u + bit * 4u;
}

}  // namespace dt::soc::tm4c123::memory
