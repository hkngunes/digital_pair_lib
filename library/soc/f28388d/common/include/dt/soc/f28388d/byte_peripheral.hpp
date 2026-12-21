// SPDX-License-Identifier: Apache-2.0
// "Byte peripherals" of the F2838x (and F2837x) C28x side: DCAN and MCAN.
//
// These units sit behind a byte-addressed bridge. Seen from the C28x the frame is
// still word addressed, but one C28x word address = one peripheral BYTE address:
// CPU word address (frame base + n) reaches peripheral byte offset n. This is why
// C2000Ware uses byte offsets with word bases (CANA_BASE + CAN_O_ES) and the
// accessors HWREGH (16 bit), HWREG_BP (__byte_peripheral_32, one 32-bit access)
// and HWREGB (__byte, one byte) [C2KW hw_types.h, can.h]. Assumption BP-1: a C28x
// 16-bit access at word offset n is a 16-bit access to bytes n, n+1; a 32-bit
// access (even n) covers bytes n..n+3; a byte access covers byte n.
//
// BytePeripheral is the interface the DCAN / MCAN cores implement (byte offsets,
// size 1, 2 or 4, little endian, time in picoseconds). BytePeripheralFrame adapts
// one to dt::soc::c2000::Peripheral for a DeviceBase frame. DeviceBase gives a
// peripheral only 16-bit word accesses today, a 32-bit CPU access arriving as two
// 16-bit accesses (n, n+1). On a byte peripheral the second half must go to bytes
// n+2..n+3, not n+1, so the adapter offers read32/write32/read8/write8 for the
// device to call (integration note BP-2 in the READMEs). The 16-bit path works
// as is: write(n) = 16-bit write at byte n.
#pragma once

#include <cstdint>

#include "dt/soc/c2000/periph.hpp"

namespace dt::soc::f28388d {

using Ps = uint64_t;

class BytePeripheral {
 public:
  virtual ~BytePeripheral() = default;
  virtual uint32_t read(uint32_t byte_off, unsigned size, Ps now) = 0;
  virtual void write(uint32_t byte_off, uint32_t value, unsigned size, Ps now) = 0;
  virtual uint32_t peek(uint32_t byte_off, unsigned size) const = 0;  // no side effects
  virtual void reset(Ps now) = 0;
  virtual Ps next_deadline() const = 0;  // absolute ps, ~0 = none
  virtual void advance(Ps now) = 0;
};

class BytePeripheralFrame : public dt::soc::c2000::Peripheral {
 public:
  BytePeripheralFrame(const char* kind, BytePeripheral& p) : kind_(kind), p_(p) {}
  const char* kind() const override { return kind_; }
  uint16_t read(uint32_t off, const dt::soc::c2000::BusCtx& c) override {
    return uint16_t(c.debug ? p_.peek(off, 2) : p_.read(off, 2, now_));
  }
  void write(uint32_t off, uint16_t v, const dt::soc::c2000::BusCtx&) override { p_.write(off, v, 2, now_); }
  void reset() override { p_.reset(now_); }
  void advance(uint64_t ps) override { now_ += ps; p_.advance(now_); }
  uint64_t ps_to_event() const override {
    const Ps d = p_.next_deadline();
    return d == ~Ps(0) ? ~uint64_t(0) : (d > now_ ? d - now_ : 0);
  }
  // BP-2: whole-register and byte accesses (word offset = byte offset).
  uint32_t read32(uint32_t off) { return p_.read(off, 4, now_); }
  void write32(uint32_t off, uint32_t v) { p_.write(off, v, 4, now_); }
  uint8_t read8(uint32_t off) { return uint8_t(p_.read(off, 1, now_)); }
  void write8(uint32_t off, uint8_t v) { p_.write(off, v, 1, now_); }
  Ps now() const { return now_; }

 private:
  const char* kind_;
  BytePeripheral& p_;
  Ps now_ = 0;
};

}  // namespace dt::soc::f28388d
