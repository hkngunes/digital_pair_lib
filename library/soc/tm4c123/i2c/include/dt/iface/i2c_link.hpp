// SPDX-License-Identifier: Apache-2.0
// Transaction-level I2C link (PROPOSAL for library/common, see
// library/common/PROPOSALS_ssi_i2c.md P-3). Local copy until the common layer
// owner accepts it. Manifest protocol name: i2c_link.
//
//   I2C1  One b_transport = one bus phase. I2cExtension::op says which:
//         Start (START or repeated START plus the address byte and its ACK bit),
//         Write (one byte master -> slave plus the slave's ACK bit),
//         Read  (one byte slave -> master plus the master's ACK bit),
//         Stop  (STOP condition).
//   I2C2  The extension is mandatory; data_ptr holds 1 byte that mirrors
//         I2cExtension::data; command = TLM_IGNORE_COMMAND.
//   I2C3  The master calls when the phase has been clocked out (end of the ninth
//         clock) with delay = 0. A slave MAY call wait() to stretch the clock
//         (allowed on this link only, unlike the register bus rule B6); it must
//         give up after stretch_limit_s when that is > 0 and set timed_out.
//   I2C4  Results: Start/Write -> ack = slave acknowledged. Read -> slave fills
//         data; the master states its own ACK/NACK in ack before the call.
//         Nobody answering = NACK; an undriven byte reads 0xFF.
//   I2C5  Addresses are 7 bit (addr), read = R/W bit. 10-bit addressing and the
//         general call are not covered yet.
//   I2C6  An I2C bus with several masters/slaves is the I2cBus component
//         (dt/i2c/i2c_bus.hpp): it broadcasts Start to every slave, keeps the
//         acknowledging slave(s) until Stop, and answers arb_lost to a master that
//         starts while another one owns the bus. Point-to-point binding without
//         the bus is allowed for one master and one slave.
//   I2C7  scl_hz is the master's SCL rate; high_speed marks Hs-mode (3.4 MHz
//         class) transfers after the master code. Slaves may check both.
#pragma once

#include <cstdint>
#include <tlm>

namespace dt::iface {

enum class I2cOp : uint8_t { Start = 0, Write = 1, Read = 2, Stop = 3 };

inline const char* i2c_op_name(I2cOp op) {
  switch (op) {
    case I2cOp::Start: return "start";
    case I2cOp::Write: return "write";
    case I2cOp::Read: return "read";
    default: return "stop";
  }
}

struct I2cExtension : tlm::tlm_extension<I2cExtension> {
  I2cOp op = I2cOp::Start;
  uint8_t addr = 0;              // 7-bit address (Start)
  bool read = false;             // R/W bit of the address byte (Start)
  uint8_t data = 0xFF;           // Write: master's byte; Read: slave's byte
  bool ack = false;              // see I2C4
  double scl_hz = 0;             // I2C7
  bool high_speed = false;       // I2C7
  unsigned master_id = 0;
  double stretch_limit_s = 0;    // I2C3, 0 = wait forever
  bool timed_out = false;        // set by the slave (I2C3)
  bool arb_lost = false;         // set by the bus (I2C6)

  tlm::tlm_extension_base* clone() const override { return new I2cExtension(*this); }
  void copy_from(const tlm::tlm_extension_base& o) override { *this = static_cast<const I2cExtension&>(o); }
};

// Fill a payload for one phase (helper for masters and the bus).
inline void make_i2c_payload(tlm::tlm_generic_payload& gp, I2cExtension& ext, unsigned char* byte) {
  *byte = ext.data;
  gp.set_command(tlm::TLM_IGNORE_COMMAND);
  gp.set_address(ext.addr);
  gp.set_data_ptr(byte);
  gp.set_data_length(1);
  gp.set_streaming_width(1);
  gp.set_byte_enable_ptr(nullptr);
  gp.set_response_status(tlm::TLM_INCOMPLETE_RESPONSE);
  gp.set_extension(&ext);
}

// Detaches a stack-allocated extension when the payload goes out of scope, also
// when SystemC unwinds a blocked thread at the end of the simulation (the payload
// destructor would otherwise free() the stack object).
template <typename E>
struct ExtensionGuard {
  tlm::tlm_generic_payload& gp;
  E* ext;
  ~ExtensionGuard() { if (gp.get_extension<E>() == ext) gp.clear_extension(ext); }
};

}  // namespace dt::iface
