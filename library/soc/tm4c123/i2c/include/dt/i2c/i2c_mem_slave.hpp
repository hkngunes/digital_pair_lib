// SPDX-License-Identifier: Apache-2.0
// Generic register-file I2C slave on the i2c_link (EEPROM / sensor register map
// pattern): after an address+W, the first pointer_bytes bytes set the register
// pointer (big endian), later bytes are written there; reads return mem[pointer]
// and auto-increment (wrapping at size). Useful as a stand-in for I2C sensors and
// for tests. Optional per-byte clock stretching.
#pragma once

#include <systemc>
#include <tlm>
#include <tlm_utils/simple_target_socket.h>

#include <cstdint>
#include <vector>

#include "dt/iface/i2c_link.hpp"
#include "dt/obs/hub.hpp"

namespace dt::i2c {

class I2cMemSlave : public sc_core::sc_module {
 public:
  struct Params {
    uint8_t address = 0x50;
    unsigned size = 256;
    unsigned pointer_bytes = 1;   // 0 = no pointer (plain byte FIFO-like device), 1 or 2
    double stretch_s = 0;         // clock stretch per data byte
    double max_scl_hz = 1e6;      // faster SCL -> event scl_too_fast
  };

  tlm_utils::simple_target_socket<I2cMemSlave> i2c;

  I2cMemSlave(sc_core::sc_module_name name, const Params& p);

  std::vector<uint8_t>& mem() { return mem_; }
  unsigned pointer() const { return ptr_; }
  dt::obs::Publisher& publisher() { return pub_; }

 private:
  void b_transport(tlm::tlm_generic_payload& gp, sc_core::sc_time& delay);

  Params params_;
  std::vector<uint8_t> mem_;
  unsigned ptr_ = 0;
  bool active_ = false, reading_ = false;
  unsigned ptr_bytes_seen_ = 0;
  dt::obs::Publisher pub_;
};

}  // namespace dt::i2c
