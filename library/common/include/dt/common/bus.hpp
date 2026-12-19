// SPDX-License-Identifier: Apache-2.0
// "bus" interface (architecture doc section 3): TLM-2.0 base protocol, loosely timed.
//
// Conventions every bus component in the library follows (COMMON_INTERFACES.md):
//  B1  Blocking transport (b_transport) is required; nb_transport is not used.
//      transport_dbg should be implemented (loader, debugger, test system use it)
//      and must have no side effects (no FIFO pops, no clear-on-read).
//  B2  Addresses seen by a target are OFFSETS from the start of its mapped
//      window. The router (dt::common::BusRouter) subtracts the base.
//  B3  Data is little-endian (all supported targets so far are LE). A 32-bit
//      access at offset o carries bytes o..o+3 in data_ptr[0..3].
//  B4  Byte enables are optional; a target that does not support them returns
//      TLM_BYTE_ENABLE_ERROR_RESPONSE. Streaming width == data length.
//  B5  Response status mapping:
//        TLM_OK_RESPONSE               access done
//        TLM_ADDRESS_ERROR_RESPONSE    nothing at that address (router) or a
//                                      reserved/unimplemented register -> CPU bus fault
//        TLM_GENERIC_ERROR_RESPONSE    slave error (e.g. peripheral clock gated)
//        TLM_COMMAND_ERROR_RESPONSE    command not allowed (e.g. write to ROM)
//        TLM_BURST_ERROR_RESPONSE      access size not supported
//      A CPU model turns any non-OK response into a precise bus fault
//      (or imprecise for buffered writes, at its own choice).
//  B6  Delay: targets ADD their access latency to the delay argument and do not
//      call wait() inside b_transport (pure LT). The initiator decides when to sync.
//  B7  DMI is optional and only for plain memories (RAM/flash read). The router
//      translates DMI ranges back to global addresses.
//  B8  Initiators attach BusAttr (below) when they know it. Targets must work
//      without it (treat as privileged data access from master 0).
#pragma once

#include <cstdint>
#include <cstring>
#include <tlm>

namespace dt::common {

// Optional TLM extension describing who makes the access.
struct BusAttr : tlm::tlm_extension<BusAttr> {
  uint32_t master_id = 0;      // board-unique initiator number (e.g. CPU=0, uDMA=1)
  bool privileged = true;      // false: unprivileged (thread mode, CONTROL.nPRIV=1)
  bool instruction = false;    // instruction fetch
  bool exclusive = false;      // LDREX/STREX family
  bool debug = false;          // debugger/loader access (also used with transport_dbg)

  tlm::tlm_extension_base* clone() const override { return new BusAttr(*this); }
  void copy_from(const tlm::tlm_extension_base& o) override { *this = static_cast<const BusAttr&>(o); }
};

// Little-endian helpers for payload data.
inline uint64_t load_le(const unsigned char* p, unsigned len) {
  uint64_t v = 0;
  for (unsigned i = 0; i < len && i < 8; ++i) v |= static_cast<uint64_t>(p[i]) << (8 * i);
  return v;
}
inline void store_le(unsigned char* p, unsigned len, uint64_t v) {
  for (unsigned i = 0; i < len && i < 8; ++i) p[i] = static_cast<unsigned char>(v >> (8 * i));
}

// Convenience: fill a generic payload for a simple access.
inline void make_access(tlm::tlm_generic_payload& gp, tlm::tlm_command cmd, uint64_t addr,
                        unsigned char* data, unsigned len) {
  gp.set_command(cmd);
  gp.set_address(addr);
  gp.set_data_ptr(data);
  gp.set_data_length(len);
  gp.set_streaming_width(len);
  gp.set_byte_enable_ptr(nullptr);
  gp.set_byte_enable_length(0);
  gp.set_dmi_allowed(false);
  gp.set_response_status(tlm::TLM_INCOMPLETE_RESPONSE);
}

}  // namespace dt::common
