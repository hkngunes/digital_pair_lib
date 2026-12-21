// SPDX-License-Identifier: Apache-2.0
// Test-only serial NOR flash stand-in (spi_frame target): READ 0x03, FAST_READ 0x0B, and their
// 4-byte-address forms 0x13 / 0x0C. Enough to test the Cyclone V AS boot without depending on
// the real flash model (MT25QL256, separate task). mem() is what a host would have programmed.
#pragma once

#include <tlm_utils/simple_target_socket.h>

#include <algorithm>
#include <cstdint>
#include <vector>

struct SpiNorStub : sc_core::sc_module {
  tlm_utils::simple_target_socket<SpiNorStub> spi{"spi"};
  std::vector<uint8_t> mem;
  uint64_t frames = 0, bytes_read = 0;
  uint8_t last_cmd = 0;
  SpiNorStub(sc_core::sc_module_name n, size_t size) : sc_module(n), mem(size, 0xFF) {
    spi.register_b_transport(this, &SpiNorStub::bt);
  }
  void program(size_t at, const std::vector<uint8_t>& d) { std::copy(d.begin(), d.end(), mem.begin() + at); }
  void erase_all() { std::fill(mem.begin(), mem.end(), 0xFF); }
  void bt(tlm::tlm_generic_payload& gp, sc_core::sc_time&) {
    ++frames;
    uint8_t* p = gp.get_data_ptr();
    const size_t n = gp.get_data_length();
    last_cmd = n ? p[0] : 0;
    unsigned ab = 0, dummy = 0;
    switch (last_cmd) {
      case 0x03: ab = 3; break;
      case 0x0B: ab = 3; dummy = 1; break;
      case 0x13: ab = 4; break;
      case 0x0C: ab = 4; dummy = 1; break;
      default: std::fill(p, p + n, 0xFF); gp.set_response_status(tlm::TLM_OK_RESPONSE); return;
    }
    uint64_t a = 0;
    for (unsigned i = 0; i < ab; ++i) a = (a << 8) | p[1 + i];
    const size_t head = 1 + ab + dummy;
    std::fill(p, p + std::min(head, n), 0xFF);
    for (size_t i = head; i < n; ++i) p[i] = mem[(a + i - head) % mem.size()];
    bytes_read += n > head ? n - head : 0;
    gp.set_response_status(tlm::TLM_OK_RESPONSE);
  }
};
