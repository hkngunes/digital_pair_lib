// SPDX-License-Identifier: Apache-2.0
#include "dt/fpga/cyclone5/as_flash_share.hpp"

#include <algorithm>

namespace dt::fpga::cyclone5 {

AsFlashShare::AsFlashShare(sc_core::sc_module_name n)
    : sc_module(n), fpga("fpga"), host("host"), flash("flash"), fpga_active("fpga_active"), pub_(name()) {
  fpga.register_b_transport(this, &AsFlashShare::from_fpga);
  host.register_b_transport(this, &AsFlashShare::from_host);
}

void AsFlashShare::from_fpga(tlm::tlm_generic_payload& gp, sc_core::sc_time& d) {
  ++nf_;
  flash->b_transport(gp, d);
}

void AsFlashShare::from_host(tlm::tlm_generic_payload& gp, sc_core::sc_time& d) {
  ++nh_;
  if (dt::common::read_or(fpga_active, false)) {
    ++nc_;
    std::fill(gp.get_data_ptr(), gp.get_data_ptr() + gp.get_data_length(), uint8_t{0xFF});
    gp.set_response_status(tlm::TLM_OK_RESPONSE);
    if (pub_.enabled(dt::obs::Level::Warn))
      pub_.emit(sc_core::sc_time_stamp().to_seconds(), "as_bus_conflict",
                {{"bytes", std::to_string(gp.get_data_length())}}, dt::obs::Level::Warn);
    return;
  }
  flash->b_transport(gp, d);
}

}  // namespace dt::fpga::cyclone5
