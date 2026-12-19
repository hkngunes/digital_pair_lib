// SPDX-License-Identifier: Apache-2.0
// TLM transport for the usb_txn link (rules W1..W6 in usb_txn.hpp, W7 below).
//  W7  The host owns an initiator socket, the device a target socket. Every
//      b_transport carries a UsbTxnExtension (mandatory): either one transaction
//      (answered in place: result, IN data, data1) or one bus event. The device
//      never calls the host; attach and remote wake-up are bool signals.
#pragma once

#include <tlm>

#include "dt/usb/usb_txn.hpp"

namespace dt::usb {

struct UsbTxnExtension : tlm::tlm_extension<UsbTxnExtension> {
  bool is_event = false;
  UsbTxn txn;
  BusEvent event = BusEvent::Sof;
  uint16_t frame = 0;
  tlm::tlm_extension_base* clone() const override { return new UsbTxnExtension(*this); }
  void copy_from(const tlm::tlm_extension_base& e) override { *this = static_cast<const UsbTxnExtension&>(e); }
};

}  // namespace dt::usb
