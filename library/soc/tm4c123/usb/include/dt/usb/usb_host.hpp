// SPDX-License-Identifier: Apache-2.0
// SystemC USB host for tests: dt::usb::HostStub driven from SystemC threads.
//   - waits for the device's D+ pull-up (attach port), then enumerates it
//     (auto_enumerate) and keeps the bus alive with a SOF every 1 ms;
//   - answers remote wake-up with a Resume after 20 ms (USB 2.0 7.1.7.7);
//   - test threads use host() for transfers once enumerated() is true
//     (wait(host.enumerated_event()) first). Calls must come from SC_THREADs.
#pragma once

#include <systemc>
#include <tlm>
#include <tlm_utils/simple_initiator_socket.h>

#include "dt/common/signal.hpp"
#include "dt/usb/usb_host_stub.hpp"
#include "dt/usb/usb_txn_tlm.hpp"

namespace dt::usb {

struct UsbHostParams {
  bool auto_enumerate = true;
  bool sof = true;
  HostConfig host;
};

class UsbHost : public sc_core::sc_module, private HostLink {
 public:
  tlm_utils::simple_initiator_socket<UsbHost> usb;
  dt::common::SignalInPort attach;          // device D+ pull-up
  dt::common::SignalInPort remote_wakeup;   // device resume signalling

  SC_HAS_PROCESS(UsbHost);
  UsbHost(sc_core::sc_module_name name, const UsbHostParams& p = UsbHostParams{});

  HostStub& host() { return stub_; }
  bool enumerated() const { return enumerated_; }
  bool enumeration_failed() const { return failed_; }
  const sc_core::sc_event& enumerated_event() const { return enum_ev_; }
  void suspend_bus();   // stop SOF + Suspend event (call from a thread)
  void resume_bus();

 private:
  void transact(UsbTxn& t) override;
  void bus_event(BusEvent e, uint16_t frame) override;
  void wait_s(double s) override { wait(sc_core::sc_time(s, sc_core::SC_SEC)); }
  bool device_attached() override { return attach.size() > 0 && attach->read(); }
  void send(UsbTxnExtension& e);
  void enum_thread();
  void sof_thread();
  void wake_thread();

  UsbHostParams p_;
  HostStub stub_;
  bool enumerated_ = false, failed_ = false, sof_on_ = false;
  uint16_t frame_ = 0;
  sc_core::sc_event enum_ev_, sof_kick_;
};

}  // namespace dt::usb
