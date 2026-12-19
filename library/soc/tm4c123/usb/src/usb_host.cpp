// SPDX-License-Identifier: Apache-2.0
#include "dt/usb/usb_host.hpp"

#include "dt/common/bus.hpp"

namespace dt::usb {

using namespace sc_core;

UsbHost::UsbHost(sc_module_name name, const UsbHostParams& p)
    : sc_module(name), usb("usb"), attach("attach"), remote_wakeup("remote_wakeup"), p_(p),
      stub_(*this, p.host) {
  SC_THREAD(enum_thread);
  SC_THREAD(sof_thread);
  SC_THREAD(wake_thread);
}

void UsbHost::send(UsbTxnExtension& e) {
  tlm::tlm_generic_payload gp;
  uint8_t dummy[8] = {};
  dt::common::make_access(gp, tlm::TLM_WRITE_COMMAND, 0, dummy, 8);
  gp.set_extension(&e);
  sc_time d = SC_ZERO_TIME;
  usb->b_transport(gp, d);
  gp.clear_extension(&e);
}

void UsbHost::transact(UsbTxn& t) {
  UsbTxnExtension e;
  e.txn = t;
  send(e);
  t = e.txn;
  wait(sc_time(t.bus_time_s(), SC_SEC));
}

void UsbHost::bus_event(BusEvent ev, uint16_t frame) {
  UsbTxnExtension e;
  e.is_event = true; e.event = ev; e.frame = frame;
  send(e);
  if (ev == BusEvent::ResetEnd || ev == BusEvent::Resume) { sof_on_ = p_.sof; sof_kick_.notify(SC_ZERO_TIME); }
  if (ev == BusEvent::Suspend || ev == BusEvent::ResetStart) sof_on_ = false;
}

void UsbHost::suspend_bus() { bus_event(BusEvent::Suspend, 0); }
void UsbHost::resume_bus() { bus_event(BusEvent::Resume, 0); }

void UsbHost::enum_thread() {
  if (!p_.auto_enumerate) return;
  if (!stub_.wait_attach(10.0)) { failed_ = true; enum_ev_.notify(SC_ZERO_TIME); return; }
  enumerated_ = stub_.enumerate();
  failed_ = !enumerated_;
  enum_ev_.notify(SC_ZERO_TIME);
}

void UsbHost::sof_thread() {
  while (true) {
    if (!sof_on_) { wait(sof_kick_); continue; }
    wait(1, SC_MS);
    if (!sof_on_ || !device_attached()) continue;
    UsbTxnExtension e;
    e.is_event = true; e.event = BusEvent::Sof; e.frame = frame_;
    frame_ = (frame_ + 1) & 0x7FF;
    send(e);
  }
}

void UsbHost::wake_thread() {
  if (remote_wakeup.size() == 0) return;
  while (true) {
    wait(remote_wakeup->posedge_event());
    wait(20, SC_MS);
    resume_bus();
  }
}

}  // namespace dt::usb
