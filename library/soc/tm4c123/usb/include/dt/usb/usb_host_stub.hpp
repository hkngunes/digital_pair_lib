// SPDX-License-Identifier: Apache-2.0
// Host-side USB test stub: enumerates a device over the dt::usb transaction link
// (W1..W6) and talks to it like a PC would (control, bulk, interrupt transfers,
// CDC-ACM and HID helpers). Plain C++; time passes through HostLink::wait_s, so
// the same stub runs in a core-level test loop or inside a SystemC thread
// (dt::usb::UsbHost).
//
//   HostStub h(link);
//   if (h.wait_attach(1.0) && h.enumerate()) {
//     h.is_cdc();  h.product();  h.cdc_set_line_coding(115200);
//     h.cdc_write("hello");  auto r = h.cdc_read(64, 0.1);
//   }
#pragma once

#include <cstdint>
#include <map>
#include <string>
#include <vector>

#include "dt/usb/usb_txn.hpp"

namespace dt::usb {

struct HostLink {
  virtual ~HostLink() = default;
  virtual void transact(UsbTxn& t) = 0;                    // one transaction (adds its bus time)
  virtual void bus_event(BusEvent e, uint16_t frame) = 0;  // reset / suspend / resume (SOF is the link's job)
  virtual void wait_s(double s) = 0;                       // let simulated time pass
  virtual bool device_attached() = 0;
};

struct HostConfig {
  uint8_t address = 7;              // address given with SET_ADDRESS
  double nak_retry_s = 20e-6;       // pause between NAKed attempts
  double transfer_timeout_s = 0.5;  // per transaction (USB 2.0 9.2.6.4: 500 ms for control)
  double reset_s = 0.010;           // bus reset length
  double recovery_s = 0.002;        // after SET_ADDRESS
  double attach_debounce_s = 0.010; // after D+ pull-up seen (spec 100 ms; shortened)
  unsigned timeout_retries = 3;     // no-answer retries before giving up
};

struct EndpointInfo { uint8_t address = 0, attributes = 0, interval = 0; uint16_t max_packet = 0;
                      bool in() const { return address & 0x80; } uint8_t type() const { return attributes & 3; } };
struct InterfaceInfo { uint8_t number = 0, alt = 0, cls = 0, subclass = 0, protocol = 0; uint16_t hid_report_len = 0;
                       std::vector<EndpointInfo> endpoints; };

struct ControlResult {
  Handshake status = Handshake::Timeout;   // Ack = success
  std::vector<uint8_t> data;
  bool ok() const { return status == Handshake::Ack; }
};

class HostStub {
 public:
  explicit HostStub(HostLink& link, HostConfig cfg = {}) : link_(link), cfg_(cfg) {}

  bool wait_attach(double timeout_s);
  void bus_reset();
  void suspend() { link_.bus_event(BusEvent::Suspend, 0); }
  void resume() { link_.bus_event(BusEvent::Resume, 0); }
  ControlResult control(const SetupPacket& s, const std::vector<uint8_t>& out = {});
  bool enumerate();  // reset, descriptors, SET_ADDRESS, strings, SET_CONFIGURATION(1)

  // ---- After enumeration ------------------------------------------------------------
  uint8_t address() const { return addr_; }
  const std::vector<uint8_t>& device_descriptor() const { return dev_desc_; }
  const std::vector<uint8_t>& config_descriptor() const { return cfg_desc_; }
  const std::vector<InterfaceInfo>& interfaces() const { return ifaces_; }
  uint16_t vid() const { return dev_desc_.size() >= 12 ? uint16_t(dev_desc_[8] | dev_desc_[9] << 8) : 0; }
  uint16_t pid() const { return dev_desc_.size() >= 12 ? uint16_t(dev_desc_[10] | dev_desc_[11] << 8) : 0; }
  const std::string& manufacturer() const { return manufacturer_; }
  const std::string& product() const { return product_; }
  const std::string& serial() const { return serial_; }
  bool is_cdc() const;   // CDC-ACM communication + data interfaces
  bool is_hid() const;
  const EndpointInfo* find_endpoint(uint8_t cls, bool in, uint8_t type) const;

  // ---- Transfers --------------------------------------------------------------------
  Handshake out_transfer(uint8_t ep, const std::vector<uint8_t>& data, uint16_t max_packet);
  std::vector<uint8_t> in_transfer(uint8_t ep, size_t max_len, uint16_t max_packet, double timeout_s,
                                   Handshake* status = nullptr);
  void clear_toggles(uint8_t ep_addr) { toggle_[ep_addr] = false; }

  // ---- Class helpers ------------------------------------------------------------------
  bool cdc_set_line_coding(uint32_t baud, uint8_t stop_bits = 0, uint8_t parity = 0, uint8_t data_bits = 8);
  std::vector<uint8_t> cdc_get_line_coding();
  bool cdc_set_control_line_state(bool dtr, bool rts);
  bool cdc_write(const std::string& s);
  std::string cdc_read(size_t max_len, double timeout_s);
  std::vector<uint8_t> cdc_notification(double timeout_s);
  std::vector<uint8_t> hid_report_descriptor();
  std::vector<uint8_t> hid_read_report(double timeout_s);

  const std::vector<std::string>& log() const { return log_; }
  const std::string& last_error() const { return error_; }

 private:
  Handshake txn(UsbTxn& t, double timeout_s);
  ControlResult get_descriptor(uint8_t type, uint8_t index, uint16_t len, uint16_t lang = 0);
  std::string get_string(uint8_t index);
  void parse_config();
  void fail(const std::string& e) { error_ = e; log_.push_back("ERROR " + e); }

  HostLink& link_;
  HostConfig cfg_;
  uint8_t addr_ = 0;
  uint16_t ep0_mps_ = 8;
  uint16_t lang_ = 0x0409;
  std::vector<uint8_t> dev_desc_, cfg_desc_;
  std::vector<InterfaceInfo> ifaces_;
  std::string manufacturer_, product_, serial_;
  std::map<uint8_t, bool> toggle_;   // per endpoint address (bit 7 = IN)
  std::vector<std::string> log_;
  std::string error_;
};

}  // namespace dt::usb
