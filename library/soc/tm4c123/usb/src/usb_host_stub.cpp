// SPDX-License-Identifier: Apache-2.0
#include "dt/usb/usb_host_stub.hpp"

#include <algorithm>
#include <cstdio>

namespace dt::usb {

namespace {
std::string hx(unsigned v) { char b[12]; std::snprintf(b, sizeof b, "0x%02X", v); return b; }
}  // namespace

bool HostStub::wait_attach(double timeout_s) {
  for (double t = 0; t < timeout_s; t += 1e-3) {
    if (link_.device_attached()) {
      link_.wait_s(cfg_.attach_debounce_s);
      if (link_.device_attached()) { log_.push_back("attach"); return true; }
    }
    link_.wait_s(1e-3);
  }
  fail("device did not attach");
  return false;
}

void HostStub::bus_reset() {
  link_.bus_event(BusEvent::ResetStart, 0);
  link_.wait_s(cfg_.reset_s);
  link_.bus_event(BusEvent::ResetEnd, 0);
  link_.wait_s(1e-3);
  addr_ = 0;
  toggle_.clear();
  log_.push_back("bus reset");
}

Handshake HostStub::txn(UsbTxn& t, double timeout_s) {
  unsigned no_answer = 0;
  const std::vector<uint8_t> payload = t.data;
  for (double waited = 0;; waited += cfg_.nak_retry_s) {
    t.data = payload;
    link_.transact(t);
    if (t.result == Handshake::Nak) {
      if (waited >= timeout_s) return Handshake::Nak;
      link_.wait_s(cfg_.nak_retry_s);
      continue;
    }
    if (t.result == Handshake::Timeout) {
      if (++no_answer > cfg_.timeout_retries) return Handshake::Timeout;
      link_.wait_s(cfg_.nak_retry_s);
      continue;
    }
    return t.result;
  }
}

ControlResult HostStub::control(const SetupPacket& s, const std::vector<uint8_t>& out) {
  ControlResult r;
  UsbTxn st;
  st.pid = Pid::Setup; st.addr = addr_; st.ep = 0; st.data1 = false; st.data = s.bytes();
  r.status = txn(st, cfg_.transfer_timeout_s);
  if (r.status != Handshake::Ack) { fail("SETUP " + std::string(handshake_name(r.status))); return r; }
  bool tog = true;
  if (s.wLength > 0 && s.device_to_host()) {
    while (r.data.size() < s.wLength) {
      UsbTxn in;
      in.pid = Pid::In; in.addr = addr_; in.ep = 0;
      r.status = txn(in, cfg_.transfer_timeout_s);
      if (r.status != Handshake::Ack) return r;
      if (in.data1 != tog) continue;  // repeated packet
      tog = !tog;
      r.data.insert(r.data.end(), in.data.begin(), in.data.end());
      if (in.data.size() < ep0_mps_) break;  // short packet ends the data stage
    }
    if (r.data.size() > s.wLength) r.data.resize(s.wLength);
    UsbTxn status;  // status stage: zero-length OUT, DATA1
    status.pid = Pid::Out; status.addr = addr_; status.ep = 0; status.data1 = true;
    r.status = txn(status, cfg_.transfer_timeout_s);
  } else {
    size_t pos = 0;
    while (pos < out.size()) {
      UsbTxn o;
      o.pid = Pid::Out; o.addr = addr_; o.ep = 0; o.data1 = tog;
      const size_t n = std::min<size_t>(ep0_mps_, out.size() - pos);
      o.data.assign(out.begin() + pos, out.begin() + pos + n);
      r.status = txn(o, cfg_.transfer_timeout_s);
      if (r.status != Handshake::Ack) return r;
      tog = !tog;
      pos += n;
    }
    UsbTxn status;  // status stage: zero-length IN
    status.pid = Pid::In; status.addr = addr_; status.ep = 0;
    r.status = txn(status, cfg_.transfer_timeout_s);
    if (r.status == Handshake::Ack && !status.data.empty()) r.status = Handshake::Timeout;  // must be zero length
  }
  if (!r.ok()) fail("control " + hx(s.bmRequestType) + "/" + hx(s.bRequest) + " status " + handshake_name(r.status));
  return r;
}

ControlResult HostStub::get_descriptor(uint8_t type, uint8_t index, uint16_t len, uint16_t lang) {
  SetupPacket s;
  s.bmRequestType = 0x80; s.bRequest = 6; s.wValue = uint16_t(type << 8 | index); s.wIndex = lang; s.wLength = len;
  return control(s);
}

std::string HostStub::get_string(uint8_t index) {
  if (!index) return {};
  ControlResult r = get_descriptor(3, index, 255, lang_);
  if (!r.ok() || r.data.size() < 2) return {};
  std::string s;
  for (size_t i = 2; i + 1 < r.data.size() && i < r.data[0]; i += 2) s.push_back(r.data[i + 1] ? '?' : char(r.data[i]));
  return s;
}

bool HostStub::enumerate() {
  bus_reset();
  ep0_mps_ = 8;
  ControlResult r = get_descriptor(1, 0, 8);  // first 8 bytes at address 0 (like Windows/Linux)
  if (!r.ok() || r.data.size() < 8) { fail("GET_DESCRIPTOR(device, 8) failed"); return false; }
  ep0_mps_ = r.data[7];
  log_.push_back("ep0 max packet " + std::to_string(ep0_mps_));
  bus_reset();
  SetupPacket sa;
  sa.bmRequestType = 0x00; sa.bRequest = 5; sa.wValue = cfg_.address;
  if (!control(sa).ok()) { fail("SET_ADDRESS failed"); return false; }
  link_.wait_s(cfg_.recovery_s);
  addr_ = cfg_.address;
  log_.push_back("address " + std::to_string(addr_));
  r = get_descriptor(1, 0, 18);
  if (!r.ok() || r.data.size() != 18) { fail("GET_DESCRIPTOR(device) failed"); return false; }
  dev_desc_ = r.data;
  r = get_descriptor(2, 0, 9);
  if (!r.ok() || r.data.size() != 9) { fail("GET_DESCRIPTOR(config, 9) failed"); return false; }
  const uint16_t total = uint16_t(r.data[2] | r.data[3] << 8);
  r = get_descriptor(2, 0, total);
  if (!r.ok() || r.data.size() != total) { fail("GET_DESCRIPTOR(config) failed"); return false; }
  cfg_desc_ = r.data;
  parse_config();
  r = get_descriptor(3, 0, 255);
  if (r.ok() && r.data.size() >= 4) lang_ = uint16_t(r.data[2] | r.data[3] << 8);
  manufacturer_ = get_string(dev_desc_[14]);
  product_ = get_string(dev_desc_[15]);
  serial_ = get_string(dev_desc_[16]);
  SetupPacket sc;
  sc.bmRequestType = 0x00; sc.bRequest = 9; sc.wValue = cfg_desc_[5];
  if (!control(sc).ok()) { fail("SET_CONFIGURATION failed"); return false; }
  toggle_.clear();
  log_.push_back("configured: " + product_);
  return true;
}

void HostStub::parse_config() {
  ifaces_.clear();
  for (size_t i = 0; i + 1 < cfg_desc_.size() && cfg_desc_[i] >= 2; i += cfg_desc_[i]) {
    const uint8_t* d = &cfg_desc_[i];
    if (d[1] == 4 && d[0] >= 9) {
      InterfaceInfo f;
      f.number = d[2]; f.alt = d[3]; f.cls = d[5]; f.subclass = d[6]; f.protocol = d[7];
      ifaces_.push_back(f);
    } else if (d[1] == 5 && d[0] >= 7 && !ifaces_.empty()) {
      EndpointInfo e;
      e.address = d[2]; e.attributes = d[3]; e.max_packet = uint16_t(d[4] | d[5] << 8); e.interval = d[6];
      ifaces_.back().endpoints.push_back(e);
    } else if (d[1] == 0x21 && d[0] >= 9 && !ifaces_.empty() && ifaces_.back().cls == 3) {
      ifaces_.back().hid_report_len = uint16_t(d[7] | d[8] << 8);
    }
  }
}

bool HostStub::is_cdc() const {
  bool comm = false, data = false;
  for (auto& f : ifaces_) { comm |= f.cls == 2 && f.subclass == 2; data |= f.cls == 0x0A; }
  return comm && data;
}
bool HostStub::is_hid() const {
  for (auto& f : ifaces_) if (f.cls == 3) return true;
  return false;
}
const EndpointInfo* HostStub::find_endpoint(uint8_t cls, bool in, uint8_t type) const {
  for (auto& f : ifaces_)
    if (f.cls == cls)
      for (auto& e : f.endpoints) if (e.in() == in && e.type() == type) return &e;
  return nullptr;
}

Handshake HostStub::out_transfer(uint8_t ep, const std::vector<uint8_t>& data, uint16_t mps) {
  size_t pos = 0;
  const uint8_t key = ep & 0x0F;
  do {
    UsbTxn o;
    o.pid = Pid::Out; o.addr = addr_; o.ep = key; o.data1 = toggle_[key];
    const size_t n = std::min<size_t>(mps, data.size() - pos);
    o.data.assign(data.begin() + pos, data.begin() + pos + n);
    const Handshake h = txn(o, cfg_.transfer_timeout_s);
    if (h != Handshake::Ack) { fail("OUT ep" + std::to_string(key) + " " + handshake_name(h)); return h; }
    toggle_[key] = !toggle_[key];
    pos += n;
  } while (pos < data.size());
  return Handshake::Ack;
}

std::vector<uint8_t> HostStub::in_transfer(uint8_t ep, size_t max_len, uint16_t mps, double timeout_s, Handshake* st) {
  std::vector<uint8_t> out;
  const uint8_t key = uint8_t(0x80 | (ep & 0x0F));
  while (out.size() < max_len) {
    UsbTxn in;
    in.pid = Pid::In; in.addr = addr_; in.ep = ep & 0x0F;
    const Handshake h = txn(in, timeout_s);
    if (st) *st = h;
    if (h != Handshake::Ack) break;
    if (in.data1 != toggle_[key]) continue;  // repeated packet (lost ACK)
    toggle_[key] = !toggle_[key];
    out.insert(out.end(), in.data.begin(), in.data.end());
    if (in.data.size() < mps) break;
  }
  return out;
}

bool HostStub::cdc_set_line_coding(uint32_t baud, uint8_t stop, uint8_t parity, uint8_t bits) {
  SetupPacket s;
  s.bmRequestType = 0x21; s.bRequest = 0x20; s.wIndex = 0; s.wLength = 7;
  return control(s, {uint8_t(baud), uint8_t(baud >> 8), uint8_t(baud >> 16), uint8_t(baud >> 24), stop, parity, bits}).ok();
}
std::vector<uint8_t> HostStub::cdc_get_line_coding() {
  SetupPacket s;
  s.bmRequestType = 0xA1; s.bRequest = 0x21; s.wLength = 7;
  return control(s).data;
}
bool HostStub::cdc_set_control_line_state(bool dtr, bool rts) {
  SetupPacket s;
  s.bmRequestType = 0x21; s.bRequest = 0x22; s.wValue = uint16_t((dtr ? 1 : 0) | (rts ? 2 : 0));
  return control(s).ok();
}
bool HostStub::cdc_write(const std::string& str) {
  const EndpointInfo* e = find_endpoint(0x0A, false, 2);
  if (!e) { fail("no CDC bulk OUT endpoint"); return false; }
  return out_transfer(e->address, std::vector<uint8_t>(str.begin(), str.end()), e->max_packet) == Handshake::Ack;
}
std::string HostStub::cdc_read(size_t max_len, double timeout_s) {
  const EndpointInfo* e = find_endpoint(0x0A, true, 2);
  if (!e) { fail("no CDC bulk IN endpoint"); return {}; }
  const auto v = in_transfer(e->address, max_len, e->max_packet, timeout_s);
  return std::string(v.begin(), v.end());
}
std::vector<uint8_t> HostStub::cdc_notification(double timeout_s) {
  const EndpointInfo* e = find_endpoint(0x02, true, 3);
  if (!e) { fail("no CDC notification endpoint"); return {}; }
  return in_transfer(e->address, e->max_packet, e->max_packet, timeout_s);
}
std::vector<uint8_t> HostStub::hid_report_descriptor() {
  for (auto& f : ifaces_) {
    if (f.cls != 3) continue;
    SetupPacket s;
    s.bmRequestType = 0x81; s.bRequest = 6; s.wValue = 0x2200; s.wIndex = f.number; s.wLength = f.hid_report_len;
    return control(s).data;
  }
  return {};
}
std::vector<uint8_t> HostStub::hid_read_report(double timeout_s) {
  const EndpointInfo* e = find_endpoint(3, true, 3);
  if (!e) { fail("no HID interrupt IN endpoint"); return {}; }
  return in_transfer(e->address, e->max_packet, e->max_packet, timeout_s);
}

}  // namespace dt::usb
