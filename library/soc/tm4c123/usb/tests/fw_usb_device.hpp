// Test firmware: a small USB device stack written against the USB0 registers the
// way TivaWare usblib/driverlib do it (same register accesses as usb.c:
// USBEndpointDataGet/Put/Send, USBDevEndpointDataAck, USBDevEndpointStall,
// USBDevEndpointConfigSet, USBFIFOConfigSet, USBDevAddrSet ...). Two personalities:
//   CDC-ACM: echoes bytes from bulk OUT EP1 back on bulk IN EP1 in upper case,
//            line coding requests, SERIAL_STATE notification on interrupt IN EP3.
//   HID:     boot keyboard, report descriptor, one report on interrupt IN EP1.
// The ISR is called by the test whenever the USB interrupt line is high.
#pragma once

#include <cstdint>
#include <deque>
#include <functional>
#include <string>
#include <vector>

#include "dt/soc/tm4c123/usb/usb_regs.hpp"

namespace fw {

using namespace dt::soc::tm4c123::usb;

struct Bus {
  std::function<uint32_t(uint32_t off, unsigned len)> rd;
  std::function<void(uint32_t off, unsigned len, uint32_t v)> wr;
};

class UsbDevice {
 public:
  enum class Kind { Cdc, Hid };
  UsbDevice(Bus b, Kind k) : b_(std::move(b)), kind_(k) { build_descriptors(); }

  // USBDCDInit-like start: device mode, PHY on, interrupts, soft connect.
  void start() {
    W8(GPCS, GPCS_DEVMODOTG | GPCS_DEVMOD);          // USBDevMode
    W8(POWER, R8(POWER) & ~POWER_PWRDNPHY);          // USBPHYPowerOn
    R8(IS); R16(TXIS); R16(RXIS);                    // clear pending
    W8(IE, R8(IE) | IS_RESET | IS_SUSPEND | IS_RESUME | IS_DISCON);  // USBIntEnableControl
    W16(TXIE, 0x0001); W16(RXIE, 0x0000);
    W8(POWER, R8(POWER) | POWER_SOFTCONN);           // USBDevConnect
  }

  void isr() {
    const uint8_t st = R8(IS);
    if (st & IS_RESET) { state_ = State::Idle; configured_ = false; ++resets; W16(TXIE, 0x0001); W16(RXIE, 0); }
    if (st & IS_SUSPEND) ++suspends;
    if (st & IS_RESUME) ++resumes;
    const uint32_t eps = R16(TXIS) | (uint32_t(R16(RXIS)) << 16);
    if (eps & 1) ep0();
    if (!configured_) return;
    if (kind_ == Kind::Cdc) {
      if (eps & (1u << 17)) cdc_rx();
      if (eps & (1u << 1)) cdc_tx();
    } else if (eps & (1u << 1)) {
      hid_sent = true;
    }
  }

  // Firmware-visible state for test checks.
  bool configured() const { return configured_; }
  std::vector<uint8_t> line_coding{0x80, 0x25, 0, 0, 0, 0, 8};  // 9600 8N1
  uint16_t control_lines = 0;
  unsigned resets = 0, suspends = 0, resumes = 0, stalls_sent = 0, setups = 0;
  bool hid_sent = false;
  void remote_wakeup(bool on) { W8(POWER, on ? (R8(POWER) | POWER_RESUME) : (R8(POWER) & ~POWER_RESUME)); }

 private:
  enum class State { Idle, Tx, TxLast, Rx, Status };
  uint8_t R8(uint32_t o) { return uint8_t(b_.rd(o, 1)); }
  uint16_t R16(uint32_t o) { return uint16_t(b_.rd(o, 2)); }
  void W8(uint32_t o, uint32_t v) { b_.wr(o, 1, v & 0xFF); }
  void W16(uint32_t o, uint32_t v) { b_.wr(o, 2, v & 0xFFFF); }
  static uint32_t ep_off(unsigned n) { return EP_BASE + EP_STRIDE * n; }

  // ---- driverlib-like helpers ------------------------------------------------------
  void fifo_config(unsigned ep, uint16_t addr, uint8_t size_code, bool tx) {  // USBFIFOConfigSet
    W8(EPIDX, ep);
    if (tx) { W8(TXFIFOSZ, size_code); W16(TXFIFOADD, addr >> 3); }
    else { W8(RXFIFOSZ, size_code); W16(RXFIFOADD, addr >> 3); }
  }
  void ep_config(unsigned ep, uint16_t mps, bool in) {  // USBDevEndpointConfigSet
    if (in) { W16(ep_off(ep) + EP_TXMAXP, mps); W8(ep_off(ep) + EP_TXCSRH, 0); W8(ep_off(ep) + EP_TXCSRL, TXCSRL_CLRDT); }
    else { W16(ep_off(ep) + EP_RXMAXP, mps); W8(ep_off(ep) + EP_RXCSRH, 0); W8(ep_off(ep) + EP_RXCSRL, RXCSRL_CLRDT); }
  }
  bool data_put_send(unsigned ep, const uint8_t* d, size_t n) {  // USBEndpointDataPut + Send
    const uint32_t csr = ep ? ep_off(ep) + EP_TXCSRL : CSRL0;
    if (R8(csr) & 0x02 && ep == 0) return false;
    if (ep && (R8(csr) & TXCSRL_TXRDY)) return false;
    for (size_t i = 0; i < n; ++i) W8(FIFO0 + 4 * ep, d[i]);
    W8(csr, ep ? TXCSRL_TXRDY : CSRL0_TXRDY);
    return true;
  }

  // ---- EP0 ----------------------------------------------------------------------------
  void ep0() {
    const uint8_t csr = R8(CSRL0);
    if (csr & CSRL0_STALLED) { W8(CSRL0, csr & ~CSRL0_STALLED); state_ = State::Idle; ++stalls_sent; return; }
    if (csr & CSRL0_SETEND) { W8(CSRL0, CSRL0_SETENDC); state_ = State::Idle; }
    switch (state_) {
      case State::Tx: if (!(csr & CSRL0_TXRDY)) send_next(); return;
      case State::TxLast:
      case State::Status:
        if (csr & (CSRL0_TXRDY | CSRL0_DATAEND)) return;   // last packet or status stage still pending
        if (pending_addr_ >= 0) { W8(FADDR, uint32_t(pending_addr_)); pending_addr_ = -1; }  // USBDevAddrSet
        if (pending_config_) { configure(); pending_config_ = false; }
        state_ = State::Idle;
        break;
      case State::Rx:
        if (csr & CSRL0_RXRDY) {
          const unsigned n = R8(COUNT0);
          for (unsigned i = 0; i < n; ++i) rx_buf_.push_back(R8(FIFO0));
          if (rx_buf_.size() >= rx_want_) {
            W8(CSRL0, CSRL0_RXRDYC | CSRL0_DATAEND);
            if (rx_req_ == 0x20) line_coding.assign(rx_buf_.begin(), rx_buf_.begin() + 7);
            state_ = State::Status;
          } else {
            W8(CSRL0, CSRL0_RXRDYC);
          }
        }
        return;
      case State::Idle: break;
    }
    if (!(R8(CSRL0) & CSRL0_RXRDY) || R8(COUNT0) != 8) return;
    uint8_t s[8];
    for (auto& x : s) x = R8(FIFO0);
    ++setups;
    request(s);
  }

  void ack_no_data() { W8(CSRL0, CSRL0_RXRDYC | CSRL0_DATAEND); state_ = State::Status; }
  void stall() { W8(CSRL0, R8(CSRL0) | CSRL0_STALL | CSRL0_RXRDYC); state_ = State::Idle; }  // USBDevEndpointStall
  void send(const std::vector<uint8_t>& d, uint16_t wlen) {
    W8(CSRL0, CSRL0_RXRDYC);  // USBDevEndpointDataAck(EP0, false)
    tx_data_.assign(d.begin(), d.begin() + std::min<size_t>(d.size(), wlen));
    tx_pos_ = 0;
    send_next();
  }
  void send_next() {
    const size_t n = std::min<size_t>(64, tx_data_.size() - tx_pos_);
    for (size_t i = 0; i < n; ++i) W8(FIFO0, tx_data_[tx_pos_ + i]);
    tx_pos_ += n;
    const bool last = n < 64 || tx_pos_ == tx_data_.size();
    W8(CSRL0, CSRL0_TXRDY | (last ? CSRL0_DATAEND : 0));  // USBEndpointDataSend(USB_TRANS_IN / IN_LAST)
    state_ = last ? State::TxLast : State::Tx;
  }

  void request(const uint8_t* s) {
    const uint8_t rt = s[0], req = s[1];
    const uint16_t val = uint16_t(s[2] | s[3] << 8), idx = uint16_t(s[4] | s[5] << 8), len = uint16_t(s[6] | s[7] << 8);
    (void)idx;
    if (rt == 0x80 && req == 6) {  // GET_DESCRIPTOR
      const uint8_t type = val >> 8, i = val & 0xFF;
      if (type == 1) return send(dev_, len);
      if (type == 2) return send(cfg_, len);
      if (type == 3 && i < strings_.size()) return send(strings_[i], len);
      return stall();
    }
    if (rt == 0x81 && req == 6 && (val >> 8) == 0x22 && kind_ == Kind::Hid) return send(hid_report_, len);
    if (rt == 0x00 && req == 5) { pending_addr_ = val & 0x7F; return ack_no_data(); }        // SET_ADDRESS
    if (rt == 0x00 && req == 9) { pending_config_ = val == 1; return ack_no_data(); }        // SET_CONFIGURATION
    if (rt == 0x80 && req == 0) return send({0, 0}, len);                                     // GET_STATUS
    if (kind_ == Kind::Cdc) {
      if (rt == 0x21 && req == 0x20) { W8(CSRL0, CSRL0_RXRDYC); rx_buf_.clear(); rx_want_ = len; rx_req_ = req; state_ = State::Rx; return; }
      if (rt == 0xA1 && req == 0x21) return send(line_coding, len);
      if (rt == 0x21 && req == 0x22) {
        control_lines = val; ack_no_data();
        const uint8_t note[10] = {0xA1, 0x20, 0, 0, 0, 0, 2, 0, uint8_t(val & 3), 0};  // SERIAL_STATE
        data_put_send(3, note, sizeof note);
        return;
      }
    } else if (rt == 0x21 && req == 0x0A) {  // HID SET_IDLE
      return ack_no_data();
    }
    stall();
  }

  void configure() {
    configured_ = true;
    if (kind_ == Kind::Cdc) {
      fifo_config(1, 64, 3, true); fifo_config(1, 128, 3, false); fifo_config(3, 192, 1, true);
      ep_config(1, 64, true); ep_config(1, 64, false); ep_config(3, 16, true);
      W16(TXIE, 0x0001 | 0x0002 | 0x0008); W16(RXIE, 0x0002);
    } else {
      fifo_config(1, 64, 0, true);
      ep_config(1, 8, true);
      W16(TXIE, 0x0003);
      const uint8_t report[8] = {0, 0, 0x04, 0, 0, 0, 0, 0};  // key 'a'
      data_put_send(1, report, sizeof report);
    }
  }

  // ---- CDC data path --------------------------------------------------------------------
  void cdc_rx() {
    while (R8(ep_off(1) + EP_RXCSRL) & RXCSRL_RXRDY) {     // USBEndpointDataAvail / DataGet
      const unsigned n = R16(ep_off(1) + EP_RXCOUNT);
      for (unsigned i = 0; i < n; ++i) {
        uint8_t c = R8(FIFO0 + 4);
        if (c >= 'a' && c <= 'z') c = uint8_t(c - 32);
        echo_.push_back(c);
      }
      W8(ep_off(1) + EP_RXCSRL, R8(ep_off(1) + EP_RXCSRL) & ~RXCSRL_RXRDY);  // USBDevEndpointDataAck
    }
    cdc_tx();
  }
  void cdc_tx() {
    if (echo_.empty() || (R8(ep_off(1) + EP_TXCSRL) & TXCSRL_TXRDY)) return;
    std::vector<uint8_t> pkt;
    while (!echo_.empty() && pkt.size() < 64) { pkt.push_back(echo_.front()); echo_.pop_front(); }
    data_put_send(1, pkt.data(), pkt.size());
  }

  // ---- Descriptors ------------------------------------------------------------------------
  static std::vector<uint8_t> str(const std::string& s) {
    std::vector<uint8_t> d{uint8_t(2 + 2 * s.size()), 3};
    for (char c : s) { d.push_back(uint8_t(c)); d.push_back(0); }
    return d;
  }
  void build_descriptors() {
    const bool cdc = kind_ == Kind::Cdc;
    dev_ = {18, 1, 0x00, 0x02, uint8_t(cdc ? 2 : 0), 0, 0, 64, 0x34, 0x12, uint8_t(cdc ? 0x01 : 0x02), 0x56,
            0x00, 0x01, 1, 2, 3, 1};
    if (cdc) {
      cfg_ = {9, 2, 0, 0, 2, 1, 0, 0xC0, 50,
              9, 4, 0, 0, 1, 2, 2, 1, 0,                 // comm interface
              5, 0x24, 0, 0x10, 0x01,                     // header
              5, 0x24, 1, 0, 1,                           // call management
              4, 0x24, 2, 0x02,                           // ACM
              5, 0x24, 6, 0, 1,                           // union
              7, 5, 0x83, 3, 16, 0, 10,                   // notification EP3 IN
              9, 4, 1, 0, 2, 0x0A, 0, 0, 0,               // data interface
              7, 5, 0x81, 2, 64, 0, 0,                    // bulk IN EP1
              7, 5, 0x01, 2, 64, 0, 0};                   // bulk OUT EP1
    } else {
      hid_report_ = {0x05, 0x01, 0x09, 0x06, 0xA1, 0x01, 0x05, 0x07, 0x19, 0xE0, 0x29, 0xE7, 0x15, 0x00, 0x25, 0x01,
                     0x75, 0x01, 0x95, 0x08, 0x81, 0x02, 0x95, 0x01, 0x75, 0x08, 0x81, 0x01, 0x95, 0x06, 0x75, 0x08,
                     0x15, 0x00, 0x25, 0x65, 0x05, 0x07, 0x19, 0x00, 0x29, 0x65, 0x81, 0x00, 0xC0};
      cfg_ = {9, 2, 0, 0, 1, 1, 0, 0xA0, 50,
              9, 4, 0, 0, 1, 3, 1, 1, 0,                  // HID boot keyboard
              9, 0x21, 0x11, 0x01, 0, 1, 0x22, uint8_t(hid_report_.size()), 0,
              7, 5, 0x81, 3, 8, 0, 10};
    }
    cfg_[2] = uint8_t(cfg_.size());
    strings_ = {{4, 3, 0x09, 0x04}, str("Dijital Ikiz"), str(cdc ? "TM4C123 CDC test" : "TM4C123 HID test"), str("0001")};
  }

  Bus b_;
  Kind kind_;
  State state_ = State::Idle;
  int pending_addr_ = -1;
  bool pending_config_ = false, configured_ = false;
  std::vector<uint8_t> dev_, cfg_, hid_report_, tx_data_, rx_buf_;
  std::vector<std::vector<uint8_t>> strings_;
  size_t tx_pos_ = 0, rx_want_ = 0;
  uint8_t rx_req_ = 0;
  std::deque<uint8_t> echo_;
};

}  // namespace fw
