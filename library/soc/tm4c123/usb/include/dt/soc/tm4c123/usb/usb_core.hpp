// SPDX-License-Identifier: Apache-2.0
// TM4C123GH6PM USB0 controller, DEVICE mode, plain C++ (no SystemC).
//
// Functional model of the MUSB-derived controller as device-mode firmware sees it
// (TivaWare usblib/driverlib): FADDR, POWER (soft connect, suspend/resume), TX/RX/USB
// interrupt status (read-to-clear) and enables, EP0 control endpoint state machine
// (CSRL0: RXRDY, TXRDY, DATAEND, STALL, SETEND), IN endpoints 1..7 and OUT endpoints
// 1..7 with FIFO packets, single or double buffering (FIFOSZ.DPB), data toggles,
// STALL, AUTOSET/AUTOCL, frame counter. Host side: dt::usb transaction link (W1..W6).
//
// Not modelled (see README / VERI_SAYFASI_NOTLARI.md): host and OTG roles, uDMA
// requests, isochronous timing, LPM, ULPI, power-fault input, VBUS comparators,
// high speed, electrical signalling. Assumptions are tagged [B-n].
#pragma once

#include <array>
#include <cstdint>
#include <deque>
#include <functional>
#include <map>
#include <string>
#include <vector>

#include "dt/obs/hub.hpp"
#include "dt/soc/tm4c123/usb/usb_regs.hpp"
#include "dt/usb/usb_txn.hpp"

namespace dt::soc::tm4c123::usb {

using Ps = uint64_t;
inline double to_s(Ps p) { return static_cast<double>(p) * 1e-12; }

struct Config {
  bool vbus = true;   // VBUS present until set_vbus() says otherwise
};

class Core {
 public:
  explicit Core(const Config& cfg = Config{});

  // ---- Reset / inputs ------------------------------------------------------------------
  void reset(Ps now);                    // SRUSB or power-on
  void set_vbus(bool present, Ps now);
  void set_clock_ok(bool ok, Ps now);    // USB PLL / module clock running

  // ---- Bus side: byte offsets, 1/2/4-byte accesses ------------------------------------
  bool has_register(uint32_t off) const;
  uint32_t read(uint32_t off, unsigned len, Ps now);   // FIFOn pops, ISn clear on read
  uint32_t peek(uint32_t off, unsigned len) const;     // no side effects
  void write(uint32_t off, unsigned len, uint32_t value, Ps now);

  // ---- USB side (dt::usb W1..W6) -------------------------------------------------------
  void transaction(dt::usb::UsbTxn& t, Ps now);
  void bus_event(dt::usb::BusEvent e, uint16_t frame, Ps now);
  bool attached() const { return attached_; }

  // ---- Outputs ---------------------------------------------------------------------------
  std::function<void(bool)> on_irq;
  std::function<void(bool)> on_attach;          // D+ pull-up on/off
  std::function<void(bool)> on_remote_wakeup;   // POWER.RESUME driven while suspended

  // ---- Introspection -----------------------------------------------------------------------
  uint8_t address() const { return faddr_; }
  bool irq_level() const { return irq_; }
  bool suspended() const { return suspended_; }
  unsigned in_packets_queued(unsigned ep) const { return static_cast<unsigned>(ep_[ep & 7].tx_q.size()); }
  unsigned out_packets_queued(unsigned ep) const { return static_cast<unsigned>(ep_[ep & 7].rx_q.size()); }
  dt::obs::Publisher& publisher() { return pub_; }

 private:
  enum class Stage { Idle, DataIn, DataOut, StatusIn, StatusOut };
  using Packet = std::vector<uint8_t>;
  struct Ep {
    uint16_t txmaxp = 0, rxmaxp = 0;
    uint8_t txcsrh = 0, rxcsrh = 0, txfifosz = 0, rxfifosz = 0;
    uint16_t txfifoadd = 0, rxfifoadd = 0;
    Packet tx_load;
    std::deque<Packet> tx_q;
    bool tx_stall = false, tx_stalled = false, tx_undrn = false, tx_toggle = false;
    std::deque<Packet> rx_q;
    size_t rx_rd = 0;
    bool rx_stall = false, rx_stalled = false, rx_over = false, rx_dataerr = false, rx_toggle = false;
    unsigned tx_cap() const { return (txfifosz & FIFOSZ_DPB) ? 2u : 1u; }
    unsigned rx_cap() const { return (rxfifosz & FIFOSZ_DPB) ? 2u : 1u; }
    unsigned tx_fifo_bytes() const { return 8u << (txfifosz & FIFOSZ_SIZE_M); }
    unsigned rx_fifo_bytes() const { return 8u << (rxfifosz & FIFOSZ_SIZE_M); }
  };

  uint8_t peek8(uint32_t off) const;
  void write8(uint32_t off, uint8_t b, Ps now);
  bool is_fifo(uint32_t off) const { return off >= FIFO0 && off < FIFO0 + 4 * kEndpoints; }
  uint8_t fifo_pop(unsigned ep, Ps now);
  void fifo_push(unsigned ep, uint8_t b, Ps now);
  uint8_t csrl0() const;
  uint8_t txcsrl(unsigned n) const;
  uint8_t rxcsrl(unsigned n) const;
  void write_power(uint8_t b, Ps now);
  void write_csrl0(uint8_t b, Ps now);
  void write_txcsrl(unsigned n, uint8_t b, Ps now);
  void write_rxcsrl(unsigned n, uint8_t b, Ps now);
  void commit_tx(unsigned n, Ps now);
  void rx_unload(unsigned n, Ps now);
  void ep0_txn(dt::usb::UsbTxn& t, Ps now);
  void bus_reset_state(Ps now);
  void update_attach(Ps now);
  void update_irq(Ps now);
  void emit(Ps t, const std::string& type, std::map<std::string, std::string> d,
            dt::obs::Level l = dt::obs::Level::Info);

  Config cfg_;
  std::array<uint8_t, kWindowSize> store_{};   // plain storage registers
  std::array<bool, kWindowSize> valid_{};      // byte offsets that exist
  // core registers
  uint8_t faddr_ = 0, power_ = RESET_POWER, is_ = 0, ie_ = RESET_IE, epidx_ = 0;
  uint16_t txis_ = 0, rxis_ = 0, txie_ = RESET_TXIE, rxie_ = RESET_RXIE, frame_ = 0;
  uint8_t gpcs_ = RESET_GPCS;
  uint8_t epcris_ = 0, drris_ = 0, vdcris_ = 0, idvris_ = 0;
  // EP0
  Packet ep0_rx_;
  size_t ep0_rd_ = 0;
  Packet ep0_load_, ep0_tx_;
  bool rxrdy0_ = false, txrdy0_ = false, tx_last0_ = false, dataend0_ = false, stall0_ = false,
       stalled0_ = false, setend0_ = false, in_toggle0_ = true, out_toggle0_ = true;
  Stage stage_ = Stage::Idle;
  std::array<Ep, kEndpoints> ep_{};
  // link state
  bool vbus_, clock_ok_ = true, attached_ = false, suspended_ = false, in_reset_ = false, irq_ = false;
  dt::obs::Publisher pub_{"usb0"};
};

}  // namespace dt::soc::tm4c123::usb
