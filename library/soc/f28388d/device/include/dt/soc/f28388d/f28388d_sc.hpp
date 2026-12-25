// SPDX-License-Identifier: Apache-2.0
// SystemC/TLM-2.0 wrapper of the TMS320F28388D (dt::soc::f28388d::F28388d: CPU1 + CPU2 + CM).
// Plan step M5.
//
// Loosely timed, as the F28379D wrapper: the device runs `quantum` of its own time (the three
// cores meet every `sync_ps` inside it), then waits that long in SystemC; the board sees the
// device at most one quantum late. Ports:
//   sci_tx[i] / sci_rx[i]  SCI A..D character frames (dt::serial::SerialFrameExtension, the same
//                          protocol as the TM4C UART and the F28379D). An SCI belongs to CPU1 or
//                          CPU2 by CPUSEL5; the pins and so the ports are the same either way.
//   uart0_tx / uart0_rx    the CM's UART0 character frames (same protocol)
//   gpio[0..168]           board wires of the GPIO pins (dt::common::Net, M6): the device drives
//                          a pin when the GPIO drives it as an output or a peripheral (ePWM) owns
//                          it through the pin mux, Hi-Z otherwise; every bound pin is read as an
//                          input (eQEP, input X-BAR, GPxDAT). Output edges reach the wire at their
//                          device time; inputs reach the device at most one quantum late.
//   adcin[16 x adc + ch]   analog inputs in volts (adc 0..3 = ADCA..D, ch 0..15)
//   cmpin[n]               CMPSS(n+1) positive input (high and low comparator) in volts
//   ext_reset              XRSn pin, C3 polarity: true = held low (a supervisor such as the
//                          TPS3808's rst, a reset button). While held no core runs and time passes;
//                          on release CPU1 goes through the boot ROM again, CPU2 and the CM stay
//                          in reset until CPU1 boots them (M7). Unbound: never held
//   i2c[0..1]              I2C A/B controller on the I2C bus (i2c_link, dt/iface/i2c_link.hpp, M8):
//                          one b_transport per phase (START + address, byte written, byte read,
//                          STOP) at the end of the phase, delay = how far the device is ahead.
//                          A TMP100's i2c (or an i2c_bus's masters) binds here. Unbound: nobody
//                          answers (NACK, reads 0xFF). Owned by CPU1 or CPU2 (CPUSEL7)
//   spi[0..3]              SPI A..D controller (spi_frame + SpiLinkExtension, SP1-SP4, M8): one
//                          b_transport per character; SpiLinkExtension cs_begin/cs_end follow
//                          the module's SPISTE. Unbound: MISO reads all ones. Owner by CPUSEL6
//   events                 device events go to dt::obs::Hub with source "<name>.cpu1",
//                          "<name>.cpu2", "<name>.cm" (and ".cpu1_c28x", ".cpu2_c28x", ".cm_m4",
//                          ".cm_uart0" for the cores and the UART)
// Debugger: device().debug_halt(CoreId) / debug_continue(CoreId), cpu1().cpu().debug_* (steps,
// breakpoints; device.hpp). When a core halts the wrapper brings SystemC to the device's time,
// drives the pins changed so far, publishes "cpu_debug_halt" and calls debug_hold_hook. A hook
// that blocks (the live monitor's) freezes the whole board at that instruction; without one only
// that core stops and the other two and the board run on. Power on (flash folders, boot ROM) happens at time 0.
//   emif1, emif2           external bus of the EMIF chip selects (one TLM initiator each; both C28x
//                          cores reach EMIF1). TLM byte address = C28x word address x 2, 16-bit
//                          little-endian accesses (as the F28379D: EMIF1 CS2 = 0x200000, CS3 =
//                          0x600000, CS4 = 0x700000, CS0 = 0x100000000). Every access carries
//                          EmifCycleExtension (emif_cycle_tlm.hpp): the controller model in the
//                          device times the cycle, the target only asks for EMxWAIT cycles. On a
//                          board: { from: mcu.emif1, to: fpga.bridge, via: emif_bridge, params:
//                          { base: 0x100000 } }. Unbound, or nobody at the address: open bus
#pragma once

#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include <systemc>
#include <tlm>
#include <tlm_utils/simple_initiator_socket.h>
#include <tlm_utils/simple_target_socket.h>

#include "dt/common/net.hpp"
#include "dt/common/signal.hpp"
#include "dt/obs/hub.hpp"
#include "dt/serial/serial_frame_tlm.hpp"
#include "dt/soc/f28388d/device.hpp"

namespace dt::soc::f28388d {

class F28388D : public sc_core::sc_module {
 public:
  SC_HAS_PROCESS(F28388D);
  // Named port arrays (sc_vector: elements "gpio_5" ...) so that a board file finds mcu.gpio[5] (M7)
  sc_core::sc_vector<tlm_utils::simple_initiator_socket_optional<F28388D>> sci_tx{"sci_tx", 4};
  sc_core::sc_vector<tlm_utils::simple_target_socket_tagged_optional<F28388D>> sci_rx{"sci_rx", 4};
  tlm_utils::simple_initiator_socket_optional<F28388D> uart0_tx;
  tlm_utils::simple_target_socket_optional<F28388D> uart0_rx;
  static constexpr unsigned kPins = 169;
  sc_core::sc_vector<dt::common::NetPort> gpio{"gpio", kPins};
  sc_core::sc_vector<dt::common::AnalogInPort> adcin{"adcin", 64};
  sc_core::sc_vector<dt::common::AnalogInPort> cmpin{"cmpin", 8};
  dt::common::SignalInPort ext_reset{"ext_reset"};
  sc_core::sc_vector<tlm_utils::simple_initiator_socket_optional<F28388D>> i2c{"i2c", 2};   // M8
  sc_core::sc_vector<tlm_utils::simple_initiator_socket_optional<F28388D>> spi{"spi", 4};
  tlm_utils::simple_initiator_socket_optional<F28388D> emif1, emif2;

  F28388D(sc_core::sc_module_name name, const F28388dConfig& cfg,
          const sc_core::sc_time& quantum = sc_core::sc_time(10, sc_core::SC_US));

  F28388d& device() { return *dev_; }
  std::function<void(CoreId)> debug_hold_hook;
  bool powered() const { return powered_; }
  bool in_reset() const { return in_reset_; }   // XRSn held by the board (ext_reset)
  const PowerOnReport& power_report() const { return report_; }

 private:
  void run();
  void end_of_elaboration() override;
  void pin_thread();
  void analog_thread();
  bool xrs_held() { return ext_reset.size() > 0 && ext_reset->read(); }
  void hold_in_reset();
  void drive_all_pins();
  void drive_edges();                   // pin_q_ onto the wires, each edge at its time
  void debug_stop(CoreId c, uint64_t t_ps);
  void settle(uint64_t t_ps);           // the board up to the device time t_ps, all deltas done
  struct PinEdge { uint64_t t_ps; unsigned pin; bool level; bool driven; };
  void sci_rx_b_transport(int id, tlm::tlm_generic_payload& gp, sc_core::sc_time& delay);
  void uart0_rx_b_transport(tlm::tlm_generic_payload& gp, sc_core::sc_time& delay);
  void send(tlm_utils::simple_initiator_socket_optional<F28388D>& s, const dt::serial::SerialFrame& f);
  void i2c_phase(unsigned i, c2000::I2cXfer& x);
  // What a chip select of EMIF n sees: the board's TLM bus.
  class EmifPins : public emif::ExtDevice {
   public:
    EmifPins(F28388D& m, unsigned n, unsigned cs) : m_(m), n_(n), cs_(cs) {}
    bool read(uint32_t off, uint8_t* d, unsigned n, unsigned& wait) override { return m_.emif_cycle(n_, cs_, off, d, n, false, wait); }
    bool write(uint32_t off, const uint8_t* d, unsigned n, unsigned& wait) override {
      return m_.emif_cycle(n_, cs_, off, const_cast<uint8_t*>(d), n, true, wait);
    }
    bool debug(uint32_t off, uint8_t* d, unsigned n, bool write) override { return m_.emif_debug(n_, cs_, off, d, n, write); }
   private:
    F28388D& m_;
    unsigned n_, cs_;
  };
  bool emif_cycle(unsigned n, unsigned cs, uint32_t off, uint8_t* d, unsigned len, bool write, unsigned& wait);
  bool emif_debug(unsigned n, unsigned cs, uint32_t off, uint8_t* d, unsigned len, bool write);
  void spi_char(unsigned i, c2000::SpiXfer& x);
  sc_core::sc_time ahead(uint64_t t_ps) const;   // device time t_ps relative to SystemC time
  sc_core::sc_time offset() const;   // device time ahead of SystemC time
  dt::obs::Publisher& pub(const std::string& source);

  std::unique_ptr<F28388d> dev_;
  sc_core::sc_time quantum_;
  std::map<std::string, std::unique_ptr<dt::obs::Publisher>> pubs_;
  bool powered_ = false;
  bool in_reset_ = false;
  PowerOnReport report_;
  std::vector<PinEdge> pin_q_;          // output edges of the last quantum (device time)
  int pin_drv_[kPins];                  // Net driver id per bound pin (-1 = unbound)
  std::vector<unsigned> bound_pins_;
  std::vector<std::unique_ptr<EmifPins>> emif_pins_;
};

}  // namespace dt::soc::f28388d
