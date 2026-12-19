// SPDX-License-Identifier: Apache-2.0
// IP blocks of the MAX 10 family layer. Register offsets are BYTE offsets in the block window
// (Avalon word offset x 4). All accept 8/16/32-bit accesses (RegBlock32 rules).
//
// Intel soft IP (works in any FpgaContainer, pins need Max10Fpga or manual binding):
//   ip_avalon_pio   Intel PIO core: 0x00 data, 0x04 direction, 0x08 interruptmask,
//                   0x0C edgecapture, 0x10 outset, 0x14 outclear. Pins d0..d<width-1>.
//   ip_avalon_uart  Intel UART core (RS-232): 0x00 rxdata, 0x04 txdata, 0x08 status,
//                   0x0C control, 0x10 divisor, 0x14 endofpacket. Pins txd, rxd (signal level,
//                   bit times from the container clock and divisor).
// MAX 10 hard-block front ends (need Max10Fpga; without it every access is GENERIC_ERROR):
//   ip_max10_onchip_flash       On-Chip Flash IP data interface, window = user flash size
//   ip_max10_onchip_flash_csr   On-Chip Flash IP CSR: 0x00 status, 0x04 control
//   ip_max10_adc_sequencer      Modular ADC core sequencer CSR: 0x00 command (run, mode)
//   ip_max10_adc_sample_store   Modular ADC core sample store: 0x000+4k slot k, 0x100 IER, 0x104 ISR
//   ip_max10_dual_boot          Dual Configuration IP: offsets 0x00..0x1C
#pragma once

#include <memory>
#include <string>
#include <vector>

#include "dt/fpga/max10/max10_block.hpp"

namespace dt::fpga::max10 {

class IpAvalonPio : public RegBlock32 {
 public:
  SC_HAS_PROCESS(IpAvalonPio);
  IpAvalonPio(sc_core::sc_module_name n, const Params& p);
  const char* type_name() const override { return "ip_avalon_pio"; }
  void reset() override;
  dt::common::NetPort* pin_port(const std::string& sig) override;
  unsigned width() const { return width_; }
  uint32_t inputs() const;            // current pin levels

 protected:
  bool reg_read(uint32_t off, uint32_t& v, bool side_effects) override;
  bool reg_write(uint32_t off, uint32_t v, uint8_t be) override;

 private:
  void end_of_elaboration() override;
  void on_pins();
  void drive();
  void update_irq();
  enum class Dir { Input, Output, Bidir, Inout } dir_;
  enum class Edge { None, Rising, Falling, Any } edge_;
  bool irq_edge_, bit_clear_;
  unsigned width_;
  uint32_t mask_, reset_value_;
  uint32_t out_ = 0, dirreg_ = 0, irqmask_ = 0, capture_ = 0, last_in_ = 0;
  std::vector<std::unique_ptr<PinDrive>> pins_;
};

class IpAvalonUart : public RegBlock32 {
 public:
  enum : uint32_t { RXDATA = 0x00, TXDATA = 0x04, STATUS = 0x08, CONTROL = 0x0C, DIVISOR = 0x10, EOP = 0x14 };
  enum : uint32_t { PE = 1u << 0, FE = 1u << 1, BRK = 1u << 2, ROE = 1u << 3, TOE = 1u << 4, TMT = 1u << 5,
                    TRDY = 1u << 6, RRDY = 1u << 7, E = 1u << 8, DCTS = 1u << 10, CTS = 1u << 11, EOPB = 1u << 12 };
  SC_HAS_PROCESS(IpAvalonUart);
  IpAvalonUart(sc_core::sc_module_name n, const Params& p);
  const char* type_name() const override { return "ip_avalon_uart"; }
  void reset() override;
  dt::common::NetPort* pin_port(const std::string& sig) override;
  double bit_time_s() const;
  uint32_t status() const { return status_; }

 protected:
  bool reg_read(uint32_t off, uint32_t& v, bool side_effects) override;
  bool reg_write(uint32_t off, uint32_t v, uint8_t be) override;

 private:
  void end_of_elaboration() override;
  void tx_thread();
  void rx_thread();
  void update_irq();
  bool parity_bit(uint32_t d) const;
  unsigned data_bits_, stop_bits_;
  char parity_;                       // n e o
  bool fixed_baud_;
  double baud_;
  uint32_t divisor_ = 0, status_ = 0, control_ = 0, rx_ = 0, tx_hold_ = 0, eop_ = 0;
  bool tx_full_ = false;              // holding register (txdata) occupied
  bool shifting_ = false;             // transmit shift register busy
  uint32_t tx_shift_ = 0;
  sc_core::sc_event tx_ev_;
  PinDrive txd_, rxd_;
  dt::obs::Publisher pub_;
};

class IpMax10OnchipFlash : public dt::fpga::IpBlock, public Max10Block {
 public:
  tlm_utils::simple_target_socket<IpMax10OnchipFlash> socket;
  IpMax10OnchipFlash(sc_core::sc_module_name n, const Params& p);
  tlm::tlm_target_socket<32>& bus_socket() override { return socket; }
  uint64_t window_size() const override { return window_; }
  const char* type_name() const override { return "ip_max10_onchip_flash"; }

 private:
  void b_transport(tlm::tlm_generic_payload& gp, sc_core::sc_time& delay);
  unsigned transport_dbg(tlm::tlm_generic_payload& gp);
  uint64_t window_;
  sc_core::sc_time read_latency_;
};

class IpMax10OnchipFlashCsr : public RegBlock32 {
 public:
  IpMax10OnchipFlashCsr(sc_core::sc_module_name n, const Params& p);
  const char* type_name() const override { return "ip_max10_onchip_flash_csr"; }
  void reset() override { pending_ = 0xFFFFFFFFu; pending_be_ = 0; }

 protected:
  bool usable() const override { return dev_ != nullptr; }
  bool reg_read(uint32_t off, uint32_t& v, bool side_effects) override;
  bool reg_write(uint32_t off, uint32_t v, uint8_t be) override;
  double extra_delay_s(bool write, uint32_t off) override;

 private:
  uint32_t pending_ = 0xFFFFFFFFu;    // control bytes collected until byte 3 is written
  uint8_t pending_be_ = 0;
  double stall_ = 0;
};

class IpMax10AdcSampleStore : public RegBlock32 {
 public:
  enum : uint32_t { SLOT0 = 0x000, IER = 0x100, ISR = 0x104 };
  IpMax10AdcSampleStore(sc_core::sc_module_name n, const Params& p);
  const char* type_name() const override { return "ip_max10_adc_sample_store"; }
  void reset() override;
  void store(const std::vector<uint16_t>& samples);   // end of a sequence: write slots, set EOP
  uint16_t sample(unsigned slot) const { return slot < 64 ? slots_[slot] : 0; }

 protected:
  bool reg_read(uint32_t off, uint32_t& v, bool side_effects) override;
  bool reg_write(uint32_t off, uint32_t v, uint8_t be) override;

 private:
  void update_irq();
  uint16_t slots_[64] = {};
  bool ier_ = true, eop_ = false;
};

class IpMax10AdcSequencer : public RegBlock32 {
 public:
  enum : uint32_t { CMD = 0x0 };
  enum Mode : unsigned { Continuous = 0, SingleCycle = 1, Recalibrate = 7 };   // M-13
  SC_HAS_PROCESS(IpMax10AdcSequencer);
  IpMax10AdcSequencer(sc_core::sc_module_name n, const Params& p);
  const char* type_name() const override { return "ip_max10_adc_sequencer"; }
  void reset() override;
  const std::vector<unsigned>& slots() const { return slots_; }
  uint64_t sequences_done() const { return seq_count_; }

 protected:
  bool usable() const override { return dev_ != nullptr; }
  bool reg_read(uint32_t off, uint32_t& v, bool side_effects) override;
  bool reg_write(uint32_t off, uint32_t v, uint8_t be) override;

 private:
  void start_of_simulation() override;
  void run_thread();
  unsigned adc_;
  std::string store_id_;
  std::vector<unsigned> slots_;
  double rate_hz_, tsd_rate_hz_, recal_s_;
  bool run_ = false, stop_req_ = false;
  unsigned mode_ = Continuous;
  uint64_t seq_count_ = 0;
  IpMax10AdcSampleStore* store_ = nullptr;
  sc_core::sc_event start_ev_, reset_ev_;
};

class IpMax10DualBoot : public RegBlock32 {
 public:
  IpMax10DualBoot(sc_core::sc_module_name n, const Params& p);
  const char* type_name() const override { return "ip_max10_dual_boot"; }
  void reset() override { busy_until_ = 0; read_sel_ = 0; }

 protected:
  bool usable() const override { return dev_ != nullptr; }
  bool reg_read(uint32_t off, uint32_t& v, bool side_effects) override;
  bool reg_write(uint32_t off, uint32_t v, uint8_t be) override;

 private:
  bool busy() const { return now_s() < busy_until_; }
  void set_busy();
  unsigned busy_cycles_;
  double busy_until_ = 0;
  uint32_t read_sel_ = 0;
  uint32_t snap_prev1_ = 0, snap_prev2_ = 0, snap_input_ = 0, snap_wd_ = 0;
};

// Registers ip_avalon_pio, ip_avalon_uart and the ip_max10_* types in the container's
// BlockRegistry (idempotent). Max10Fpga calls it; call it yourself to use the blocks in a
// plain FpgaContainer.
void register_max10_blocks(dt::fpga::BlockRegistry& r);

}  // namespace dt::fpga::max10
