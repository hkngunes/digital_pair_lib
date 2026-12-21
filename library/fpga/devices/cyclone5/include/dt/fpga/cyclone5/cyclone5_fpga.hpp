// SPDX-License-Identifier: Apache-2.0
// Intel (Altera) Cyclone V device model (manifest type intel_cyclone5_5cea7, ...). Architecture
// doc section 5: the generic FPGA container specialised with what the device offers and what
// software can observe. The fabric is NOT modelled gate by gate.
//
//   bridge      TLM target: CPU-side bridge (EMIF16 ...). Forwarded to the running image's
//               FpgaContainer. Not in user mode -> GENERIC_ERROR (EMIF16 reads 0xFFFF).
//   irq[i]      FPGA interrupt pins (I1 level), from the running image's blocks on line i.
//   clk_in      board oscillator (Hz, C1). Unbound -> config clock_hz.
//   nconfig     nCONFIG pin (true = high). Low: reset; rising edge: configure again (MSEL scheme).
//   dev_clrn    DEV_CLRn pin; low holds the fabric in reset. Unbound -> high.
//   nstatus, conf_done, init_done   configuration status pins (true = high).
//   pll_locked  fabric clock PLL lock.
//   as_active   true while the device drives the AS bus (reads the configuration flash).
//   as_spi      AS interface to the serial configuration flash (spi_frame / spi_link frames:
//               one call = one chip-select period, see CYCLONE5_NOTLARI.md C-18). Optional:
//               unbound reads as erased flash (all ones).
//   jtag        TLM target, jtag_scan frames (jtag_scan.hpp). Optional.
//   io[k]       user I/O pins (dt::common::Net), one per assigned pin name, sorted by name:
//               io_index("PIN_AA1"). Weak pull-up during configuration (C-19), then the block drives.
//
// Which project image runs is decided by the bitstream: its header names the image index
// (bitstream.hpp). The flash content therefore selects "the FPGA's job" exactly like on the
// board: software writes another bitstream to the flash and pulses nCONFIG.
//
// Blocks: every type in dt::fpga::BlockRegistry (ip_regbank, ip_scratch_ram, and the portable
// soft IP of the MAX 10 layer ip_avalon_pio / ip_avalon_uart with pins). The model implements
// max10::DeviceServices for those blocks; MAX 10 hard blocks are refused by check().
#pragma once

#include <systemc>
#include <tlm>
#include <tlm_utils/simple_initiator_socket.h>
#include <tlm_utils/simple_target_socket.h>

#include <memory>
#include <string>
#include <vector>

#include "dt/common/clock.hpp"
#include "dt/common/irq.hpp"
#include "dt/common/net.hpp"
#include "dt/common/signal.hpp"
#include "dt/fpga/container/fpga_container.hpp"
#include "dt/fpga/cyclone5/bitstream.hpp"
#include "dt/fpga/cyclone5/config.hpp"
#include "dt/fpga/cyclone5/jtag_tap.hpp"
#include "dt/fpga/max10/max10_block.hpp"
#include "dt/obs/hub.hpp"

namespace dt::fpga::cyclone5 {

class Cyclone5Fpga : public sc_core::sc_module, public dt::fpga::max10::DeviceServices, public JtagTap::Device {
 public:
  enum class State { PowerUp, Reset, Configuring, Initializing, UserMode, Error };
  enum class Source { None, AS, JTAG };

  tlm_utils::simple_target_socket_optional<Cyclone5Fpga> bridge;   // optional: an FPGA with no CPU bridge (M7 board)
  sc_core::sc_vector<dt::common::IrqOutPort> irq;
  dt::common::ClockInPort clk_in;
  dt::common::SignalInPort nconfig, dev_clrn;
  dt::common::SignalOutPort nstatus, conf_done, init_done, pll_locked, as_active;
  tlm_utils::simple_initiator_socket_optional<Cyclone5Fpga> as_spi;
  tlm_utils::simple_target_socket_optional<Cyclone5Fpga> jtag;
  sc_core::sc_vector<dt::common::NetPort> io;

  SC_HAS_PROCESS(Cyclone5Fpga);
  // Throws std::invalid_argument with every configuration error (CheckReport::text()).
  Cyclone5Fpga(sc_core::sc_module_name n, Cv5Config cfg);
  ~Cyclone5Fpga() override;

  const Cv5Config& config() const { return cfg_; }
  const CheckReport& cv5_report() const { return rep_; }
  State state() const { return state_; }
  Source source() const { return src_; }
  const BitstreamInfo& loaded() const { return loaded_; }   // valid in user mode
  std::string last_error() const { return last_error_; }
  uint64_t configurations() const { return configs_; }
  uint64_t failed_configurations() const { return fails_; }
  double fabric_clock_hz() const { return fabric_hz_.read(); }
  dt::fpga::FpgaContainer& image(unsigned i) { return *images_.at(i); }
  unsigned image_count() const { return static_cast<unsigned>(images_.size()); }
  dt::fpga::IpBlock* block(const std::string& id) const { return find_block(active_, id); }
  int io_index(const std::string& pin) const;
  const JtagTap& tap() const { return tap_; }
  uint32_t idcode() const { return rep_.part.device->idcode; }

  // max10::DeviceServices (for the soft IP blocks)
  const dt::fpga::max10::CheckReport& report() const override { return m10_rep_; }
  bool user_mode() const override { return state_ == State::UserMode; }
  unsigned active_image() const override { return active_; }
  const sc_core::sc_event& user_mode_event() const override { return mode_ev_; }
  dt::fpga::max10::FlashCtrl& flash() override { return no_flash_; }
  uint16_t adc_code(unsigned, unsigned) override { return 0; }
  dt::fpga::max10::DualBootState& dual_boot() override { return no_db_; }
  void request_reconfig(uint32_t source, int image) override;
  unsigned msm_cs() const override { return user_mode() ? 1u : 0u; }
  dt::fpga::IpBlock* find_block(unsigned image, const std::string& id) const override;
  std::vector<dt::fpga::IpBlock*> blocks(unsigned image) const override;
  dt::obs::Publisher& publisher() override { return pub_; }

  // JtagTap::Device
  uint32_t jtag_usercode() override { return user_mode() ? loaded_.usercode : 0xFFFFFFFFu; }
  uint32_t jtag_status() override;
  void jtag_instruction(uint16_t ir) override;
  void jtag_idle(uint16_t ir) override;
  void jtag_program_byte(uint8_t b) override;
  void jtag_reset() override {}

 private:
  enum class Load { Ok, Fail, Aborted };
  void b_transport(tlm::tlm_generic_payload& gp, sc_core::sc_time& delay);
  unsigned transport_dbg(tlm::tlm_generic_payload& gp);
  void jtag_b_transport(tlm::tlm_generic_payload& gp, sc_core::sc_time& delay);
  void cfg_thread();
  void clock_thread();
  Load as_load(BitstreamInfo& info, std::string& why);
  Load jtag_load(BitstreamInfo& info, std::string& why);
  Load finish(const BitstreamInfo& info);     // CONF_DONE, initialization, user mode
  bool wait_or_abort(double s);               // false: nCONFIG low or a new request
  bool interrupted() const;
  double spi_read(uint64_t addr, uint8_t* buf, size_t n);   // returns the frame time (s)
  bool check_image(const BitstreamInfo& info, std::string& why) const;
  void fail(const std::string& why);
  void update_resets();
  void update_irqs();
  void apply_pulls();
  void set_pins(bool st, bool cd, bool init);
  void enter(State s);
  bool nconfig_high() { return dt::common::read_or(nconfig, true); }
  double clk_in_hz() { return clk_in.size() > 0 ? clk_in->read() : cfg_.clock_hz; }
  void end_of_elaboration() override;
  void start_of_simulation() override;

  Cv5Config cfg_;
  CheckReport rep_;
  dt::fpga::max10::CheckReport m10_rep_;
  dt::fpga::max10::FlashCtrl no_flash_;
  dt::fpga::max10::DualBootState no_db_;
  std::vector<std::unique_ptr<dt::fpga::FpgaContainer>> images_;
  std::vector<std::unique_ptr<tlm_utils::simple_initiator_socket<Cyclone5Fpga>>> to_img_;
  std::vector<std::unique_ptr<sc_core::sc_signal<bool, sc_core::SC_MANY_WRITERS>>> img_reset_;
  std::vector<std::vector<std::unique_ptr<sc_core::sc_signal<bool>>>> img_irq_;
  dt::common::ClockRate fabric_hz_;
  State state_ = State::PowerUp;
  Source src_ = Source::None;
  unsigned active_ = 0;
  BitstreamInfo loaded_;
  std::string last_error_;
  bool last_failed_ = false;
  uint64_t configs_ = 0, fails_ = 0;
  bool pins_st_ = false, pins_cd_ = false, pins_init_ = false;
  // requests from JTAG / blocks, handled by cfg_thread
  bool req_reconfig_ = false, req_program_ = false, req_startup_ = false;
  bool jtag_session_ = false;
  unsigned startup_idle_ = 0;
  std::vector<uint8_t> jtag_buf_;
  JtagTap tap_;
  bool pll_lock_ = false;
  std::vector<int> io_pull_ids_;
  sc_core::sc_event req_ev_, mode_ev_, pull_ev_;
  dt::obs::Publisher pub_;
};

const char* to_string(Cyclone5Fpga::State s);

}  // namespace dt::fpga::cyclone5
