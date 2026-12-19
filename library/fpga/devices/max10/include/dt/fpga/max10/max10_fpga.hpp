// SPDX-License-Identifier: Apache-2.0
// Intel (Altera) MAX 10 device model (manifest types intel_max10_10m16, ...). Architecture doc
// section 5: the generic FPGA container specialised with what the device offers and what
// software can observe. The fabric is NOT modelled gate by gate.
//
//   bridge      TLM target: CPU-side bridge (EMIF16 ...). Forwarded to the active image's
//               FpgaContainer. Not in user mode (configuring, nCONFIG low, error) -> GENERIC_ERROR.
//   irq[i]      FPGA interrupt pins (I1 level), OR of the blocks on line i of the active image.
//   clk_in      board oscillator into the FPGA clock pin (Hz, C1). Unbound -> config clock_hz.
//   nconfig     nCONFIG pin level (true = high). Low: reset, nSTATUS/CONF_DONE low; rising edge
//               starts a new configuration. Unbound -> high.
//   config_sel  CONFIG_SEL pin level (dual_compressed: image to load). Unbound -> config_sel.
//   dev_clrn    DEV_CLRn pin level (true = high); low holds the fabric in reset. Unbound -> high.
//   nstatus, conf_done, init_done   configuration status pins (true = high).
//   pll_locked  PLL lock (when fabric_clock uses a PLL).
//   io[k]       user I/O pins (dt::common::Net), one per assigned pin name, sorted by name:
//               io_index("PIN_A2"). Weak pull-up during configuration (M-9), then the block drives.
//   adc_in[k]   analog inputs (V, A1). k = adc * 17 + channel; channel 0 = ANAIN, 1..16 = ADCIN.
//   die_temp    die temperature (degC) for the temperature sensing diode (ADC channel 17).
//
// Configuration time: report().config_time_s (device table maximum by default). During it the
// fabric is held in reset; block RAM contents are reset (reconfiguration loses them, flash keeps).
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
#include "dt/fpga/max10/blocks.hpp"
#include "dt/fpga/max10/config.hpp"
#include "dt/fpga/max10/max10_block.hpp"
#include "dt/obs/hub.hpp"

namespace dt::fpga::max10 {

class Max10Fpga : public sc_core::sc_module, public DeviceServices {
 public:
  enum class State { PowerUp, Reset, Configuring, UserMode, Error };

  tlm_utils::simple_target_socket<Max10Fpga> bridge;
  sc_core::sc_vector<dt::common::IrqOutPort> irq;
  dt::common::ClockInPort clk_in;
  dt::common::SignalInPort nconfig, config_sel, dev_clrn;
  dt::common::SignalOutPort nstatus, conf_done, init_done, pll_locked;
  sc_core::sc_vector<dt::common::NetPort> io;
  sc_core::sc_vector<dt::common::AnalogInPort> adc_in;
  dt::common::AnalogInPort die_temp;

  SC_HAS_PROCESS(Max10Fpga);
  // Throws std::invalid_argument with every configuration error (CheckReport::text()).
  Max10Fpga(sc_core::sc_module_name n, Max10Config cfg);
  ~Max10Fpga() override;

  const Max10Config& config() const { return cfg_; }
  State state() const { return state_; }
  double fabric_clock_hz() const { return fabric_hz_.read(); }
  dt::fpga::FpgaContainer& image(unsigned i) { return *images_.at(i); }
  unsigned image_count() const { return static_cast<unsigned>(images_.size()); }
  dt::fpga::IpBlock* block(const std::string& id) const { return find_block(active_, id); }
  int io_index(const std::string& pin) const;          // -1 if the pin is not assigned
  uint64_t reconfigurations() const { return configs_; }

  // DeviceServices
  const CheckReport& report() const override { return rep_; }
  bool user_mode() const override { return state_ == State::UserMode; }
  unsigned active_image() const override { return active_; }
  const sc_core::sc_event& user_mode_event() const override { return mode_ev_; }
  FlashCtrl& flash() override { return flash_; }
  uint16_t adc_code(unsigned adc, unsigned channel) override;
  DualBootState& dual_boot() override { return db_; }
  void request_reconfig(uint32_t source, int image) override;
  unsigned msm_cs() const override { return user_mode() ? active_ + 1u : 0u; }
  dt::fpga::IpBlock* find_block(unsigned image, const std::string& id) const override;
  std::vector<dt::fpga::IpBlock*> blocks(unsigned image) const override;
  dt::obs::Publisher& publisher() override { return pub_; }

 private:
  void b_transport(tlm::tlm_generic_payload& gp, sc_core::sc_time& delay);
  unsigned transport_dbg(tlm::tlm_generic_payload& gp);
  void cfg_thread();
  void clock_thread();
  void update_resets();
  void update_irqs();
  void apply_pulls();
  void set_pins(bool st, bool cd, bool init);
  void enter(State s);
  bool pin_level(dt::common::SignalInPort& p, bool dflt) { return dt::common::read_or(p, dflt); }
  double clk_in_hz() { return clk_in.size() > 0 ? clk_in->read() : cfg_.clock_hz; }
  void end_of_elaboration() override;
  void start_of_simulation() override;
  void end_of_simulation() override;

  Max10Config cfg_;
  CheckReport rep_;
  std::vector<std::unique_ptr<dt::fpga::FpgaContainer>> images_;
  std::vector<std::unique_ptr<tlm_utils::simple_initiator_socket<Max10Fpga>>> to_img_;
  std::vector<std::unique_ptr<sc_core::sc_signal<bool, sc_core::SC_MANY_WRITERS>>> img_reset_;
  std::vector<std::vector<std::unique_ptr<sc_core::sc_signal<bool>>>> img_irq_;   // [image][line]
  dt::common::ClockRate fabric_hz_;
  State state_ = State::PowerUp;
  unsigned active_ = 0;
  uint64_t configs_ = 0;
  FlashCtrl flash_;
  DualBootState db_;
  uint32_t req_source_ = 0;
  int req_image_ = -1;
  bool pll_lock_ = false;
  std::vector<int> io_pull_ids_;
  sc_core::sc_event reconfig_ev_, mode_ev_, pull_ev_;
  dt::obs::Publisher pub_;
};

}  // namespace dt::fpga::max10
