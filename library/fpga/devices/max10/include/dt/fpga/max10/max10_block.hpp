// SPDX-License-Identifier: Apache-2.0
// What a block placed in a MAX 10 device can see of the device, plus helpers.
//
//   DeviceServices : implemented by Max10Fpga. Configuration state, the hard blocks owned by
//                    the device (flash array + controller, ADC), dual-boot requests.
//   Max10Block     : mixin. Max10Fpga calls attach() on every block that derives from it, and
//                    binds the block's pin ports (pin_port(signal)) to the device's io[] pins.
//                    A block works without a device too (plain FpgaContainer): dev_ == nullptr.
//   RegBlock32     : IpBlock with 32-bit Avalon-style registers at word-aligned byte offsets.
//                    Accepts 8/16/32-bit and byte-enabled accesses (the EMIF16 bridge issues
//                    16-bit halves). A read has side effects (e.g. rxdata clears RRDY) only when
//                    it covers byte 0 of the register; the upper half of a 32-bit register can
//                    be read afterwards without a second side effect.
//   FlashCtrl      : the on-chip flash array and its controller state (shared by the data and
//                    CSR blocks, persists across reconfiguration like real flash).
#pragma once

#include <systemc>
#include <tlm>
#include <tlm_utils/simple_target_socket.h>

#include <cstdint>
#include <string>
#include <vector>

#include "dt/common/net.hpp"
#include "dt/fpga/container/ip_block.hpp"
#include "dt/fpga/max10/config.hpp"
#include "dt/obs/hub.hpp"

namespace dt::fpga::max10 {

class FlashCtrl {
 public:
  struct Timing { double page_erase_s = 15e-3, sector_erase_s = 350e-3, program_word_s = 30e-6; };  // M-11
  void init(const std::vector<Sector>& sectors, uint64_t total_bytes, unsigned page_bytes, Timing t);
  // Status register (CSR offset 0) at time `now` (s). busy[1:0] rs[2] ws[3] es[4] sp[9:5] 1s[31:10]
  uint32_t status(double now) const;
  uint32_t control() const { return control_; }
  // Control register write (CSR offset 4): wp bits, sector erase (se) or page erase (pe).
  // Erase addresses are ignored while busy (only wp changes). Returns 0.
  double write_control(uint32_t v, double now);
  // Data interface. Return the access time (stall while busy + operation time), seconds.
  double read(uint64_t addr, uint8_t* p, unsigned len, double now);
  double program(uint64_t addr, const uint8_t* p, const uint8_t* be, unsigned be_len, unsigned len, double now);
  void peek(uint64_t addr, uint8_t* p, unsigned len) const;
  bool writable(uint64_t addr) const;     // UFM sector and not write-protected in control
  std::vector<uint8_t>& memory() { return mem_; }
  const std::vector<Sector>& sectors() const { return sectors_; }
  uint64_t ufm_bytes() const { return ufm_; }
  bool load(const std::string& file);     // raw binary at address 0; false if missing
  bool save(const std::string& file) const;

 private:
  double stall(double now) const { return busy_until_ > now ? busy_until_ - now : 0.0; }
  std::vector<Sector> sectors_;
  std::vector<uint8_t> mem_;
  uint64_t ufm_ = 0;
  unsigned page_ = 4096;
  Timing t_;
  uint32_t control_ = 0xFFFFFFFFu;
  double busy_until_ = 0;
  unsigned busy_kind_ = 0;                // 1 erase, 2 write, 3 read
  bool rs_ = false, ws_ = false, es_ = false;
};

enum ReconfigSource : uint32_t {          // previous-state register bits 3:0 (M-12, model-defined)
  kSrcPowerUp = 0, kSrcNConfig = 1u << 0, kSrcRunConfig = 1u << 1, kSrcWatchdog = 1u << 2, kSrcCrcError = 1u << 3,
};

struct DualBootState {
  bool overwrite = false;                 // input register (offset 1 write), applied by the next trigger
  int sel = 0;
  uint32_t prev1 = 0, prev2 = 0;          // previous state application 1/2: source[3:0] | msm_cs[7:4]
};

class DeviceServices {
 public:
  virtual ~DeviceServices() = default;
  virtual const CheckReport& report() const = 0;
  virtual bool user_mode() const = 0;
  virtual unsigned active_image() const = 0;
  virtual const sc_core::sc_event& user_mode_event() const = 0;   // fires on enter/leave user mode
  virtual FlashCtrl& flash() = 0;
  virtual uint16_t adc_code(unsigned adc, unsigned channel) = 0;  // 12-bit conversion now
  virtual DualBootState& dual_boot() = 0;
  virtual void request_reconfig(uint32_t source, int image) = 0;  // image -1 = CONFIG_SEL pin
  virtual unsigned msm_cs() const = 0;                            // current state (M-12)
  virtual dt::fpga::IpBlock* find_block(unsigned image, const std::string& id) const = 0;
  virtual std::vector<dt::fpga::IpBlock*> blocks(unsigned image) const = 0;
  virtual dt::obs::Publisher& publisher() = 0;
};

class Max10Block {
 public:
  virtual ~Max10Block() = default;
  virtual void attach(DeviceServices& dev, unsigned image) { dev_ = &dev; image_ = image; }
  virtual dt::common::NetPort* pin_port(const std::string& /*signal*/) { return nullptr; }
  DeviceServices* device() const { return dev_; }
  unsigned image() const { return image_; }

 protected:
  // The block's image is configured and in user mode (always true without a device).
  bool live() const { return !dev_ || (dev_->user_mode() && dev_->active_image() == image_); }
  DeviceServices* dev_ = nullptr;
  unsigned image_ = 0;
};

class RegBlock32 : public dt::fpga::IpBlock, public Max10Block {
 public:
  tlm_utils::simple_target_socket<RegBlock32> socket;
  SC_HAS_PROCESS(RegBlock32);
  RegBlock32(sc_core::sc_module_name n, uint64_t window, double latency_ns);
  tlm::tlm_target_socket<32>& bus_socket() override { return socket; }
  uint64_t window_size() const override { return window_; }

 protected:
  // off: byte offset of the 32-bit register. Return false for "no register here" (ADDRESS_ERROR).
  virtual bool reg_read(uint32_t off, uint32_t& v, bool side_effects) = 0;
  // be: byte lanes written (bit i = bits 8i+7..8i). v holds the new bytes in those lanes.
  virtual bool reg_write(uint32_t off, uint32_t v, uint8_t be) = 0;
  // false -> GENERIC_ERROR (e.g. hard block missing). Default: true.
  virtual bool usable() const { return true; }
  // Extra time for this access (added to latency). Called before reg_read / reg_write.
  virtual double extra_delay_s(bool /*write*/, uint32_t /*off*/) { return 0.0; }
  double now_s() const { return sc_core::sc_time_stamp().to_seconds(); }
  // Request the irq output level. The write happens in the block's own process one delta
  // later, so bus callers and the block's threads may all call it (sc_signal has one writer).
  void set_irq(bool level);
  bool irq_requested() const { return irq_want_; }

 private:
  void irq_writer();
  bool irq_want_ = false;
  sc_core::sc_event irq_ev_;
  void b_transport(tlm::tlm_generic_payload& gp, sc_core::sc_time& delay);
  unsigned transport_dbg(tlm::tlm_generic_payload& gp);
  unsigned access(tlm::tlm_generic_payload& gp, bool debug, sc_core::sc_time* delay);
  uint64_t window_;
  sc_core::sc_time latency_;
};

// Drive helper for a pin port bound (or not) to a board Net.
class PinDrive {
 public:
  explicit PinDrive(const char* name) : port(name) {}
  dt::common::NetPort port;
  void connect(const std::string& who) {
    if (port.size() > 0 && id_ < 0) id_ = port->register_driver(who);
  }
  void drive(dt::common::Drive d) {
    if (id_ >= 0 && d != last_) { port->drive(id_, d); last_ = d; }
  }
  bool bound() const { return id_ >= 0; }
  bool has_port() const { return port.size() > 0; }
  bool level(bool dflt) const { return port.size() > 0 ? port->level() : dflt; }

 private:
  int id_ = -1;
  dt::common::Drive last_ = dt::common::Drive::HiZ;
};

}  // namespace dt::fpga::max10
