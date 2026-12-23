// SPDX-License-Identifier: Apache-2.0
// EMIF 16-bit asynchronous bridge, core model (plain C++, no SystemC).
//
// What it does: one CPU access into an EMIF chip-select window becomes one or more
// 16-bit external bus cycles; each cycle becomes one access in the FPGA container's
// address map. The core also computes how many EMxCLK cycles the access takes on the
// real bus (setup/strobe/hold, turnaround, extended wait, timeout).
//
// Address path (all configurable, see Config):
//   CPU offset in the CS window (bytes or 16-bit words, `cpu_addressing`)
//     -> external word address  w = (offset_words) mod 2^ext_addr_bits   (partial decode/alias)
//     -> FPGA address           a = fpga_base + (w << addr_shift)
// Data path: 16-bit little-endian on the FPGA side (bus.hpp B3); `swap_bytes` swaps the
// two lanes (FPGA wired D[15:8]<->D[7:0]); 32-bit CPU accesses are split into two
// cycles, low half at the lower word address (C28x), in `split_order`; `word_swap`
// puts the high half at the lower address instead.
// Errors: the async EMIF has no error signal. An FPGA-side error therefore reads as
// `float_value` and the write is lost (on_fpga_error = Float), unless the model is
// asked to report it to the CPU as a bus error (Propagate) for debugging.
#pragma once

#include <cstdint>
#include <functional>
#include <map>
#include <string>

#include "dt/fpga/bridges/emif16/emif_async.hpp"

namespace dt::fpga::emif16 {

enum class Status { Ok, AddressError, BurstError, ByteEnableError, FpgaError };
const char* status_name(Status s);

struct Config {
  enum class CpuAddressing { Byte, Word16 };
  enum class SplitOrder { LowFirst, HighFirst };
  enum class OnFpgaError { Float, Propagate };

  unsigned emif = 1;            // 1 or 2 (EMIF2 has only CS2)
  unsigned cs = 2;              // 2..4
  uint32_t window_words = 0;    // 0 = full CS window of emif/cs
  uint8_t ext_addr_bits = 0;    // 0 = from emif/cs (EMIF1 21, EMIF2 13)
  CpuAddressing cpu_addressing = CpuAddressing::Byte;  // TLM address unit on the CPU side
  uint64_t fpga_base = 0;       // added to the FPGA-side address
  unsigned addr_shift = 1;      // FPGA addr = fpga_base + (word << addr_shift); 1 = byte-addressed container
  SplitOrder split_order = SplitOrder::LowFirst;
  bool word_swap = false;       // 32-bit: high half at the lower word address
  bool swap_bytes = false;      // swap D[15:8] and D[7:0]
  OnFpgaError on_fpga_error = OnFpgaError::Float;
  uint16_t float_value = 0xFFFF;  // read value when nothing answers (bus pulled up, E-7)
  uint32_t cs_cr = emif::kCsCrReset;   // ASYNC_CSx_CR value (used if no live value is given)
  uint32_t wccr = emif::kWccrReset;    // ASYNC_WCCR value
  uint32_t fpga_wait_cycles = 0;       // EMxCLK cycles the FPGA holds EMxWAIT per bus cycle
  bool latency_as_wait = true;         // FPGA-side latency (TLM delay) also drives EMxWAIT
};

// One 16-bit cycle on the FPGA side. data: write value / read result (FPGA lane order).
// be: bit0 = D[7:0] (lower byte address), bit1 = D[15:8].
// The callee may add latency in seconds (FPGA block response time).
struct FpgaCycle {
  bool write = false;
  uint64_t addr = 0;
  uint16_t data = 0;
  uint8_t be = 0x3;
  double latency_s = 0.0;
};
using FpgaPort = std::function<Status(FpgaCycle&)>;

struct AccessResult {
  Status status = Status::Ok;
  uint32_t bus_cycles = 0;       // 16-bit cycles issued
  uint64_t emif_cycles = 0;      // EMxCLK cycles taken in total (incl. turnaround/wait)
  uint64_t wait_cycles = 0;      // EMxWAIT cycles the FPGA asked for (before EW and the timeout)
  bool timeout = false;          // extended wait exceeded MAX_EXT_WAIT (AT)
  bool timing_violation = false; // FPGA needed wait states but EW = 0
  bool fpga_error = false;       // FPGA side answered with an error
  bool width_mismatch = false;   // ASIZE in cs_cr is not 16 bit
};

struct Stats {
  uint64_t reads = 0, writes = 0, bus_cycles = 0, emif_cycles = 0;
  uint64_t timeouts = 0, timing_violations = 0, fpga_errors = 0;
};

class Core {
 public:
  explicit Core(Config cfg = {});

  const Config& config() const { return cfg_; }
  // Window size in bytes as seen through the CPU socket (Byte addressing) or words.
  uint64_t window_size_cpu_units() const;
  uint32_t window_words() const { return window_words_; }
  uint8_t ext_addr_bits() const { return ext_bits_; }

  // Live EMIF configuration (CPU-side EMIF controller model writes these).
  void set_cs_cr(uint32_t v) { cfg_.cs_cr = v; }
  void set_wccr(uint32_t v) { cfg_.wccr = v; }

  // One CPU access. `cpu_off`: offset into the CS window in CPU units.
  // `len` bytes (1, 2 or a multiple of 2), `be` = TLM byte enables or nullptr.
  // emif_clk_hz is only used to turn FPGA latency into wait cycles.
  AccessResult access(bool write, uint64_t cpu_off, uint8_t* data, unsigned len, const uint8_t* be,
                      unsigned be_len, double emif_clk_hz, const FpgaPort& fpga);

  // Address helpers (also used by transport_dbg).
  uint32_t ext_word(uint64_t cpu_off_bytes) const;
  uint64_t fpga_addr(uint32_t ext_word) const { return cfg_.fpga_base + (uint64_t(ext_word) << cfg_.addr_shift); }

  const Stats& stats() const { return stats_; }
  void reset();  // turnaround state and statistics

 private:
  Config cfg_;
  uint32_t window_words_ = 0;
  uint8_t ext_bits_ = 21;
  int last_dir_ = -1;  // -1 none, 0 read, 1 write (for turnaround)
  Stats stats_;
};

// Build a Config from board-file params (manifest.yaml names; values as strings, numbers
// decimal or 0x-hex). `base` (C28x word address of the window, as in the architecture doc
// example) selects the chip select when `cs` is not given and must agree with it otherwise.
// `width` must be 16. emif_clk_hz (if non-null) receives the emif_clk_hz param (default 100e6).
// Throws std::invalid_argument naming the bad param.
Config config_from_params(const std::map<std::string, std::string>& p, double* emif_clk_hz = nullptr);

// Parse helpers for manifest strings.
Config::CpuAddressing parse_cpu_addressing(const std::string& s);
Config::SplitOrder parse_split_order(const std::string& s);
Config::OnFpgaError parse_on_fpga_error(const std::string& s);

}  // namespace dt::fpga::emif16
