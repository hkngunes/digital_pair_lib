// SPDX-License-Identifier: Apache-2.0
// Micron MT25QL256ABA (256 Mb, 3 V, multiple I/O serial NOR flash) - functional model core.
//
// The core has no SystemC dependency: it is driven with explicit simulation times (seconds)
// and chip-select / shift calls, so it can be unit-tested on its own and wrapped by the
// SystemC/TLM component in mt25ql256_sc.hpp.
//
// Tags in comments:
//   [DS]   stated in the MT25QL256ABA datasheet (Micron, Rev. H 10/16 and Rev. I 07/17),
//          table numbers in VERI_SAYFASI_NOTLARI.md
//   [DM]   Micron value that could not be read in this environment (timing table); taken
//          from the MT25Q family data, to be checked against Table 49 of the PDF
//   [F-n]  model assumption, listed in VERI_SAYFASI_NOTLARI.md
#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "dt/obs/hub.hpp"

namespace dt::memory::mt25ql256 {

// ---- geometry [DS Table 3/4, memory map] ----------------------------------------------------
constexpr uint32_t kSizeBytes = 32u << 20;     // 256 Mb
constexpr uint32_t kPageBytes = 256;
constexpr uint32_t kSectorBytes = 64u << 10;   // 512 uniform 64 KB sectors
constexpr uint32_t kSectors = kSizeBytes / kSectorBytes;
constexpr uint32_t kSub32Bytes = 32u << 10;
constexpr uint32_t kSub4Bytes = 4u << 10;
constexpr unsigned kOtpBytes = 64;             // + control byte 64 (bit 0 = lock) [F-15]

// ---- identification [DS Table 21/22] --------------------------------------------------------
constexpr uint8_t kManufacturerId = 0x20;      // Micron
constexpr uint8_t kMemoryType = 0xBA;          // 3 V
constexpr uint8_t kCapacity = 0x19;            // 256 Mb
constexpr uint8_t kRemainingIdBytes = 0x10;
// Extended device ID for ...ABA8...: bit 6 = 2nd generation, bit 5 = 0 standard BP scheme,
// bit 3 = 0 DQ3 is HOLD#, bit 2 = 1 additional RESET# pin (pin option 8), bits 1:0 = 00.
constexpr uint8_t kExtendedDeviceId = 0x44;

// ---- register bits [DS] ----------------------------------------------------------------------
namespace sr {  // status register (Table 5)
constexpr uint8_t kWip = 1u << 0;
constexpr uint8_t kWel = 1u << 1;
constexpr uint8_t kBp0 = 1u << 2, kBp1 = 1u << 3, kBp2 = 1u << 4;
constexpr uint8_t kTb = 1u << 5;
constexpr uint8_t kBp3 = 1u << 6;
constexpr uint8_t kSrwd = 1u << 7;
constexpr uint8_t kNvMask = 0xFC;  // bits 7:2 are nonvolatile
}  // namespace sr
namespace fsr {  // flag status register (Table 7)
constexpr uint8_t kAddr4 = 1u << 0;
constexpr uint8_t kProtection = 1u << 1;
constexpr uint8_t kProgramSuspend = 1u << 2;
constexpr uint8_t kProgram = 1u << 4;
constexpr uint8_t kErase = 1u << 5;
constexpr uint8_t kEraseSuspend = 1u << 6;
constexpr uint8_t kReady = 1u << 7;
}  // namespace fsr

enum class Protocol { Extended, Dual, Quad };
enum class Timing { Typical, Max, Instant };

// Program/erase durations in seconds [DM] (typical / maximum).
struct Durations {
  double write_status = 1.3e-3, write_nvcr = 0.2, page_program = 0.12e-3, erase_4k = 0.05,
         erase_32k = 0.1, erase_64k = 0.15, bulk_erase = 153.0, suspend_latency = 30e-6,
         enter_dpd = 3e-6, release_dpd = 30e-6;
  static Durations typical() { return {}; }
  static Durations maximum() {
    Durations d;
    d.write_status = 8e-3; d.write_nvcr = 1.0; d.page_program = 1.8e-3; d.erase_4k = 0.4;
    d.erase_32k = 1.0; d.erase_64k = 1.0; d.bulk_erase = 460.0;
    return d;
  }
  static Durations instant() {
    Durations d;
    d.write_status = d.write_nvcr = d.page_program = d.erase_4k = d.erase_32k = d.erase_64k =
        d.bulk_erase = d.suspend_latency = d.enter_dpd = d.release_dpd = 0.0;
    return d;
  }
};

struct Config {
  Timing timing = Timing::Typical;
  uint16_t nvcr = 0xFFFF;              // factory default [DS Table 8]
  uint8_t status_nv = 0x00;            // SRWD, BP3..0, TB at power-up [F-1]
  std::array<uint8_t, 14> uid{};       // READ ID bytes 7..20 (factory unique ID) [F-2]
  bool check_clock = true;             // sclk / dummy-cycle checks against Tables 10/11
  uint8_t fill = 0xFF;                 // erased content
};

class Core {
 public:
  explicit Core(Config cfg = {});

  // ---- SPI (chip-select framed) --------------------------------------------------------------
  // S# falls.
  void select(double t_s);
  // Shift one part of the S#-low period (rule QS2..QS5 in dt/iface/spi_lanes.hpp): `bits`
  // bits in time order, MSB first, `lanes` data lines, SDR or DTR. The device overwrites the
  // bits it drives; on a single lane every bit it does not drive reads 1 (MISO high-Z, SP4).
  // sclk_hz = 0 means unknown (no timing checks, all bits at t_s).
  void shift(uint8_t* data, unsigned bits, unsigned lanes, bool dtr, double sclk_hz, double t_s);
  // S# rises: the command is executed (commands only run when S# rises on a byte boundary).
  void deselect(double t_s);
  bool selected() const { return selected_; }
  // Convenience for single-lane masters: select + shift(all bytes, 1 lane) + deselect.
  std::vector<uint8_t> transfer(const std::vector<uint8_t>& mosi, double t_s, double sclk_hz = 0.0);

  // ---- pins ----------------------------------------------------------------------------------
  void set_reset_n(bool level, double t_s);  // RESET# pin: low = reset, held while low
  void set_wp_n(bool level) { wp_n_ = level; }  // W#/DQ2 (extended protocol only)
  void set_hold_n(bool level, double t_s);   // HOLD#/DQ3: only reported [F-20]

  // ---- time ----------------------------------------------------------------------------------
  // Finishes every operation that ends at or before t_s (completion events are published).
  void advance(double t_s);
  // Absolute time of the next internal state change (op end, suspend, power-down), or -1.
  double next_event_s() const;

  // ---- inspection (no protocol side effects) -------------------------------------------------
  uint8_t status() const;
  uint8_t flag_status() const;
  uint16_t nvcr() const { return nvcr_; }
  uint8_t vcr() const { return vcr_; }
  uint8_t evcr() const { return evcr_; }
  uint8_t ear() const { return ear_; }
  bool four_byte() const { return four_byte_; }
  Protocol protocol() const;
  bool dtr_protocol() const { return !(evcr_ & 0x20); }
  bool busy() const { return active_.has_value() && !suspend_pending(); }
  bool program_suspended() const { return susp_prog_.has_value(); }
  bool erase_suspended() const { return susp_erase_.has_value(); }
  bool deep_power_down() const { return dpd_; }
  bool xip_active() const { return xip_cmd_ != 0; }
  uint8_t xip_command() const { return xip_cmd_; }
  bool sector_protected(uint32_t sector) const;
  uint8_t volatile_lock(uint32_t sector) const { return vlock_.at(sector); }
  bool nv_locked(uint32_t sector) const { return nvlock_.at(sector); }
  const std::array<uint8_t, kOtpBytes + 1>& otp() const { return otp_; }
  const std::vector<uint8_t>& sfdp() const { return sfdp_; }
  uint64_t programs_done() const { return programs_; }
  uint64_t erases_done() const { return erases_; }

  // ---- back door (test system, loader; no timing, no protection) ----------------------------
  const std::vector<uint8_t>& array() const { return mem_; }
  uint8_t peek(uint32_t addr) const { return mem_[addr % kSizeBytes]; }
  void poke(uint32_t addr, const uint8_t* src, size_t n);
  void fill(uint8_t value);
  // Raw binary image placed at `offset` (rest unchanged). Throws std::runtime_error.
  void load_image(const std::string& path, uint32_t offset);
  // Array + nonvolatile state (status bits, NVCR, OTP, nonvolatile lock bits).
  void save_state(const std::string& path) const;   // writes path and path + ".nv"
  bool load_state(const std::string& path);         // false if path does not exist
  // The next PROGRAM or ERASE fails: flag status bit 4/5 set, array unchanged [F-12].
  void fail_next_operation() { fail_next_ = true; }
  // Power cycle: nonvolatile state is kept, volatile state comes from NVCR [DS Table 8-10].
  void power_on(double t_s);

  dt::obs::Publisher& publisher() { return pub_; }

  // ---- command table -------------------------------------------------------------------------
  enum class Kind : uint8_t {
    ReadArray, ReadSfdp, ReadId, ReadSr, ReadFsr, ReadNvcr, ReadVcr, ReadEvcr, ReadEar, ReadOtp,
    ReadVLock, ReadNvLock, WriteEnable, WriteDisable, WriteSr, WriteNvcr, WriteVcr, WriteEvcr,
    WriteEar, ClearFsr, Program, ProgramOtp, Erase4k, Erase32k, Erase64k, BulkErase, Suspend,
    Resume, Enter4b, Exit4b, EnterQuad, ExitQuad, EnterDpd, ReleaseDpd, ResetEnable,
    ResetMemory, WriteVLock, WriteNvLock, EraseNvLock, NotModeled
  };
  struct Cmd {
    uint8_t op;
    Kind kind;
    const char* name;
    uint8_t addr;            // 0, 3 (always), 4 (always), 34 = 3 or 4 by address mode
    uint8_t addr_lanes;      // extended protocol
    uint8_t data_lanes;      // extended protocol
    bool dtr;                // DTR command (address and data on both edges)
    int8_t dummy[3];         // default dummy clocks per protocol (Ext/Dual/Quad), -1 = n.a.
    uint8_t protocols;       // bit 0 Extended, bit 1 Dual, bit 2 Quad
    bool vcr_dummy;          // dummy count follows VCR[7:4] when set (fast reads) [F-5]
  };
  static const Cmd* find_command(uint8_t op);

 private:
  enum class Ph : uint8_t { Cmd, Addr, Dummy, DataIn, DataOut, Done, Ignore };
  struct Op {
    Kind kind;
    double end_s;
    double remaining_s = 0.0;
    uint32_t addr = 0;
    uint32_t len = 0;
    std::vector<uint8_t> data;
    bool fail = false;
    uint16_t value = 0;
  };
  static Op make_op(Kind k) {
    Op op;
    op.kind = k;
    op.end_s = 0.0;
    return op;
  }

  void start_command(double t_s);
  bool admit(const Cmd& c, double t_s);
  void after_address(double t_s);
  void enter_data_phase();
  uint8_t next_out_byte(double t_s);
  void execute(double t_s);
  void start_op(Op op, double dur_s, double t_s);
  void finish_op(Op& op, double t_s);
  void do_reset(double t_s, const char* why);
  void apply_nvcr_defaults();
  unsigned lanes_for(Ph ph) const;
  bool dtr_for(Ph ph) const;
  unsigned dummy_clocks(const Cmd& c) const;
  void check_clock(const Cmd& c, unsigned dummy, double sclk_hz, double t_s);
  bool range_protected(uint32_t addr, uint32_t len) const;
  bool range_in_suspended_erase(uint32_t addr, uint32_t len) const;
  uint32_t effective_address() const;
  bool suspend_pending() const { return suspend_at_ >= 0.0; }
  void build_sfdp();
  void emit(double t_s, const std::string& type, std::map<std::string, std::string> d = {},
            dt::obs::Level l = dt::obs::Level::Info) const {
    pub_.emit(t_s, type, std::move(d), l);
  }

  Config cfg_;
  Durations dur_;
  dt::obs::Publisher pub_{"mt25ql256"};

  // arrays
  std::vector<uint8_t> mem_;
  std::array<uint8_t, kOtpBytes + 1> otp_{};
  std::vector<uint8_t> sfdp_;
  std::vector<uint8_t> vlock_;   // per sector: bit 0 write lock, bit 1 lock down
  std::vector<bool> nvlock_;     // per sector: true = protected

  // registers
  uint8_t sr_nv_ = 0;     // bits 7:2
  bool wel_ = false;
  uint8_t fsr_err_ = 0;   // bits 5, 4, 1
  uint16_t nvcr_ = 0xFFFF;
  uint8_t vcr_ = 0xFB, evcr_ = 0xDF, ear_ = 0;
  bool four_byte_ = false;
  bool wp_n_ = true;
  bool hold_n_ = true;
  bool reset_low_ = false;

  // operations
  std::optional<Op> active_, susp_prog_, susp_erase_;
  double suspend_at_ = -1.0;
  bool fail_next_ = false;
  bool dpd_ = false;
  double dpd_at_ = -1.0, wake_at_ = -1.0;
  bool reset_enabled_ = false;
  uint8_t xip_cmd_ = 0;
  uint64_t programs_ = 0, erases_ = 0;

  // S#-low frame state
  bool selected_ = false;
  Ph ph_ = Ph::Done;
  const Cmd* cmd_ = nullptr;
  bool from_xip_ = false;
  uint32_t shreg_ = 0;
  unsigned ph_bits_ = 0;      // bits received in the current phase
  unsigned addr_bytes_ = 0;
  uint32_t addr_ = 0;
  unsigned dummy_left_ = 0, dummy_total_ = 0;
  bool xip_confirm_ = true;   // DQ0 of the first dummy clock
  std::vector<uint8_t> din_;
  uint8_t in_byte_ = 0;
  unsigned in_bits_ = 0;
  uint32_t out_ptr_ = 0;      // array address / register byte index
  uint32_t out_count_ = 0;    // bytes started on the output
  uint8_t out_byte_ = 0;
  unsigned out_bits_ = 0;     // bits of out_byte_ still to send
  double frame_t0_ = 0.0;
  double sclk_hz_ = 0.0;
  bool clock_checked_ = false;
};

const char* protocol_name(Protocol p);

}  // namespace dt::memory::mt25ql256
