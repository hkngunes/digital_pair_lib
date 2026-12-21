// SPDX-License-Identifier: Apache-2.0
// IEEE 1149.1 TAP controller of a Cyclone V (plain C++, no SystemC) and a helper that builds
// TMS/TDI sequences for a JTAG master (programmer stand-in, tests).
//
// Clock convention (one call = one TCK cycle): clock(tms, tdi) returns the TDO level the
// master samples at this rising edge, i.e. what the TAP drove since the previous falling edge:
// the LSB of the selected shift register while in Shift-IR / Shift-DR, otherwise 1 (not
// driven, pulled up). Then the edge is applied: Capture loads, Shift shifts TDI in at the MSB,
// Update applies, and the state follows TMS.
//
// Instruction register: 10 bits (JTAG chapter). Capture-IR loads 0b0101010101 (C-15).
// Implemented instructions, everything else selects BYPASS and is reported as unsupported:
//   IDCODE 0x006 (32 bit), BYPASS 0x3FF (1 bit), USERCODE 0x007 (32 bit, from the loaded bitstream),
//   PULSE_NCONFIG 0x001 (device reconfigures from its MSEL scheme on entering Run-Test/Idle),
//   PROGRAM 0x002 (Shift-DR bits are configuration data, bytes LSB first, C-10),
//   STARTUP 0x003 (after >= kStartupCycles Run-Test/Idle clocks the device checks the data and starts),
//   CHECK_STATUS 0x004 (32-bit status word, model layout C-16: bit0 CONF_DONE, bit1 nSTATUS,
//                       bit2 INIT_DONE, bit3 last configuration failed, bits 7:4 state code).
// Boundary scan (SAMPLE/PRELOAD, EXTEST, CLAMP, HIGHZ) and USER0/USER1 are not modelled.
#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace dt::fpga::cyclone5 {

enum class TapState : uint8_t {
  TestLogicReset, RunTestIdle, SelectDR, CaptureDR, ShiftDR, Exit1DR, PauseDR, Exit2DR, UpdateDR,
  SelectIR, CaptureIR, ShiftIR, Exit1IR, PauseIR, Exit2IR, UpdateIR,
};
const char* to_string(TapState s);
TapState tap_next(TapState s, bool tms);

namespace jtag {
enum Instr : uint16_t {
  PULSE_NCONFIG = 0x001, PROGRAM = 0x002, STARTUP = 0x003, CHECK_STATUS = 0x004, SAMPLE = 0x005,
  IDCODE = 0x006, USERCODE = 0x007, CLAMP = 0x00A, HIGHZ = 0x00B, USER0 = 0x00C, CONFIG_IO = 0x00D,
  USER1 = 0x00E, EXTEST = 0x00F, BYPASS = 0x3FF,
};
constexpr unsigned kIrBits = 10;
constexpr uint16_t kIrCapture = 0x155;
constexpr unsigned kStartupCycles = 1;   // C-17: Run-Test/Idle clocks after STARTUP
const char* name(uint16_t ir);
}  // namespace jtag

class JtagTap {
 public:
  // What the TAP asks of / tells the device. All calls happen inside clock().
  class Device {
   public:
    virtual ~Device() = default;
    virtual uint32_t jtag_usercode() = 0;
    virtual uint32_t jtag_status() = 0;
    virtual void jtag_instruction(uint16_t ir) = 0;      // Update-IR with the new instruction
    virtual void jtag_idle(uint16_t ir) = 0;             // one TCK cycle in Run-Test/Idle
    virtual void jtag_program_byte(uint8_t b) = 0;       // PROGRAM: one configuration byte shifted in
    virtual void jtag_reset() = 0;                       // entered Test-Logic-Reset
  };

  JtagTap(uint32_t idcode, Device* dev) : idcode_(idcode), dev_(dev) {}
  bool clock(bool tms, bool tdi);
  TapState state() const { return st_; }
  uint16_t ir() const { return ir_; }
  uint64_t cycles() const { return cycles_; }
  bool supported(uint16_t ir) const;

 private:
  void capture_dr();
  uint32_t idcode_;
  Device* dev_;
  TapState st_ = TapState::TestLogicReset;
  uint16_t ir_ = jtag::IDCODE;
  uint64_t sr_ = 0;          // shift register (IR or DR), LSB shifts out first
  unsigned len_ = 1;
  uint8_t prog_byte_ = 0;
  unsigned prog_bits_ = 0;
  uint64_t cycles_ = 0;
};

// Builds TMS/TDI bit sequences (bit i = TCK cycle i) starting in Run-Test/Idle (after reset()).
struct JtagSeq {
  std::vector<bool> tms, tdi;
  void clk(bool m, bool d = false) { tms.push_back(m); tdi.push_back(d); }
  void reset() { for (int i = 0; i < 5; ++i) clk(true); clk(false); }       // -> Run-Test/Idle
  void idle(unsigned n) { for (unsigned i = 0; i < n; ++i) clk(false); }
  // Shift `n` bits of `v` (LSB first) through IR; ends in Run-Test/Idle. Returns the index of the first shift cycle.
  size_t ir(uint64_t v, unsigned n = jtag::kIrBits);
  // Shift `n` bits of `v` (LSB first) through DR; ends in Run-Test/Idle.
  size_t dr(uint64_t v, unsigned n);
  // Shift bytes (each LSB first) through DR; ends in Run-Test/Idle.
  size_t dr_bytes(const uint8_t* p, size_t n);
  size_t size() const { return tms.size(); }
  // Pack to the jtag_scan frame layout (bit i of byte i/8, LSB first).
  static std::vector<uint8_t> pack(const std::vector<bool>& bits);
  // Read `n` TDO bits starting at cycle `at` from a packed TDO frame.
  static uint64_t take(const std::vector<uint8_t>& tdo, size_t at, unsigned n);
};

}  // namespace dt::fpga::cyclone5
