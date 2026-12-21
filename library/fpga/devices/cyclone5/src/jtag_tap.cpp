// SPDX-License-Identifier: Apache-2.0
#include "dt/fpga/cyclone5/jtag_tap.hpp"

namespace dt::fpga::cyclone5 {

const char* to_string(TapState s) {
  static const char* n[] = {"Test-Logic-Reset", "Run-Test/Idle", "Select-DR", "Capture-DR", "Shift-DR", "Exit1-DR",
                            "Pause-DR", "Exit2-DR", "Update-DR", "Select-IR", "Capture-IR", "Shift-IR", "Exit1-IR",
                            "Pause-IR", "Exit2-IR", "Update-IR"};
  return n[static_cast<unsigned>(s)];
}

TapState tap_next(TapState s, bool m) {
  using T = TapState;
  switch (s) {
    case T::TestLogicReset: return m ? T::TestLogicReset : T::RunTestIdle;
    case T::RunTestIdle: return m ? T::SelectDR : T::RunTestIdle;
    case T::SelectDR: return m ? T::SelectIR : T::CaptureDR;
    case T::CaptureDR: return m ? T::Exit1DR : T::ShiftDR;
    case T::ShiftDR: return m ? T::Exit1DR : T::ShiftDR;
    case T::Exit1DR: return m ? T::UpdateDR : T::PauseDR;
    case T::PauseDR: return m ? T::Exit2DR : T::PauseDR;
    case T::Exit2DR: return m ? T::UpdateDR : T::ShiftDR;
    case T::UpdateDR: return m ? T::SelectDR : T::RunTestIdle;
    case T::SelectIR: return m ? T::TestLogicReset : T::CaptureIR;
    case T::CaptureIR: return m ? T::Exit1IR : T::ShiftIR;
    case T::ShiftIR: return m ? T::Exit1IR : T::ShiftIR;
    case T::Exit1IR: return m ? T::UpdateIR : T::PauseIR;
    case T::PauseIR: return m ? T::Exit2IR : T::PauseIR;
    case T::Exit2IR: return m ? T::UpdateIR : T::ShiftIR;
    case T::UpdateIR: return m ? T::SelectDR : T::RunTestIdle;
  }
  return T::TestLogicReset;
}

namespace jtag {
const char* name(uint16_t ir) {
  switch (ir) {
    case PULSE_NCONFIG: return "PULSE_NCONFIG";
    case PROGRAM: return "PROGRAM";
    case STARTUP: return "STARTUP";
    case CHECK_STATUS: return "CHECK_STATUS";
    case SAMPLE: return "SAMPLE/PRELOAD";
    case IDCODE: return "IDCODE";
    case USERCODE: return "USERCODE";
    case CLAMP: return "CLAMP";
    case HIGHZ: return "HIGHZ";
    case USER0: return "USER0";
    case CONFIG_IO: return "CONFIG_IO";
    case USER1: return "USER1";
    case EXTEST: return "EXTEST";
    case BYPASS: return "BYPASS";
  }
  return "unknown";
}
}  // namespace jtag

bool JtagTap::supported(uint16_t ir) const {
  switch (ir) {
    case jtag::IDCODE: case jtag::BYPASS: case jtag::USERCODE: case jtag::PULSE_NCONFIG: case jtag::PROGRAM:
    case jtag::STARTUP: case jtag::CHECK_STATUS:
      return true;
  }
  return false;
}

void JtagTap::capture_dr() {
  switch (ir_) {
    case jtag::IDCODE: sr_ = idcode_; len_ = 32; break;
    case jtag::USERCODE: sr_ = dev_ ? dev_->jtag_usercode() : 0xFFFFFFFFu; len_ = 32; break;
    case jtag::CHECK_STATUS: sr_ = dev_ ? dev_->jtag_status() : 0; len_ = 32; break;
    case jtag::PROGRAM: sr_ = 0; len_ = 1; prog_byte_ = 0; prog_bits_ = 0; break;
    default: sr_ = 0; len_ = 1; break;   // BYPASS and everything not modelled
  }
}

bool JtagTap::clock(bool tms, bool tdi) {
  ++cycles_;
  const bool shifting = st_ == TapState::ShiftDR || st_ == TapState::ShiftIR;
  const bool tdo = shifting ? (sr_ & 1u) != 0 : true;
  switch (st_) {
    case TapState::CaptureIR: sr_ = jtag::kIrCapture; len_ = jtag::kIrBits; break;
    case TapState::CaptureDR: capture_dr(); break;
    case TapState::ShiftIR:
    case TapState::ShiftDR:
      if (st_ == TapState::ShiftDR && ir_ == jtag::PROGRAM) {
        prog_byte_ = static_cast<uint8_t>(prog_byte_ | (tdi ? 1u : 0u) << prog_bits_);
        if (++prog_bits_ == 8) {
          if (dev_) dev_->jtag_program_byte(prog_byte_);
          prog_byte_ = 0;
          prog_bits_ = 0;
        }
      }
      sr_ = (sr_ >> 1) | (uint64_t(tdi ? 1 : 0) << (len_ - 1));
      break;
    case TapState::UpdateIR:
      ir_ = static_cast<uint16_t>(sr_ & ((1u << jtag::kIrBits) - 1));
      if (dev_) dev_->jtag_instruction(ir_);
      break;
    case TapState::RunTestIdle:
      if (dev_) dev_->jtag_idle(ir_);
      break;
    default: break;
  }
  const TapState next = tap_next(st_, tms);
  if (next == TapState::TestLogicReset && st_ != TapState::TestLogicReset) {
    ir_ = jtag::IDCODE;
    if (dev_) dev_->jtag_reset();
  }
  st_ = next;
  return tdo;
}

size_t JtagSeq::ir(uint64_t v, unsigned n) {
  clk(true); clk(true); clk(false); clk(false);   // Select-DR, Select-IR, Capture-IR, -> Shift-IR
  const size_t at = size();
  for (unsigned i = 0; i < n; ++i) clk(i + 1 == n, (v >> i) & 1u);
  clk(true); clk(false);                           // Update-IR, Run-Test/Idle
  return at;
}

size_t JtagSeq::dr(uint64_t v, unsigned n) {
  clk(true); clk(false); clk(false);              // Select-DR, Capture-DR, -> Shift-DR
  const size_t at = size();
  for (unsigned i = 0; i < n; ++i) clk(i + 1 == n, (v >> i) & 1u);
  clk(true); clk(false);
  return at;
}

size_t JtagSeq::dr_bytes(const uint8_t* p, size_t n) {
  clk(true); clk(false); clk(false);
  const size_t at = size();
  for (size_t i = 0; i < n * 8; ++i) clk(i + 1 == n * 8, (p[i / 8] >> (i % 8)) & 1u);
  clk(true); clk(false);
  return at;
}

std::vector<uint8_t> JtagSeq::pack(const std::vector<bool>& bits) {
  std::vector<uint8_t> v((bits.size() + 7) / 8, 0);
  for (size_t i = 0; i < bits.size(); ++i)
    if (bits[i]) v[i / 8] = static_cast<uint8_t>(v[i / 8] | 1u << (i % 8));
  return v;
}

uint64_t JtagSeq::take(const std::vector<uint8_t>& tdo, size_t at, unsigned n) {
  uint64_t v = 0;
  for (unsigned i = 0; i < n; ++i)
    if ((tdo[(at + i) / 8] >> ((at + i) % 8)) & 1u) v |= uint64_t(1) << i;
  return v;
}

}  // namespace dt::fpga::cyclone5
