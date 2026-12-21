// SPDX-License-Identifier: Apache-2.0
// F2838x inter-processor communication (IPC) between two cores (plain C++, no SystemC).
//
// One IpcChannel is the hardware between two cores: side 0 is CPU1, side 1 the remote core
// (CPU2, or the CM since plan step M4: the CPU1<->CM channel is a second IpcChannel, seen by
// CPU1 through an Ipc28View at 0x5CE40 and by the CM through IpcCmView at 0x400FD000).
// Per side: 32 flags towards the other side, a command (COM, ADDR, DATA), a reply word.
// Plus the boot registers (BOOTMODE written by CPU1, BOOTSTS written by the remote core),
// the flash pump semaphore (CPU1-CPU2 only) and the 64-bit IPC counter.
//
// Ipc28View is one C28x core's view of the CPU1<->CPU2 block at 0x5CE00 (C2000Ware f2838x
// hw_ipc.h, ipc.c IPC_Instance): both cores use the same word offsets, the meaning of
// ACK/STS/SET/CLR/FLG depends on which core reads:
//   +0x00 ACK   w1: clear remote->local flag      +0x02 STS  r: remote->local flags
//   +0x04 SET   w1: set local->remote flag        +0x06 CLR  w1: clear local->remote flag
//   +0x08 FLG   r: local->remote flags            +0x0C/0x0E COUNTERL/H (L read latches H)
//   +0x10..0x14 CPU1->CPU2 COM/ADDR/DATA (CPU1 writes)   +0x16 CPU2->CPU1 REPLY (CPU2 writes)
//   +0x18..0x1C CPU2->CPU1 COM/ADDR/DATA (CPU2 writes)   +0x1E CPU1->CPU2 REPLY (CPU1 writes)
//   +0x20 CPU2->CPU1 BOOTSTS (CPU2 writes)  +0x22 CPU1->CPU2 BOOTMODE (CPU1 writes)
//   +0x24 PUMPREQUEST (semaphore in 1:0, written only with KEY 0x5A5A in 31:16)
// All registers are 32 bits; a CPU access is two 16-bit accesses (low word first).
// CPU1's view of the CPU1<->CM block (0x5CE40, hw_ipc.h IPC_O_CPU1TOCM*) has the same word
// offsets with CM in place of CPU2 and no PUMPREQUEST.
//
// IpcCmView is the CM's view of the CPU1<->CM block at 0x400FD000 (C2000Ware f2838x
// driverlib_cm hw_ipc.h, byte offsets, 32-bit registers):
//   +0x00 ACK  w1: clear CPU1->CM flag          +0x04 STS  r: CPU1->CM flags
//   +0x08 SET  w1: set CM->CPU1 flag            +0x0C CLR  w1: clear CM->CPU1 flag
//   +0x10 FLG  r: CM->CPU1 flags                +0x18/0x1C COUNTERL/H (L read latches H)
//   +0x20..0x28 CPU1->CM RECVCOM/ADDR/DATA (r)  +0x2C CMTOCPU1IPCREPLY (CM writes)
//   +0x30..0x38 CM->CPU1 SENDCOM/ADDR/DATA (CM writes)  +0x3C CPU1TOCMIPCREPLY (r)
//   +0x40 CMTOCPU1IPCBOOTSTS (CM writes)  +0x44 CPU1TOCMIPCBOOTMODE (r)
//   +0x48 PUMPREQUEST (flash pump semaphore, KEY 0x5A5A in 31:16) [A-CMI3]
#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <string>

#include "dt/soc/c2000/periph.hpp"

namespace dt::soc::f28388d {

class IpcChannel {
 public:
  IpcChannel() { reset(); }
  void reset();                        // device reset (XRS): every register 0

  // ---- flags: flag(s) = flags set by side s towards side 1-s
  uint32_t flags(unsigned side) const { return flg_[side & 1]; }
  void set_flags(unsigned side, uint32_t m);     // side sets its flags (SET)
  void clear_flags(unsigned side, uint32_t m);   // side clears its own flags (CLR)
  void ack_flags(unsigned side, uint32_t m);     // side acknowledges the other side's flags (ACK)
  // to_side[s](n): flag n set by the other side went 0 -> 1, seen by side s (its IPC
  // interrupt source for n < 4 on a C28x core: PIE INT1.13 + n, f2838x hw_ints.h INT_CIPC0..3).
  std::function<void(unsigned n)> to_side[2];
  // Any flag of either side changed (set, clear, ack). The CM uses it for its interrupt lines,
  // which follow the flag level (cm.hpp, [A-CMI1]).
  std::function<void()> on_flags;

  // ---- command and reply (from side s)
  uint32_t com[2] = {}, addr[2] = {}, data[2] = {}, reply[2] = {};
  uint32_t bootmode = 0;     // written by side 0 (CPU1)
  uint32_t bootsts = 0;      // written by side 1
  uint16_t pump = 0;         // flash pump semaphore (bits 1:0)

  // ---- 64-bit free running counter (counts at SYSCLK, [A-IPC4]). A channel with
  // counter_from set shows that channel's counter (one counter in the device, [A-CMI2]).
  uint64_t counter() const { return counter_from ? counter_from->counter() : counter_; }
  const IpcChannel* counter_from = nullptr;
  void advance(uint64_t ps, double hz);

 private:
  uint32_t flg_[2] = {};
  uint64_t counter_ = 0;
  double frac_ = 0.0;
};

// One C28x core's view of a CPU1<->CPU2 IpcChannel (frame 0x5CE00, 0x40 words).
// side 0 = CPU1, side 1 = CPU2. The CPU1 view also lets time pass for the counter.
class Ipc28View : public dt::soc::c2000::Peripheral {
 public:
  Ipc28View(IpcChannel& ch, unsigned side) : ch_(ch), side_(side & 1) {}
  const char* kind() const override { return side_ ? "ipc_cpu2" : "ipc_cpu1"; }
  uint16_t read(uint32_t off, const dt::soc::c2000::BusCtx& c) override;
  void write(uint32_t off, uint16_t v, const dt::soc::c2000::BusCtx& c) override;
  void reset() override { pump_lo_ = 0; latched_ = 0; }
  void advance(uint64_t ps) override { if (counts_time) ch_.advance(ps, clk_hz_); }
  void set_clock_hz(double hz) { clk_hz_ = hz; }
  IpcChannel& channel() { return ch_; }
  unsigned side() const { return side_; }
  bool counts_time = false;   // true on exactly one view per channel (CPU1)
  bool has_pump = true;       // PUMPREQUEST at +0x24 (CPU1<->CPU2 block only; reserved at 0x5CE40)
  // A register this core may not write was written (reported once by the device).
  std::function<void(const std::string& reg)> on_denied_write;

 private:
  uint32_t* data_reg(uint32_t off, unsigned& writer, const char*& name);
  IpcChannel& ch_;
  unsigned side_;
  double clk_hz_ = 10e6;
  uint16_t pump_lo_ = 0;      // low word of PUMPREQUEST, applied with the key in the high word
  uint64_t latched_ = 0;      // counter value latched by reading COUNTERL
};

// The CM's view of the CPU1<->CM IpcChannel (side 1). Byte offsets, 32-bit accesses.
class IpcCmView {
 public:
  explicit IpcCmView(IpcChannel& ch) : ch_(ch) {}
  uint32_t read(uint32_t off, bool debug = false);
  void write(uint32_t off, uint32_t v, bool debug = false);
  void reset() { latched_ = 0; }
  IpcChannel& channel() { return ch_; }
  // Flash pump semaphore shared with the C28x cores (PUMPREQUEST); null: reads 0, writes ignored.
  uint16_t* pump = nullptr;
  std::function<void(const std::string& reg)> on_denied_write;

 private:
  IpcChannel& ch_;
  uint64_t latched_ = 0;
};

}  // namespace dt::soc::f28388d
