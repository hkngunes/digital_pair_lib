// SPDX-License-Identifier: Apache-2.0
// TM4C123GH6PM PWM module register map (PWM0, PWM1).
//
// Sources (see VERI_SAYFASI_NOTLARI.md):
//  - TivaWare tm4c123gh6pm.h: addresses, bit fields, interrupt vectors (IRQ = vector - 16).
//  - TivaWare hw_pwm.h / driverlib pwm.c: generator usage (LOAD/CMP/GEN semantics).
//  - Behaviour not given by those headers is tagged [P-n] (assumption).
#pragma once

#include <cstdint>

namespace dt::soc::tm4c123::pwm {

constexpr uint32_t kWindowSize = 0x1000;
constexpr unsigned kGenerators = 4;
constexpr unsigned kOutputs = 8;
constexpr unsigned kFaultInputs = 2;     // MnFAULT0 (pin) and MnFAULT1 (no pin on TM4C123GH6PM)
constexpr unsigned kDigitalComparators = 8;

struct Instance { uint32_t base; unsigned irq_gen[kGenerators]; unsigned irq_fault; unsigned sysctl_bit; };
constexpr Instance kInstances[2] = {
    {0x40028000u, {10, 11, 12, 45}, 9, 0},
    {0x40029000u, {134, 135, 136, 137}, 138, 1},
};

// ---- Module (global) registers --------------------------------------------------
constexpr uint32_t CTL = 0x000;       // GLOBALSYNC3:0
constexpr uint32_t SYNC = 0x004;      // SYNC3:0 (reset counters, self clearing)
constexpr uint32_t ENABLE = 0x008;    // PWMnEN 7:0
constexpr uint32_t INVERT = 0x00C;    // PWMnINV 7:0
constexpr uint32_t FAULT = 0x010;     // FAULTn 7:0 (drive FAULTVAL during fault)
constexpr uint32_t INTEN = 0x014;     // INTFAULT 19:16, INTPWM 3:0
constexpr uint32_t RIS = 0x018;
constexpr uint32_t ISC = 0x01C;
constexpr uint32_t STATUS = 0x020;    // FAULTn per generator [P-9]
constexpr uint32_t FAULTVAL = 0x024;
constexpr uint32_t ENUPD = 0x028;     // 2 bits per output: 0 immediate, 2 local, 3 global
constexpr uint32_t PP = 0xFC0;

constexpr uint32_t INT_PWM_M = 0xFu;
constexpr uint32_t INT_FAULT_S = 16, INT_FAULT_M = 0xFu << 16;

// ---- Generator registers: base 0x040 + n * 0x40 ---------------------------------------
constexpr uint32_t GEN_BASE = 0x040, GEN_STRIDE = 0x40;
constexpr uint32_t X_CTL = 0x00, X_INTEN = 0x04, X_RIS = 0x08, X_ISC = 0x0C, X_LOAD = 0x10, X_COUNT = 0x14,
                   X_CMPA = 0x18, X_CMPB = 0x1C, X_GENA = 0x20, X_GENB = 0x24, X_DBCTL = 0x28,
                   X_DBRISE = 0x2C, X_DBFALL = 0x30, X_FLTSRC0 = 0x34, X_FLTSRC1 = 0x38, X_MINFLTPER = 0x3C;
// Extended fault registers: base 0x800 + n * 0x80
constexpr uint32_t EXT_BASE = 0x800, EXT_STRIDE = 0x80;
constexpr uint32_t X_FLTSEN = 0x00, X_FLTSTAT0 = 0x04, X_FLTSTAT1 = 0x08;

// PWMnCTL
constexpr uint32_t XCTL_ENABLE = 1u << 0, XCTL_MODE = 1u << 1, XCTL_DEBUG = 1u << 2, XCTL_LOADUPD = 1u << 3,
                   XCTL_CMPAUPD = 1u << 4, XCTL_CMPBUPD = 1u << 5;
constexpr uint32_t XCTL_GENAUPD_S = 6, XCTL_GENBUPD_S = 8, XCTL_DBCTLUPD_S = 10, XCTL_DBRISEUPD_S = 12,
                   XCTL_DBFALLUPD_S = 14;
constexpr uint32_t XCTL_FLTSRC = 1u << 16, XCTL_MINFLTPER = 1u << 17, XCTL_LATCH = 1u << 18;
constexpr uint32_t XCTL_MASK = 0x0007FFFFu;

// Counter events (PWMnRIS / INTEN low bits; trigger enables are the same bits << 8)
constexpr uint32_t EV_ZERO = 1u << 0, EV_LOAD = 1u << 1, EV_CMPAU = 1u << 2, EV_CMPAD = 1u << 3,
                   EV_CMPBU = 1u << 4, EV_CMPBD = 1u << 5;
constexpr uint32_t EV_MASK = 0x3Fu;
constexpr uint32_t XINTEN_TR_S = 8;
constexpr uint32_t XINTEN_MASK = 0x3F3Fu;

// PWMnGENA/B action fields (2 bits each): 0 none, 1 invert, 2 drive low, 3 drive high
constexpr uint32_t ACT_ZERO_S = 0, ACT_LOAD_S = 2, ACT_CMPAU_S = 4, ACT_CMPAD_S = 6, ACT_CMPBU_S = 8,
                   ACT_CMPBD_S = 10;
constexpr uint32_t GEN_MASK = 0xFFFu;
constexpr uint32_t DB_DELAY_MASK = 0xFFFu;

// Update modes (2-bit fields)
constexpr uint32_t UPD_IMMEDIATE = 0, UPD_LOCAL = 2, UPD_GLOBAL = 3;

// PWMPP reset value [P-10]: GCNT=4, FCNT=1, ESYNC, EFAULT, no one-shot.
constexpr uint32_t RESET_PP = 0x00000314u;

}  // namespace dt::soc::tm4c123::pwm
