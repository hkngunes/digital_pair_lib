// SPDX-License-Identifier: Apache-2.0
// TM4C123GH6PM System Control (SYSCTL) register map and field constants.
//
// Window: 0x400FE000 .. 0x400FEFFF (4 KB). Offsets below are relative to it.
// Sources (see VERI_SAYFASI_NOTLARI.md for details and the A-n assumptions):
//   [SVD]  TI CMSIS SVD "TM4C123GH6PM.svd" (register list, offsets, bit fields)
//   [TW]   TivaWare 2.1.0.12573 inc/hw_sysctl.h and driverlib/sysctl.c
//   [DS]   TM4C123GH6PM data sheet (SPMS376E), section 5 "System Control"
#pragma once

#include <cstdint>

namespace dt::soc::tm4c123::sysctl {

// ---- Register offsets [SVD] -----------------------------------------------------
namespace reg {
constexpr uint32_t DID0 = 0x000, DID1 = 0x004;
constexpr uint32_t DC0 = 0x008, DC1 = 0x010, DC2 = 0x014, DC3 = 0x018, DC4 = 0x01C,
                   DC5 = 0x020, DC6 = 0x024, DC7 = 0x028, DC8 = 0x02C;
constexpr uint32_t PBORCTL = 0x030;
constexpr uint32_t SRCR0 = 0x040, SRCR1 = 0x044, SRCR2 = 0x048;
constexpr uint32_t RIS = 0x050, IMC = 0x054, MISC = 0x058, RESC = 0x05C;
constexpr uint32_t RCC = 0x060, GPIOHBCTL = 0x06C, RCC2 = 0x070, MOSCCTL = 0x07C;
constexpr uint32_t RCGC0 = 0x100, RCGC1 = 0x104, RCGC2 = 0x108;
constexpr uint32_t SCGC0 = 0x110, SCGC1 = 0x114, SCGC2 = 0x118;
constexpr uint32_t DCGC0 = 0x120, DCGC1 = 0x124, DCGC2 = 0x128;
constexpr uint32_t DSLPCLKCFG = 0x144, SYSPROP = 0x14C, PIOSCCAL = 0x150, PIOSCSTAT = 0x154;
constexpr uint32_t PLLFREQ0 = 0x160, PLLFREQ1 = 0x164, PLLSTAT = 0x168;
constexpr uint32_t SLPPWRCFG = 0x188, DSLPPWRCFG = 0x18C, DC9 = 0x190, NVMSTAT = 0x1A0;  // [TW]
constexpr uint32_t LDOSPCTL = 0x1B4, LDODPCTL = 0x1BC;                                  // [TW]
// Per-peripheral register blocks: base + class offset (see kClasses).
constexpr uint32_t PP_BASE = 0x300, SR_BASE = 0x500, RCGC_BASE = 0x600,
                   SCGC_BASE = 0x700, DCGC_BASE = 0x800, PR_BASE = 0xA00;
constexpr uint32_t WINDOW_SIZE = 0x1000;
}  // namespace reg

// ---- Field constants [SVD]/[TW] -------------------------------------------------
namespace bits {
// RCC
constexpr uint32_t RCC_MOSCDIS = 1u << 0;
constexpr uint32_t RCC_OSCSRC_S = 4, RCC_OSCSRC_M = 0x3u << 4;
constexpr uint32_t RCC_XTAL_S = 6, RCC_XTAL_M = 0x1Fu << 6;
constexpr uint32_t RCC_BYPASS = 1u << 11;
constexpr uint32_t RCC_PWRDN = 1u << 13;
constexpr uint32_t RCC_PWMDIV_S = 17, RCC_PWMDIV_M = 0x7u << 17;
constexpr uint32_t RCC_USEPWMDIV = 1u << 20;
constexpr uint32_t RCC_USESYSDIV = 1u << 22;
constexpr uint32_t RCC_SYSDIV_S = 23, RCC_SYSDIV_M = 0xFu << 23;
constexpr uint32_t RCC_ACG = 1u << 27;
constexpr uint32_t RCC_WMASK = RCC_MOSCDIS | RCC_OSCSRC_M | RCC_XTAL_M | RCC_BYPASS | RCC_PWRDN |
                               RCC_PWMDIV_M | RCC_USEPWMDIV | RCC_USESYSDIV | RCC_SYSDIV_M | RCC_ACG;
// RCC2
constexpr uint32_t RCC2_OSCSRC2_S = 4, RCC2_OSCSRC2_M = 0x7u << 4;
constexpr uint32_t RCC2_BYPASS2 = 1u << 11;
constexpr uint32_t RCC2_PWRDN2 = 1u << 13;
constexpr uint32_t RCC2_USBPWRDN = 1u << 14;
constexpr uint32_t RCC2_SYSDIV2LSB = 1u << 22;
constexpr uint32_t RCC2_SYSDIV2_S = 23, RCC2_SYSDIV2_M = 0x3Fu << 23;
constexpr uint32_t RCC2_DIV400 = 1u << 30;
constexpr uint32_t RCC2_USERCC2 = 1u << 31;
constexpr uint32_t RCC2_WMASK = RCC2_OSCSRC2_M | RCC2_BYPASS2 | RCC2_PWRDN2 | RCC2_USBPWRDN |
                                RCC2_SYSDIV2LSB | RCC2_SYSDIV2_M | RCC2_DIV400 | RCC2_USERCC2;
// Oscillator source codes (RCC.OSCSRC uses 0..3, RCC2.OSCSRC2 adds 7)
constexpr uint32_t OSC_MOSC = 0, OSC_PIOSC = 1, OSC_PIOSC_DIV4 = 2, OSC_LFIOSC = 3, OSC_32K = 7;
// RIS / IMC / MISC
constexpr uint32_t INT_MOF = 1u << 3, INT_PLLL = 1u << 6, INT_USBPLLL = 1u << 7,
                   INT_MOSCPUP = 1u << 8, INT_VDDA = 1u << 10;
constexpr uint32_t INT_MASK = INT_MOF | INT_PLLL | INT_USBPLLL | INT_MOSCPUP | INT_VDDA;
// RESC
constexpr uint32_t RESC_EXT = 1u << 0, RESC_POR = 1u << 1, RESC_BOR = 1u << 2, RESC_WDT0 = 1u << 3,
                   RESC_SW = 1u << 4, RESC_WDT1 = 1u << 5, RESC_MOSCFAIL = 1u << 16;
constexpr uint32_t RESC_MASK = 0x3Fu | RESC_MOSCFAIL;
// MOSCCTL
constexpr uint32_t MOSCCTL_CVAL = 1u << 0, MOSCCTL_MOSCIM = 1u << 1, MOSCCTL_NOXTAL = 1u << 2;
// PLLFREQ
constexpr uint32_t PLLFREQ0_MFRAC_S = 10, PLLFREQ1_Q_S = 8;
constexpr uint32_t PLLSTAT_LOCK = 1u << 0;
// DSLPCLKCFG
constexpr uint32_t DSLP_O_S = 4, DSLP_O_M = 0x7u << 4, DSLP_D_S = 23, DSLP_D_M = 0x3Fu << 23;
constexpr uint32_t DSLP_PIOSCPD = 1u << 0;  // [TW] SYSCTL_DSLPCLKCFG_PIOSCPD (not in [SVD])
// PIOSCCAL / PIOSCSTAT
constexpr uint32_t PIOSCCAL_UT_M = 0x7Fu, PIOSCCAL_UPDATE = 1u << 8, PIOSCCAL_CAL = 1u << 9,
                   PIOSCCAL_UTEN = 1u << 31;
constexpr uint32_t PIOSCSTAT_CR_S = 8, PIOSCSTAT_DT_S = 16;
}  // namespace bits

// ---- Peripheral classes of the PP/SR/RCGC/SCGC/DCGC/PR blocks [SVD] ---------------
// count = number of instances on TM4C123GH6PM (feature list of the data sheet).
enum class Periph : uint8_t {
  WD, TIMER, GPIO, DMA, HIB, UART, SSI, I2C, USB, CAN, ADC, ACMP, PWM, QEI, EEPROM, WTIMER, COUNT
};
constexpr unsigned kNumClasses = static_cast<unsigned>(Periph::COUNT);
constexpr unsigned kMaxInstances = 8;

struct PeriphClass {
  const char* name;     // lower case, used in port and event names
  uint32_t offset;      // offset inside each block (e.g. RCGC_BASE + offset)
  unsigned count;       // instances present on TM4C123GH6PM
  const char* instance_names[kMaxInstances];
};

constexpr PeriphClass kClasses[kNumClasses] = {
    {"wd", 0x00, 2, {"wdt0", "wdt1"}},
    {"timer", 0x04, 6, {"timer0", "timer1", "timer2", "timer3", "timer4", "timer5"}},
    {"gpio", 0x08, 6, {"gpioa", "gpiob", "gpioc", "gpiod", "gpioe", "gpiof"}},
    {"dma", 0x0C, 1, {"udma"}},
    {"hib", 0x14, 1, {"hib"}},
    {"uart", 0x18, 8, {"uart0", "uart1", "uart2", "uart3", "uart4", "uart5", "uart6", "uart7"}},
    {"ssi", 0x1C, 4, {"ssi0", "ssi1", "ssi2", "ssi3"}},
    {"i2c", 0x20, 4, {"i2c0", "i2c1", "i2c2", "i2c3"}},
    {"usb", 0x28, 1, {"usb0"}},
    {"can", 0x34, 2, {"can0", "can1"}},
    {"adc", 0x38, 2, {"adc0", "adc1"}},
    {"acmp", 0x3C, 1, {"acmp0"}},
    {"pwm", 0x40, 2, {"pwm0", "pwm1"}},
    {"qei", 0x44, 2, {"qei0", "qei1"}},
    {"eeprom", 0x58, 1, {"eeprom0"}},
    {"wtimer", 0x5C, 6, {"wtimer0", "wtimer1", "wtimer2", "wtimer3", "wtimer4", "wtimer5"}},
};

inline constexpr const PeriphClass& cls(Periph p) { return kClasses[static_cast<unsigned>(p)]; }

// ---- Legacy gating/reset registers (RCGCn, SCGCn, DCGCn, SRCRn) [SVD] -----------
// Each legacy bit is a view of one bit of the per-peripheral registers (A-4).
struct LegacyBit {
  uint8_t bit;
  Periph p;
  uint8_t inst;
};
constexpr LegacyBit kLegacy0[] = {{3, Periph::WD, 0},   {6, Periph::HIB, 0},  {16, Periph::ADC, 0},
                                  {17, Periph::ADC, 1}, {20, Periph::PWM, 0}, {24, Periph::CAN, 0},
                                  {25, Periph::CAN, 1}, {28, Periph::WD, 1}};
constexpr LegacyBit kLegacy1[] = {
    {0, Periph::UART, 0},   {1, Periph::UART, 1},   {2, Periph::UART, 2},   {4, Periph::SSI, 0},
    {5, Periph::SSI, 1},    {8, Periph::QEI, 0},    {9, Periph::QEI, 1},    {12, Periph::I2C, 0},
    {14, Periph::I2C, 1},   {16, Periph::TIMER, 0}, {17, Periph::TIMER, 1}, {18, Periph::TIMER, 2},
    {19, Periph::TIMER, 3}, {24, Periph::ACMP, 0}};
constexpr LegacyBit kLegacy2[] = {{0, Periph::GPIO, 0}, {1, Periph::GPIO, 1}, {2, Periph::GPIO, 2},
                                  {3, Periph::GPIO, 3}, {4, Periph::GPIO, 4}, {5, Periph::GPIO, 5},
                                  {13, Periph::DMA, 0}, {16, Periph::USB, 0}};
// Legacy bits that have no per-peripheral counterpart; kept as plain storage (A-4).
constexpr uint32_t kLegacyExtraRcgc0 = 0x00000F00u;  // ADC0SPD[9:8], ADC1SPD[11:10]
constexpr uint32_t kLegacyExtra1 = 1u << 25;         // COMP1 (only one ACMP module, A-4)

// ---- RCC.XTAL code -> crystal frequency in Hz [TW] g_pui32Xtals -------------------
// Codes 0x00..0x05 are listed by TivaWare for older parts; TM4C123 supports
// 0x06 (4 MHz) .. 0x1A (25 MHz) for the PLL (A-6).
constexpr uint32_t kXtalHz[27] = {
    1000000,  1843200,  2000000,  2457600,  3579545,  3686400,  4000000,
    4096000,  4915200,  5000000,  5120000,  6000000,  6144000,  7372800,
    8000000,  8192000,  10000000, 12000000, 12288000, 13560000, 14318180,
    16000000, 16384000, 18000000, 20000000, 24000000, 25000000};
constexpr uint32_t kXtalMinPll = 0x06, kXtalMaxPll = 0x1A;
constexpr uint32_t kXtal16MHz = 0x15;

}  // namespace dt::soc::tm4c123::sysctl
