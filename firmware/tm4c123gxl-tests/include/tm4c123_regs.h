/*
 * TM4C123GH6PM register addresses used by the test firmware.
 * Written from scratch (no TivaWare). Sources: TM4C123GH6PM SVD / datasheet
 * register maps as recorded in library/soc/tm4c123/(unit)/VERI_SAYFASI_NOTLARI.md,
 * ARMv7-M ARM for the core registers.
 */
#ifndef TM4C123_REGS_H
#define TM4C123_REGS_H
#include <stdint.h>

#define R32(a) (*(volatile uint32_t *)(uintptr_t)(a))
#define R16(a) (*(volatile uint16_t *)(uintptr_t)(a))
#define R8(a)  (*(volatile uint8_t  *)(uintptr_t)(a))

/* ---------------- Cortex-M4 system ---------------- */
#define ICTR        0xE000E004u
#define ACTLR       0xE000E008u
#define STK_CTRL    0xE000E010u
#define STK_LOAD    0xE000E014u
#define STK_VAL     0xE000E018u
#define STK_CALIB   0xE000E01Cu
#define NVIC_ISER(n) (0xE000E100u + 4u * (n))
#define NVIC_ICER(n) (0xE000E180u + 4u * (n))
#define NVIC_ISPR(n) (0xE000E200u + 4u * (n))
#define NVIC_ICPR(n) (0xE000E280u + 4u * (n))
#define NVIC_IABR(n) (0xE000E300u + 4u * (n))
#define NVIC_IPR8(n) (0xE000E400u + (n))
#define NVIC_STIR   0xE000EF00u
#define SCB_CPUID   0xE000ED00u
#define SCB_ICSR    0xE000ED04u
#define SCB_VTOR    0xE000ED08u
#define SCB_AIRCR   0xE000ED0Cu
#define SCB_SCR     0xE000ED10u
#define SCB_CCR     0xE000ED14u
#define SCB_SHPR2   0xE000ED1Cu
#define SCB_SHPR3   0xE000ED20u
#define SCB_SHCSR   0xE000ED24u
#define SCB_CFSR    0xE000ED28u
#define SCB_HFSR    0xE000ED2Cu
#define SCB_MMFAR   0xE000ED34u
#define SCB_BFAR    0xE000ED38u
#define SCB_ID_PFR0 0xE000ED40u
#define SCB_ID_ISAR0 0xE000ED60u
#define SCB_CPACR   0xE000ED88u
#define MPU_TYPE    0xE000ED90u
#define DEMCR       0xE000EDFCu
#define FPCCR       0xE000EF34u
#define FPDSCR      0xE000EF3Cu
#define MVFR0       0xE000EF40u
#define MVFR1       0xE000EF44u
#define DWT_CTRL    0xE0001000u
#define DWT_CYCCNT  0xE0001004u

/* ---------------- System control ---------------- */
#define SYSCTL      0x400FE000u
#define SC(off)     R32(SYSCTL + (off))
#define SC_DID0     0x000
#define SC_DID1     0x004
#define SC_DC0      0x008
#define SC_DC1      0x010
#define SC_DC2      0x014
#define SC_DC3      0x018
#define SC_DC4      0x01C
#define SC_RIS      0x050
#define SC_MISC     0x058
#define SC_RESC     0x05C
#define SC_RCC      0x060
#define SC_GPIOHBCTL 0x06C
#define SC_RCC2     0x070
#define SC_MOSCCTL  0x07C
#define SC_DSLPCLKCFG 0x144
#define SC_SYSPROP  0x14C
#define SC_PLLFREQ0 0x160
#define SC_PLLFREQ1 0x164
#define SC_PLLSTAT  0x168
#define SC_BOOTCFG  0x1D0
#define SC_USER_REG0 0x1E0
/* peripheral present / clock gating / ready: base + index */
#define SC_PP(i)    (0x300 + 4 * (i))
#define SC_RCGC(i)  (0x600 + 4 * (i))
#define SC_PR(i)    (0xA00 + 4 * (i))
enum { P_WD = 0, P_TIMER = 1, P_GPIO = 2, P_DMA = 3, P_HIB = 5, P_UART = 6,
       P_SSI = 7, P_I2C = 8, P_USB = 10, P_CAN = 13, P_ADC = 14, P_ACMP = 15,
       P_PWM = 16, P_QEI = 17, P_EEPROM = 22, P_WTIMER = 23 };

/* ---------------- Flash / EEPROM ---------------- */
#define FLASHC      0x400FD000u
#define FL(off)     R32(FLASHC + (off))
#define FL_FMA      0x000
#define FL_FMD      0x004
#define FL_FMC      0x008
#define FL_FCRIS    0x00C
#define FL_FCMISC   0x014
#define FL_FMC2     0x020
#define FL_FWB(n)   (0x100 + 4 * (n))
#define FL_FSIZE    0xFC0
#define FL_SSIZE    0xFC4
#define EEPROM      0x400AF000u
#define EE(off)     R32(EEPROM + (off))
#define EE_SIZE     0x000
#define EE_BLOCK    0x004
#define EE_OFFSET   0x008
#define EE_RDWR     0x010
#define EE_RDWRINC  0x014
#define EE_DONE     0x018
#define EE_SUPP     0x01C
#define EE_PP       0xFC0

/* ---------------- GPIO (APB apertures) ---------------- */
#define GPIOA 0x40004000u
#define GPIOB 0x40005000u
#define GPIOC 0x40006000u
#define GPIOD 0x40007000u
#define GPIOE 0x40024000u
#define GPIOF 0x40025000u
#define GP(b, off) R32((b) + (off))
#define GP_DATA_ALL 0x3FC
#define GP_DIR   0x400
#define GP_IS    0x404
#define GP_IBE   0x408
#define GP_IEV   0x40C
#define GP_IM    0x410
#define GP_RIS   0x414
#define GP_MIS   0x418
#define GP_ICR   0x41C
#define GP_AFSEL 0x420
#define GP_DR2R  0x500
#define GP_DR4R  0x504
#define GP_DR8R  0x508
#define GP_ODR   0x50C
#define GP_PUR   0x510
#define GP_PDR   0x514
#define GP_SLR   0x518
#define GP_DEN   0x51C
#define GP_LOCK  0x520
#define GP_CR    0x524
#define GP_AMSEL 0x528
#define GP_PCTL  0x52C
#define GPIO_LOCK_KEY 0x4C4F434Bu
/* masked data access: only the bits in mask are read/written */
#define GP_DATA(b, mask) R32((b) + ((uint32_t)(mask) << 2))

/* ---------------- UART ---------------- */
#define UART0 0x4000C000u
#define UART1 0x4000D000u
#define UA(b, off) R32((b) + (off))
#define UA_DR   0x000
#define UA_RSR  0x004
#define UA_FR   0x018
#define UA_IBRD 0x024
#define UA_FBRD 0x028
#define UA_LCRH 0x02C
#define UA_CTL  0x030
#define UA_IFLS 0x034
#define UA_IM   0x038
#define UA_RIS  0x03C
#define UA_MIS  0x040
#define UA_ICR  0x044
#define UA_PP   0xFC0
#define UA_CC   0xFC8
#define UA_FR_TXFE 0x80
#define UA_FR_RXFF 0x40
#define UA_FR_TXFF 0x20
#define UA_FR_RXFE 0x10
#define UA_FR_BUSY 0x08

/* ---------------- Timers / watchdog ---------------- */
#define TIMER0  0x40030000u
#define TIMER1  0x40031000u
#define WTIMER0 0x40036000u
#define TM(b, off) R32((b) + (off))
#define TM_CFG   0x000
#define TM_TAMR  0x004
#define TM_TBMR  0x008
#define TM_CTL   0x00C
#define TM_IMR   0x018
#define TM_RIS   0x01C
#define TM_MIS   0x020
#define TM_ICR   0x024
#define TM_TAILR 0x028
#define TM_TBILR 0x02C
#define TM_TAPR  0x038
#define TM_TAR   0x048
#define TM_TBR   0x04C
#define TM_TAV   0x050
#define TM_TBV   0x054
#define TM_PP    0xFC0
#define WDT0 0x40000000u
#define WDT1 0x40001000u
#define WD(b, off) R32((b) + (off))
#define WD_LOAD  0x000
#define WD_VALUE 0x004
#define WD_CTL   0x008
#define WD_ICR   0x00C
#define WD_RIS   0x010
#define WD_MIS   0x014
#define WD_LOCK  0xC00
#define WD_UNLOCK_KEY 0x1ACCE551u

/* ---------------- ADC ---------------- */
#define ADC0 0x40038000u
#define AD(off) R32(ADC0 + (off))
#define AD_ACTSS 0x000
#define AD_RIS   0x004
#define AD_IM    0x008
#define AD_ISC   0x00C
#define AD_EMUX  0x014
#define AD_PSSI  0x028
#define AD_SAC   0x030
#define AD_SSMUX(n)  (0x040 + 0x20 * (n))
#define AD_SSCTL(n)  (0x044 + 0x20 * (n))
#define AD_SSFIFO(n) (0x048 + 0x20 * (n))
#define AD_SSFSTAT(n) (0x04C + 0x20 * (n))
#define AD_PP    0xFC0
#define AD_PC    0xFC4
#define AD_CC    0xFC8

/* ---------------- SSI / I2C ---------------- */
#define SSI0 0x40008000u
#define SSI1 0x40009000u
#define SS(b, off) R32((b) + (off))
#define SS_CR0  0x000
#define SS_CR1  0x004
#define SS_DR   0x008
#define SS_SR   0x00C
#define SS_CPSR 0x010
#define SS_RIS  0x018
#define SS_ICR  0x020
#define SS_CC   0xFC8
#define I2C0 0x40020000u
#define IC(off) R32(I2C0 + (off))
#define IC_MSA  0x000
#define IC_MCS  0x004
#define IC_MDR  0x008
#define IC_MTPR 0x00C
#define IC_MCR  0x020
#define IC_SOAR 0x800
#define IC_SCSR 0x804
#define IC_SDR  0x808
#define IC_PP   0xFC0

/* ---------------- PWM / QEI ---------------- */
#define PWM1 0x40029000u
#define PW(off) R32(PWM1 + (off))
#define PW_CTL    0x000
#define PW_ENABLE 0x008
#define PW_INTEN  0x014
#define PW_RIS    0x018
#define PW_ISC    0x01C
#define PW_GEN(g, off) (0x040 + 0x40 * (g) + (off))
#define PG_CTL   0x00
#define PG_INTEN 0x04
#define PG_RIS   0x08
#define PG_ISC   0x0C
#define PG_LOAD  0x10
#define PG_COUNT 0x14
#define PG_CMPA  0x18
#define PG_CMPB  0x1C
#define PG_GENA  0x20
#define PG_GENB  0x24
#define PW_PP    0xFC0
#define QEI0 0x4002C000u
#define QEI1 0x4002D000u
#define QE(b, off) R32((b) + (off))
#define QE_CTL    0x000
#define QE_STAT   0x004
#define QE_POS    0x008
#define QE_MAXPOS 0x00C
#define QE_LOAD   0x010
#define QE_TIME   0x014
#define QE_COUNT  0x018
#define QE_SPEED  0x01C
#define QE_RIS    0x024

/* ---------------- Optional units ---------------- */
#define CAN0 0x40040000u
#define CA(off) R32(CAN0 + (off))
#define UDMA 0x400FF000u
#define DM(off) R32(UDMA + (off))
#define HIB  0x400FC000u
#define HB(off) R32(HIB + (off))
#define USB0 0x40050000u

/* ---------------- IRQ numbers (NVIC inputs) ---------------- */
enum {
  IRQ_UART0 = 5, IRQ_UART1 = 6, IRQ_WDT = 18, IRQ_TIMER0A = 19, IRQ_TIMER1A = 21,
  IRQ_COMP0 = 25, IRQ_COMP1 = 26, IRQ_TIMER2A = 23, IRQ_GPIOF = 30,
  IRQ_WTIMER0A = 94, IRQ_PWM1_GEN2 = 136
};

static inline void nvic_enable(unsigned irq)  { R32(NVIC_ISER(irq >> 5)) = 1u << (irq & 31); }
static inline void nvic_disable(unsigned irq) { R32(NVIC_ICER(irq >> 5)) = 1u << (irq & 31); }
static inline void nvic_clear_pending(unsigned irq) { R32(NVIC_ICPR(irq >> 5)) = 1u << (irq & 31); }
static inline void nvic_prio(unsigned irq, uint8_t p) { R8(NVIC_IPR8(irq)) = p; }

#endif
