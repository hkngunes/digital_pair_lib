#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Builds the hand-encoded CPU1 and CPU2 test firmware for the FPGA -> DSP interrupt line ->
fw_irq_cpu1.inc, fw_irq_cpu2.inc (each core's flash at 0x080000). Encoded with
library/cpu/c28x/tools/asm28.py as fw_emif.py; the set-up is what C2000Ware driverlib does for an
external interrupt: GPIO_setInterruptPin (INPUT4SELECT = pin, CPU1 only), GPIO_setInterruptType
(XINT1CR.POLARITY), GPIO_enableInterrupt, Interrupt_register / _enable (PIE 1.4, IER), EINT; the
ISR reads the FPGA's interrupt status over EMIF1, clears it there and acknowledges PIE group 1.

What it expects: an ip_regbank at EMIF1 CS2 (word 0x100000: ID 0xC5A7, IRQ_STATUS word 3 (write 1
to clear), IRQ_ENABLE word 4, IRQ_SET word 5) whose interrupt output (active high level) is on
GPIO60. Both CPUs take XINT1 from the same pin, each with its own XINT, PIE and ISR. Status bits:
0 = for CPU1 (raised by CPU1's main program), 1 = for CPU2 (cleared by CPU2, which grabs EMIF1 for
it), 2 = an event of the FPGA itself (cleared by CPU1).

CPU1 (results in LS0, 0x8000..): 1 SysCtl_setClock result, 2 FPGA ID, 3 ISR count, 4 last
  IRQ_STATUS seen by the ISR, 5 XINT1CTR read first in the ISR (SYSCLK cycles since the edge),
  6 rounds, 7 events with status bit 2, 8 IRQ_STATUS at the end, 9 ISR count after the first part;
  clocks, SCI-A and EMIF1 as fw_emif.py, wait for the FPGA, "KESME: FPGA hazir";
  10 rounds alone: IRQ_SET = 1, wait for the ISR, the next round at once (the line is low only for
  some 100 ns between two rounds), "KESME: CPU1 ISR calisti";
  boot CPU2, 10 rounds in which both ISRs run, then IRQ_SET = 2 and EMIF1 released: CPU2's ISR
  clears it, "KESME: CPU2 ISR calisti", EMIF1 back, "KESME: bitti", 0x8000 = 0xC0DE, IDLE loop
  (interrupts stay on).
CPU2 (its own LS0): 3 ISR count, 4 last IRQ_STATUS, 5 XINT1CTR; message RAM to CPU1 (0x3B000):
  1 ISR count, 2 how often it cleared bit 1; IPC flag 17 = ready (an IPC flag, as in the C2000Ware
  dual-core examples: the message RAM keeps its contents over a device reset). IDLE loop.
"""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "..", "..", "cpu", "c28x", "tools"))
import asm28 as a  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
SETCLOCK, SETCLOCK_CFG = 0x088000, 0x90870020
LS0, MSG21 = 0x8000, 0x3B000
SCIA = 0x7200
MSEL, ACCPROT0, CS2_CR = 0x5F4C4, 0x5F4C8, 0x47008
MSEL_KEY = 0x93A5CE70
CPU1_NG, CPU1_G, CPU2_G = 0, 1, 2
FPGA, FPGA_ID = 0x100000, 0xC5A7
IRQ_STATUS, IRQ_ENABLE, IRQ_SET = FPGA + 3, FPGA + 4, FPGA + 5
CR = 1 << 30 | 1 << 26 | 3 << 20 | 1 << 17 | 1 << 13 | 5 << 7 | 1 << 4 | 1 << 2 | 1   # fw_emif.py
IRQ_GPIO = 60
INPUT4SELECT, XINT1CR, XINT1CTR = 0x7903, 0x7070, 0x7078
XINT_RISING, XINT_ENABLE = 0x0004, 0x0001
PIECTRL, PIEACK, PIEIER1, VEC_XINT1 = 0x0CE0, 0x0CE1, 0x0CE2, 0x0D46   # INT1.4
ROUNDS = 10


def dp(p, addr):
    p.i("MOVW_DP_IMM", C=addr >> 6)


def wr(p, addr, val):
    dp(p, addr)
    p.i("MOV_LOC_IMM", L=a.direct(addr & 0x3F), C=val & 0xFFFF)


def wr32(p, addr, val):
    dp(p, addr)
    p.i("MOV_LOC_IMM", L=a.direct(addr & 0x3F), C=val & 0xFFFF)
    p.i("MOV_LOC_IMM", L=a.direct((addr & 0x3F) + 1), C=val >> 16)


def load(p, addr):
    dp(p, addr)
    p.i("MOV_AX_LOC", A=0, L=a.direct(addr & 0x3F))


def store(p, addr):
    dp(p, addr)
    p.i("MOV_LOC_AX", A=0, L=a.direct(addr & 0x3F))


def copy(p, src, dst):
    load(p, src)
    store(p, dst)


def inc(p, addr):
    dp(p, addr)
    p.i("INC_LOC", L=a.direct(addr & 0x3F))


def wait_eq(p, addr, val, label):
    dp(p, addr)
    p.label(label)
    p.i("CMP_LOC_IMM", L=a.direct(addr & 0x3F), C=val)
    p.i("SB", K="NEQ", target=label)


def wait_al(p, addr, label):
    """until the word at addr equals AL"""
    dp(p, addr)
    p.label(label)
    p.i("CMP_AX_LOC", A=0, L=a.direct(addr & 0x3F))
    p.i("SB", K="NEQ", target=label)


def grab(p, who, label=None):
    """EMIF1MSEL = key | who; with a label: until the register shows it (the other CPU let go)"""
    if label:
        p.label(label)
    p.i("EALLOW")
    wr32(p, MSEL, MSEL_KEY | who)
    p.i("EDIS")
    if label:
        p.i("CMP_LOC_IMM", L=a.direct(MSEL & 0x3F), C=who)
        p.i("SB", K="NEQ", target=label)


def prologue(p, clear_words):
    p.i("LB", target="main", rel=False)
    p.label("main")
    p.i("EALLOW")
    wr(p, 0x7029, 0x0068)                               # WDCR: WDDIS
    p.i("EDIS")
    p.i("SPM", S=1)
    p.i("MOVL_XAR45_IMM", n=1, C=LS0)
    p.i("MOVB_ACC_IMM", C=0)
    p.i("MOVL_XAR0123_IMM", n=1, C=clear_words // 2 - 1)
    p.label("clr")
    p.i("MOVL_LOC_ACC", L=a.postinc(5))
    p.i("BANZ", n=1, target="clr")


def enable_xint1(p):
    wr(p, XINT1CR, XINT_RISING)                         # GPIO_setInterruptType
    wr(p, XINT1CR, XINT_RISING | XINT_ENABLE)           # GPIO_enableInterrupt
    p.i("EALLOW")
    dp(p, VEC_XINT1)                                    # Interrupt_register(INT_XINT1, isr)
    p.i("MOVL_XAR45_IMM", n=1, target="isr", rel=False)
    p.i("MOVL_LOC_XAR5", L=a.direct(VEC_XINT1 & 0x3F))
    wr(p, PIECTRL, 0x0001)                              # ENPIE
    wr(p, PIEIER1, 0x0008)                              # INTx4
    p.i("EDIS")
    p.i("OR_IER_IMM", C=0x0001)                         # INT1
    p.i("CLRC_MODE", C=a.MODE["INTM"])                  # EINT


def puts(p, label):
    p.i("MOVL_XAR45_IMM", n=0, target=label, rel=False)
    p.i("LCR", target="puts", rel=False)


def write_out(p, name):
    words = p.assemble()
    with open(os.path.join(HERE, name), "w") as f:
        f.write("// Generated by fw_irq.py - do not edit. Load address 0x080000.\n")
        f.write("// isr = 0x%06x, idle = 0x%06x\n" % (p.labels["isr"], p.labels["idle"]))
        for i in range(0, len(words), 8):
            f.write("  " + ", ".join("0x%04x" % w for w in words[i:i + 8]) + ",\n")
    print("%s: %d words, isr 0x%06x" % (name, len(words), p.labels["isr"]))


# ============================================================================ CPU1
p = a.Program(0x080000)
prologue(p, 0x40)
p.i("MOVL_XAR45_IMM", n=0, target="consts", rel=False)
p.i("MOVL_ACC_LOC", L=a.ind(4, 0))                      # SETCLOCK_CFG
p.i("LCR", C=SETCLOCK)
store(p, LS0 + 1)
for off, v in ((0x0, 0x0007), (0x1, 0x0003), (0x2, 0), (0x3, 53), (0x1, 0x0023)):
    wr(p, SCIA + off, v)                                # SCI-A 8N1, 115741 baud
p.i("EALLOW")
wr(p, 0x5D324, 0x0001)                                  # PCLKCR1.EMIF1
p.i("EDIS")
grab(p, CPU1_G)
p.i("EALLOW")
wr32(p, ACCPROT0, 0)
p.i("EDIS")
wr32(p, CS2_CR, CR)
wait_eq(p, FPGA, FPGA_ID, "w_fpga")
copy(p, FPGA, LS0 + 2)
puts(p, "m_ready")
wr(p, IRQ_STATUS, 0xFFFF)
wr(p, IRQ_ENABLE, 0x0007)
# the pin: GPIO60 input, input X-BAR INPUT4 (XINT1) of both CPUs
p.i("EALLOW")
wr(p, 0x7C4B, 0x0000)                                   # GPBDIR 63:48
wr(p, INPUT4SELECT, IRQ_GPIO)                           # GPIO_setInterruptPin(60, GPIO_INT_XINT1)
p.i("EDIS")
enable_xint1(p)
# CPU1 alone, one interrupt after the other
p.label("alone")
inc(p, LS0 + 6)
wr(p, IRQ_SET, 0x0001)
load(p, LS0 + 6)
wait_al(p, LS0 + 3, "w_alone")
p.i("CMP_LOC_IMM", L=a.direct(6), C=ROUNDS)
p.i("SB", K="NEQ", target="alone")
copy(p, LS0 + 3, LS0 + 9)
puts(p, "m_cpu1")
# CPU2 joins
p.i("MOVL_XAR45_IMM", n=0, target="consts", rel=False)
dp(p, 0x5CE00)
p.i("MOVL_ACC_LOC", L=a.ind(4, 2))                      # 0x5A00C803: boot to flash sector 0, 200 MHz
p.i("MOVL_LOC_ACC", L=a.direct(0x22))                   # CPU1TOCPU2IPCBOOTMODE
p.i("MOVB_ACC_IMM", C=1)
p.i("MOVL_LOC_ACC", L=a.direct(0x04))                   # IPC flag 0
p.i("EALLOW")
wr32(p, 0x5D122, 0xA5A50000)                            # CPU2RESCTL: release
p.i("EDIS")
wait_eq(p, 0x5CE03, 1 << (17 - 16), "w_cpu2")             # CPU2TOCPU1IPCSTS: IPC_waitForFlag(IPC_FLAG17)
p.label("both")
inc(p, LS0 + 6)
wr(p, IRQ_SET, 0x0001)
load(p, LS0 + 6)
wait_al(p, LS0 + 3, "w_both1")
load(p, LS0 + 6)
p.i("SUBB_ACC_IMM", C=ROUNDS)                           # CPU2 counts from 0
wait_al(p, MSG21 + 1, "w_both2")
dp(p, LS0)
p.i("CMP_LOC_IMM", L=a.direct(6), C=2 * ROUNDS)
p.i("SB", K="NEQ", target="both")
# an interrupt that CPU2 clears
wr(p, IRQ_SET, 0x0002)
grab(p, CPU1_NG)
wait_eq(p, MSG21 + 2, 1, "w_clear")
puts(p, "m_cpu2")
grab(p, CPU1_G, "w_back")
copy(p, IRQ_STATUS, LS0 + 8)
puts(p, "m_end")
wr(p, LS0, 0xC0DE)
p.label("idle")
p.i("IDLE")
p.i("SB", K="UNC", target="idle")
# ---- XINT1 ISR
p.label("isr")
copy(p, XINT1CTR, LS0 + 5)
copy(p, IRQ_STATUS, LS0 + 4)
p.i("TBIT_LOC_BIT", L=a.direct(4), B=2)
p.i("SB", K="NTC", target="isr_no2")
p.i("INC_LOC", L=a.direct(7))
p.label("isr_no2")
p.i("AND_LOC_IMM", L=a.REG["AL"], C=0xFFFD)             # bit 1 is CPU2's
p.i("SB", K="EQ", target="isr_none")
store(p, IRQ_STATUS)                                    # write 1 to clear
p.label("isr_none")
inc(p, LS0 + 3)
wr(p, PIEACK, 0x0001)
p.i("IRET")
p.label("puts")                                         # XAR4 = string, one character per word
dp(p, SCIA)
p.label("puts_next")
p.i("MOV_AX_LOC", A=0, L=a.postinc(4))
p.i("SB", K="EQ", target="puts_done")
p.label("puts_wait")
p.i("TBIT_LOC_BIT", L=a.direct(0x4), B=7)               # SCICTL2.TXRDY
p.i("SB", K="NTC", target="puts_wait")
p.i("MOV_LOC_AX", A=0, L=a.direct(0x9))
p.i("SB", K="UNC", target="puts_next")
p.label("puts_done")
p.i("LRETR")
if p.pc & 1:
    p.words([0])
p.label("consts")
for v in [SETCLOCK_CFG, 0x5A00C803]:
    p.words([v & 0xFFFF, v >> 16])
for label, text in (("m_ready", "KESME: FPGA hazir"), ("m_cpu1", "KESME: CPU1 ISR calisti"),
                    ("m_cpu2", "KESME: CPU2 ISR calisti"), ("m_end", "KESME: bitti")):
    p.label(label)
    p.string(text + "\r\n")
write_out(p, "fw_irq_cpu1.inc")

# ============================================================================ CPU2
p = a.Program(0x080000)
prologue(p, 0x20)
wr(p, MSG21 + 1, 0)
wr(p, MSG21 + 2, 0)
enable_xint1(p)                                         # the pin and INPUT4SELECT are CPU1's
wr(p, 0x5CE05, 1 << (17 - 16))                          # CPU2TOCPU1IPCSET: IPC_setFlagLtoR(IPC_FLAG17)
p.label("idle")
p.i("IDLE")
p.i("SB", K="UNC", target="idle")
p.label("isr")
copy(p, XINT1CTR, LS0 + 5)
copy(p, IRQ_STATUS, LS0 + 4)                            # reading EMIF1 needs no ownership
p.i("TBIT_LOC_BIT", L=a.direct(4), B=1)
p.i("SB", K="NTC", target="isr_no1")
grab(p, CPU2_G, "w_emif")
wr(p, IRQ_STATUS, 0x0002)
grab(p, CPU1_NG)
inc(p, MSG21 + 2)
p.label("isr_no1")
inc(p, LS0 + 3)
copy(p, LS0 + 3, MSG21 + 1)
wr(p, PIEACK, 0x0001)
p.i("IRET")
write_out(p, "fw_irq_cpu2.inc")
