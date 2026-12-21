#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Builds the hand-encoded CPU1 test firmware (flash 0x080000) -> fw_cpu1.inc.

cl2000 is not available here, so the program is encoded with library/cpu/c28x/tools/asm28.py.
It does what a small C2000Ware example does on the board, plus a RAM check:
  codestart (0x080000): LB main
  main: watchdog off (WDCR = 0x0068), C environment (SPM 0, SETFLG RNDF32=1),
        RAM check: write the first and last word of every CPU1 RAM block (M0/M1, CLA message
        RAMs, LS0-7, D0/D1, GS0-15, CPU1->CM and CPU1->CPU2 message RAMs) with a pattern made
        from the address, read them all back, count mismatches at 0x008001,
        SysCtl_setClock(DEVICE_SETCLOCK_CFG) - TI's own machine code (ti_driverlib_code.inc,
        linked at 0x088000): 25 MHz XTAL single-ended, IMULT 32, REFDIV 2, ODIV 2, SYSDIV 1,
        PLL on, DCC1 check -> SYSCLK 200 MHz; result (bool) at 0x008002,
        SysCtl_getClock(25 MHz) -> 0x008004 (32 bit),
        SCI-A 8N1 at LSPCLK 50 MHz, BRR 53 (115741 baud): prints the message,
        PIE INT1.7 -> isr, CPU timer 0 period 200000 SYSCLK = 1 ms, ENPIE, IER, EINT, IDLE loop.
  isr:  tick counter at 0x008000 += 1, GPIO31 toggles, PIEACK group 1, IRET.
"""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "..", "..", "cpu", "c28x", "tools"))
import asm28 as a  # noqa: E402

SETCLOCK = 0x088000          # SysCtl_setClock in ti_driverlib_code.inc (extract_ti_code.py BASE)
GETCLOCK = 0x088114          # SysCtl_getClock
SETCLOCK_CFG = 0x90870020    # XTAL_SE | IMULT(32) | REFDIV(2) | ODIV(2) | SYSDIV(1) | PLL_ENABLE | DCC_BASE_1

# first and last word of every RAM block CPU1 can write
RAM = [0x0000, 0x03FF, 0x0400, 0x07FF, 0x1480, 0x157F, 0x1680, 0x177F]
RAM += [0x8000 + 0x800 * k for k in range(8)] + [0xBFFF]
RAM += [0xC000, 0xC800, 0xCFFF]
RAM += [0xD000 + 0x1000 * k for k in range(16)] + [0x1CFFF]
RAM += [0x39000, 0x397FF, 0x3A000, 0x3A7FF]

p = a.Program(0x080000)
p.i("LB", target="main", rel=False)
p.label("main")
p.i("EALLOW")
p.i("MOVW_DP_IMM", C=0x7000 >> 6)                 # WD frame
p.i("MOV_LOC_IMM", L=a.direct(0x29), C=0x0068)    # WDCR: WDDIS | WDCHK=101
p.i("EDIS")
p.i("SPM", S=1)                                   # SPM 0 (C environment, as c_int00)
p.i("F_SETFLG", C=(0x10 << 16) | 0x200)           # SETFLG RNDF32=1
# ---- RAM check
def ram_pass(check):
    p.i("MOVL_XAR45_IMM", n=0, target="ramtab", rel=False)        # XAR4 = &ramtab
    p.i("MOVL_XAR0123_IMM", n=1, C=len(RAM) - 1)                   # AR1 = count - 1
    lp = "rchk" if check else "rwr"
    p.label(lp)
    p.i("MOVL_XAR5_LOC", L=a.postinc(4))                           # XAR5 = *XAR4++ (address)
    p.i("MOVL_ACC_LOC", L=0xA5)                                    # ACC = XAR5
    p.i("XOR_AX_LOC", A=0, L=a.REG["AH"])                          # AL = low ^ high
    if check:
        p.i("CMP_AX_LOC", A=0, L=a.ind(5))
        p.i("SB", K="EQ", target=lp + "_ok")
        p.i("INC_LOC", L=a.direct(1))                              # errors (DP = 0x8000)
        p.label(lp + "_ok")
    else:
        p.i("MOV_LOC_AX", A=0, L=a.ind(5))                         # *XAR5 = AL
    p.i("BANZ", n=1, target=lp)
ram_pass(False)
p.i("MOVW_DP_IMM", C=0x8000 >> 6)
p.i("MOV_LOC_IMM", L=a.direct(1), C=0)            # errors = 0
ram_pass(True)
p.i("MOV_LOC_IMM", L=a.direct(0), C=0)            # ticks = 0
# ---- clocks: TI SysCtl_setClock / SysCtl_getClock
p.i("MOVL_XAR45_IMM", n=0, target="consts", rel=False)
p.i("MOVL_ACC_LOC", L=a.ind(4, 0))                # ACC = SETCLOCK_CFG
p.i("LCR", C=SETCLOCK)
p.i("MOVW_DP_IMM", C=0x8000 >> 6)
p.i("MOV_LOC_AX", A=0, L=a.direct(2))             # status
p.i("MOVL_XAR45_IMM", n=0, target="consts", rel=False)
p.i("MOVL_ACC_LOC", L=a.ind(4, 2))                # ACC = 25000000
p.i("LCR", C=GETCLOCK)
p.i("MOVW_DP_IMM", C=0x8000 >> 6)
p.i("MOVL_LOC_ACC", L=a.direct(4))                # SYSCLK as computed by TI code
# ---- GPIO31 output, SCI-A
p.i("EALLOW")
p.i("MOVW_DP_IMM", C=0x7C00 >> 6)                 # GPADIR high word (0x7C0B) bit 15
p.i("MOV_LOC_IMM", L=a.direct(0x0B), C=0x8000)
p.i("EDIS")
p.i("MOVW_DP_IMM", C=0x7200 >> 6)                 # SCI-A
p.i("MOV_LOC_IMM", L=a.direct(0x0), C=0x0007)     # SCICCR: 8 data bits, 1 stop, no parity
p.i("MOV_LOC_IMM", L=a.direct(0x1), C=0x0003)     # SCICTL1: TXENA | RXENA
p.i("MOV_LOC_IMM", L=a.direct(0x2), C=0x0000)     # SCIHBAUD
p.i("MOV_LOC_IMM", L=a.direct(0x3), C=53)         # SCILBAUD: 50 MHz / (54 * 8) = 115741 baud
p.i("MOV_LOC_IMM", L=a.direct(0x1), C=0x0023)     # SWRESET = 1
p.i("MOVL_XAR45_IMM", n=0, target="msg", rel=False)
p.label("next")
p.i("MOV_AX_LOC", A=0, L=a.postinc(4))
p.i("SB", K="EQ", target="done")
p.label("wait")
p.i("TBIT_LOC_BIT", L=a.direct(0x4), B=7)         # SCICTL2.TXRDY
p.i("SB", K="NTC", target="wait")
p.i("MOV_LOC_AX", A=0, L=a.direct(0x9))           # SCITXBUF = AL
p.i("SB", K="UNC", target="next")
p.label("done")
# ---- PIE + CPU timer 0, 1 ms at 200 MHz
p.i("EALLOW")
p.i("MOVW_DP_IMM", C=0x0D40 >> 6)                 # PIE vector INT1.7 = 0x0D4C
p.i("MOVL_XAR45_IMM", n=1, target="isr", rel=False)
p.i("MOVL_LOC_XAR5", L=a.direct(0x0C))
p.i("MOVW_DP_IMM", C=0x0CE0 >> 6)
p.i("MOV_LOC_IMM", L=a.direct(0x20), C=0x0001)    # ENPIE
p.i("MOV_LOC_IMM", L=a.direct(0x22), C=0x0040)    # PIEIER1.7 (TINT0)
p.i("MOVW_DP_IMM", C=0x0C00 >> 6)                 # CPU timer 0
p.i("MOV_LOC_IMM", L=a.direct(0x2), C=199999 & 0xFFFF)   # PRD = 199999
p.i("MOV_LOC_IMM", L=a.direct(0x3), C=199999 >> 16)
p.i("MOV_LOC_IMM", L=a.direct(0x4), C=0x4020)     # TCR: TIE | TRB
p.i("EDIS")
p.i("OR_IER_IMM", C=0x0001)
p.i("CLRC_MODE", C=a.MODE["INTM"])
p.label("idle")
p.i("IDLE")
p.i("SB", K="UNC", target="idle")
p.label("isr")
p.i("MOVW_DP_IMM", C=0x8000 >> 6)
p.i("INC_LOC", L=a.direct(0))
p.i("MOVW_DP_IMM", C=0x7F00 >> 6)                 # GPATOGGLE high word = 0x7F07
p.i("MOV_LOC_IMM", L=a.direct(0x07), C=0x8000)
p.i("MOVW_DP_IMM", C=0x0CE0 >> 6)
p.i("MOV_LOC_IMM", L=a.direct(0x21), C=0x0001)    # PIEACK group 1
p.i("IRET")
if p.pc & 1:
    p.words([0])                                  # 32-bit data on even addresses
p.label("consts")
p.words([SETCLOCK_CFG & 0xFFFF, SETCLOCK_CFG >> 16, 25000000 & 0xFFFF, 25000000 >> 16])
p.label("ramtab")
for addr in RAM:
    p.words([addr & 0xFFFF, addr >> 16])
p.label("msg")
p.string("Merhaba F28388D CPU1\r\n")

words = p.assemble()
out = os.path.join(os.path.dirname(os.path.abspath(__file__)), "fw_cpu1.inc")
with open(out, "w") as f:
    f.write("// Generated by fw_cpu1.py - do not edit. Load address 0x080000.\n")
    f.write("// isr = 0x%06x, msg = 0x%06x\n" % (p.labels["isr"], p.labels["msg"]))
    for i in range(0, len(words), 8):
        f.write("  " + ", ".join("0x%04x" % w for w in words[i:i + 8]) + ",\n")
print("%d words, isr=0x%06x msg=0x%06x, %d RAM test points" % (len(words), p.labels["isr"], p.labels["msg"], len(RAM)))
