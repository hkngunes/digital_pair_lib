#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Builds the hand-encoded CPU1 test firmware for I2C and SPI (plan step M8) -> fw_m8_cpu1.inc
(CPU1 flash at 0x080000). cl2000 is not available here, so the program is encoded with
library/cpu/c28x/tools/asm28.py; register values follow C2000Ware driverlib (hw_i2c.h, hw_spi.h,
hw_sysctl.h, hw_pie.h). CPU2 and the CM stay in reset. GPIO pin mux is not written: the model
does not check it for I2C/SPI (A-I2C11).

CPU1 (results in LS0, 0x8000..):
  watchdog off, SYSCLKDIVSEL = /1 -> SYSCLK 10 MHz (INTOSC2), LSPCLK 2.5 MHz (/4 at reset),
  I2CA: IPSC 0 (module clock 10 MHz), ICCL = ICCH = 43 -> 100 kHz (driverlib
    I2C_initMaster(I2CA_BASE, 10000000, 100000, I2C_DUTYCYCLE_50)), SCD interrupt -> PIE 8.1,
  TMP100 at 0x48: configuration register (pointer 1) = 0x60 (12 bit), STOP awaited (BB = 0),
  0x8000 = 0xC0DE,
  SPIA: 8 bit, controller, POL0PHA1 (SPI mode 0), SPIBRR 4 -> 500 kHz, FIFOs on, the four words
    0x9F, 0, 0, 0 (JEDEC READ ID) in one SPISTE period, RX FIFO read when it holds 4:
    0x8010..0x8013 = SPIRXBUF (low byte = the target's answer),
  loop: pointer 0 without STOP (ARDY), repeated START, 2 bytes with STOP; 0x8001 = MSB,
    0x8002 = LSB of the temperature register, ARDY cleared, wait for the STOP (BB = 0),
    0x8003 += 1.
  isr_i2c (I2CA, PIE 8.1): 0x8005 = I2CISRC (6 = SCD), 0x8004 += 1, PIEACK group 8.
"""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "..", "..", "cpu", "c28x", "tools"))
import asm28 as a  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
DP_LS0 = 0x8000 >> 6
DP_PIECTRL = 0x0CC0 >> 6
I2CA = 0x7300
SPIA = 0x6100
STR, CNT, DRR, SAR, DXR, MDR, ISRC = 0x2, 0x5, 0x6, 0x7, 0x8, 0x9, 0xA
MDR_RUN = 0x4020             # FREE | IRS
STT, STP, MST, TRX = 0x2000, 0x0800, 0x0400, 0x0200


def wr(p, addr, val):
    """16-bit store of an immediate to a word address."""
    p.i("MOVW_DP_IMM", C=addr >> 6)
    p.i("MOV_LOC_IMM", L=a.direct(addr & 0x3F), C=val & 0xFFFF)


def wait_bit(p, addr, bit, label, until_set=True):
    """Polls bit `bit` of `addr` until it is set (or clear)."""
    p.i("MOVW_DP_IMM", C=addr >> 6)
    p.label(label)
    p.i("TBIT_LOC_BIT", L=a.direct(addr & 0x3F), B=bit)
    p.i("SB", K="NTC" if until_set else "TC", target=label)


def copy(p, src, dst):
    p.i("MOVW_DP_IMM", C=src >> 6)
    p.i("MOV_AX_LOC", A=0, L=a.direct(src & 0x3F))
    p.i("MOVW_DP_IMM", C=dst >> 6)
    p.i("MOV_LOC_AX", A=0, L=a.direct(dst & 0x3F))


def vector(p, addr, label):
    p.i("MOVW_DP_IMM", C=addr >> 6)
    p.i("MOVL_XAR45_IMM", n=1, target=label, rel=False)
    p.i("MOVL_LOC_XAR5", L=a.direct(addr & 0x3F))


p = a.Program(0x080000)
p.i("LB", target="main", rel=False)
p.label("main")
p.i("EALLOW")
wr(p, 0x7029, 0x0068)                                   # WDCR: WDDIS
wr(p, 0x5D222, 0x0000)                                  # SYSCLKDIVSEL: /1 -> 10 MHz
p.i("SPM", S=1)
p.i("MOVL_XAR45_IMM", n=1, C=0x8000)
p.i("MOVB_ACC_IMM", C=0)
p.i("MOVL_XAR0123_IMM", n=1, C=0x40 // 2 - 1)
p.label("clr")
p.i("MOVL_LOC_ACC", L=a.postinc(5))
p.i("BANZ", n=1, target="clr")
# I2CA
wr(p, I2CA + MDR, 0x0000)                               # I2C_disableModule
wr(p, I2CA + 0xC, 0)                                    # I2CPSC: IPSC 0
wr(p, I2CA + 0x3, 43)                                   # I2CCLKL
wr(p, I2CA + 0x4, 43)                                   # I2CCLKH
wr(p, I2CA + 0x1, 0x0020)                               # I2CIER: SCD
wr(p, I2CA + MDR, MDR_RUN)
vector(p, 0x0DB0, "isr_i2c")                            # INT8.1 = I2CA
p.i("MOVW_DP_IMM", C=DP_PIECTRL)
p.i("MOV_LOC_IMM", L=a.direct(0x20), C=0x0001)          # ENPIE
p.i("MOV_LOC_IMM", L=a.direct(0x30), C=0x0001)          # PIEIER8.1
p.i("EDIS")
p.i("OR_IER_IMM", C=0x0080)                             # INT8
p.i("CLRC_MODE", C=a.MODE["INTM"])
# TMP100 configuration register = 0x60 (12-bit resolution)
wr(p, I2CA + SAR, 0x48)
wr(p, I2CA + CNT, 2)
wr(p, I2CA + DXR, 0x01)                                 # pointer 1
wr(p, I2CA + MDR, MDR_RUN | STT | STP | MST | TRX)
wait_bit(p, I2CA + STR, 4, "w_xrdy")                    # XRDY: pointer in the shift register
wr(p, I2CA + DXR, 0x60)
wait_bit(p, I2CA + STR, 12, "w_cfg", until_set=False)   # BB = 0: STOP done
wr(p, 0x8000, 0xC0DE)
# SPIA: JEDEC READ ID (0x9F) and three answer bytes in one SPISTE period
wr(p, SPIA + 0x0, 0x0007)                               # SPICCR: reset, 8-bit characters
wr(p, SPIA + 0x1, 0x000E)                               # SPICTL: controller, TALK, CLK_PHASE (POL0PHA1)
wr(p, SPIA + 0x4, 4)                                    # SPIBRR: LSPCLK / 5 = 500 kHz
wr(p, SPIA + 0xA, 0xE040)                               # SPIFFTX: SPIRST, SPIFFENA, TXFIFO, clear
wr(p, SPIA + 0xB, 0x2040)                               # SPIFFRX: RXFIFORESET, clear
wr(p, SPIA + 0x0, 0x0087)                               # SPICCR: out of reset
for w in (0x9F00, 0x0000, 0x0000, 0x0000):              # left-justified
    wr(p, SPIA + 0x8, w)
wait_bit(p, SPIA + 0xB, 10, "w_spi")                    # RXFFST = 4
for k in range(4):
    copy(p, SPIA + 0x7, 0x8010 + k)                     # SPIRXBUF
# temperature loop
p.label("loop")
wr(p, I2CA + CNT, 1)
wr(p, I2CA + DXR, 0x00)                                 # pointer 0: temperature
wr(p, I2CA + MDR, MDR_RUN | STT | MST | TRX)            # no STOP: the bus stays ours
wait_bit(p, I2CA + STR, 2, "w_ardy")                    # ARDY
wr(p, I2CA + CNT, 2)
wr(p, I2CA + MDR, MDR_RUN | STT | STP | MST)            # repeated START, receive, STOP
wait_bit(p, I2CA + STR, 3, "w_rrdy1")                   # RRDY
copy(p, I2CA + DRR, 0x8001)
wait_bit(p, I2CA + STR, 3, "w_rrdy2")
copy(p, I2CA + DRR, 0x8002)
wr(p, I2CA + STR, 0x0004)                               # clear ARDY
wait_bit(p, I2CA + STR, 12, "w_stop", until_set=False)  # BB = 0
p.i("MOVW_DP_IMM", C=DP_LS0)
p.i("INC_LOC", L=a.direct(0x03))
p.i("SB", K="UNC", target="loop")
# ---- ISR
p.label("isr_i2c")
copy(p, I2CA + ISRC, 0x8005)                            # reading I2CISRC clears SCD
p.i("MOVW_DP_IMM", C=DP_LS0)
p.i("INC_LOC", L=a.direct(0x04))
wr(p, 0x0CE1, 0x0080)                                   # PIEACK group 8
p.i("IRET")

words = p.assemble()
with open(os.path.join(HERE, "fw_m8_cpu1.inc"), "w") as f:
    f.write("// Generated by fw_m8.py - do not edit. Load address 0x080000.\n")
    f.write("// isr_i2c = 0x%06x, loop = 0x%06x\n" % (p.labels["isr_i2c"], p.labels["loop"]))
    for i in range(0, len(words), 8):
        f.write("  " + ", ".join("0x%04x" % w for w in words[i:i + 8]) + ",\n")
print("fw_m8_cpu1.inc: %d words, isr_i2c=0x%06x" % (len(words), p.labels["isr_i2c"]))
