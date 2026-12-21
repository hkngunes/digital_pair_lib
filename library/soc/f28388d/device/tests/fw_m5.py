#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Builds the hand-encoded CPU1 and CPU2 test firmware for the three cores together (plan step
M5) -> fw_m5_cpu1.inc, fw_m5_cpu2.inc (each core's flash at 0x080000). The CM runs the M4 program
unchanged (../../cpu1_cm/tests/fw_cm.inc, built from fw_cm/main_cm.c with gcc + TI driverlib_cm).
cl2000 is not available here, so the C28x programs are encoded with
library/cpu/c28x/tools/asm28.py. They join C2000Ware's ipc_ex1_basic examples for c28x_dual
(CPU1 <-> CPU2) and c28x_cm (CPU1 <-> CM): CPU1 boots both, syncs with both and sends both
commands before it waits for either answer, so the two IPC channels work at the same time.

TI's own machine code is called where the examples call driverlib:
  CPU1 0x088000 SysCtl_setClock, 0x088169 SysCtl_setAuxClock (../../cpu1/tests/ti_driverlib_code.inc)
  both 0x090000 IPC_sendCommand / IPC_readCommand + IPC_Instance (../../c28x_dual/tests/ti_ipc_code.inc),
       ipcType IPC_CPU1_L_CPU2_R (0), IPC_CPU1_L_CM_R (1), IPC_CPU2_L_CPU1_R (2)
Calling convention as in ../../c28x_dual/tests/fw_dual.py. The ISRs that call TI code keep
XAR4-XAR7 on the stack (caller-saved in the C28x EABI; the interrupt saves only AR0/AR1 low).

CPU1 (results in LS0, 0x8000..):
  watchdog off, 0x8000..0x803F = 0, SysCtl_setClock -> 200 MHz (0x8001), SysCtl_setAuxClock
  -> AUXPLL 125 MHz, CMCLKCTL = 0 (CMCLK 125 MHz),
  CPUSEL5 = 0x0002 (SCI-B to CPU2), GPIO31 output high (CPU1's), GPIO34 output with
  GPBCSEL1 = CPU2 (GPIO_setControllerCore(34, GPIO_CORE_CPU2)), GS0[0] = 0, GSxMSEL = 0x0001
  (GS0 to CPU2),
  readData[0..9] = 0..9 (uint32) in the CPU1->CPU2 (0x3A000) and CPU1->CM (0x39000) message RAMs,
  Device_bootCPU2(FLASH_SECTOR0) and Device_bootCM(FLASH_SECTOR0),
  IPC_clearFlagLtoR(ALL) on both channels, PIE INT1.14 (CPU2 flag 1) -> isr1,
  INT11.10 (CM flag 1) -> isr_cm1, EINT,
  IPC_sync(FLAG31) with both (flag 31 set on both channels before waiting for either),
  IPC_sendCommand(CPU1_L_CPU2_R, FLAG0, 0x1001, 0x3A000, 10) (0x8002 = return),
  IPC_sendCommand(CPU1_L_CM_R, FLAG0, 0x1001, 0x39000, 10) (0x8003 = return),
  IPC_waitForAck + IPC_getResponse: CPU2 -> 0x8004, CM -> 0x8006 (32 bit each),
  wait for isr1 (0x8010) and isr_cm1 (0x803A),
  GPIO34 CLEAR (CPU2's pin: no effect), SCI-B SCICCR read (CPU2's SCI: 0) -> 0x800E,
  wait until CPU2 wrote 0xC0DE to GS0[0] (it has sent its SCI-B text) -> 0x8008,
  IPC time-out: CPU2 back into reset (CPU2RESCTL = KEY | 1), IPC_setFlagLtoR(FLAG2) to CPU2 and
    wait for the ACK at most 20000 IPC counter ticks (100 us at 200 MHz): 0x800C = 1 time-out /
    2 acknowledged, ticks waited -> 0x800A (32 bit), IPC_clearFlagLtoR(FLAG2), FLG -> 0x800D,
  DINT, SCI-A 115741 baud, one line per result:
    "CPU1: CPU2 yanit verdi" / "CPU1: CPU2 hata", "CPU1: CM yanit verdi" / "CPU1: CM hata",
    "CPU1: CPU2 durdu, IPC zaman asimi" / "CPU1: zaman asimi olmadi", "CPU1: M5 bitti",
  0x8000 = 0xC0DE, IDLE loop.
  isr1: 0x8010 += 1, ACK flag 1, PIEACK 1.
  isr_cm1: as fw_cpu1_cm.py (IPC_readCommand(CPU1_L_CM_R, FLAG1) -> 0x8030/32/34, 0x8036 = return,
    check 0x100 + i, errors 0x8038, reply 0x7777 / 0xAAAA, ACK flag 1, 0x803A += 1, PIEACK 11).
CPU2 (results in its own LS0):
  watchdog off, PIE INT1.13 (IPC flag 0 from CPU1) -> isr0, IPC_clearFlagLtoR(ALL),
  GPIO34 SET (CPU2's pin), GPIO31 CLEAR (CPU1's pin: no effect), SCI-A SCICCR read (CPU1's SCI:
  0) -> 0x801E, SCI-B 115741 baud "CPU2: hazir", IPC_sync(FLAG31), EINT, wait for isr0,
  "CPU2: CPU1 komutu dogru" / "CPU2: CPU1 komutu hatali", wait SCICTL2.TXEMPTY,
  GS0[0] = 0xC0DE, 0x8000 = 0xC0DE, IDLE loop.
  isr0: as fw_dual.py (IPC_readCommand -> 0x8010/12/14, 0x8016 = return, errors 0x8018,
    response 0x5555 / 0xAAAA also -> 0x801C, ACK flag 0, SET flag 1, 0x801A += 1, PIEACK 1).
"""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "..", "..", "cpu", "c28x", "tools"))
import asm28 as a  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
SETCLOCK = 0x088000
SETCLOCK_CFG = 0x90870020
SETAUXCLOCK = 0x088169
AUXCLOCK_CFG = 0x81850028      # DEVICE_AUXSETCLOCK_CFG (25 MHz XTAL)
SEND_CMD = 0x090000            # ti_ipc_code.inc
READ_CMD = 0x09002E
DP_IPC = 0x5CE00 >> 6
DP_IPCCM = 0x5CE40 >> 6
DP_LS0 = 0x8000 >> 6
DP_PIECTRL = 0x0CC0 >> 6       # PIECTRL 0x0CE0 = DP 0x33 offset 0x20
DP_CMCONF = 0x5DC00 >> 6
DP_CLKCFG = 0x5D200 >> 6
DP_DEVCFG_RES = 0x5D100 >> 6   # CPU2RESCTL 0x5D122, RSTSTAT 0x5D124
DP_DEVCFG_SEL = 0x5D0C0 >> 6   # CPUSEL5 0x5D0E0 = offset 0x20
DP_SCI = 0x7200 >> 6           # SCI-A 0x7200 (offset 0x00), SCI-B 0x7210 (offset 0x10)
DP_GPIOCTRL_A = 0x7C00 >> 6    # GPADIR 0x7C0A
DP_GPIOCTRL_B = 0x7C40 >> 6    # GPBDIR 0x7C4A (+0x0A), GPBCSEL1 0x7C68 (+0x28)
DP_GPIODATA = 0x7F00 >> 6      # GPASET 0x7F02, GPACLEAR 0x7F04, GPBSET 0x7F0A, GPBCLEAR 0x7F0C
SET, CLR, ACK, STS, FLG = 0x04, 0x06, 0x00, 0x02, 0x08
TIMEOUT_TICKS = 20000


def prologue(p, clear_words):
    p.i("LB", target="main", rel=False)
    p.label("main")
    p.i("EALLOW")
    p.i("MOVW_DP_IMM", C=0x7000 >> 6)
    p.i("MOV_LOC_IMM", L=a.direct(0x29), C=0x0068)      # WDCR: WDDIS
    p.i("EDIS")
    p.i("SPM", S=1)                                     # SPM 0
    # result area LS0 = 0 (RAM keeps its contents over a reset; C start-up clears .bss)
    p.i("MOVL_XAR45_IMM", n=1, C=0x8000)
    p.i("MOVB_ACC_IMM", C=0)
    p.i("MOVL_XAR0123_IMM", n=1, C=clear_words // 2 - 1)
    p.label("clr")
    p.i("MOVL_LOC_ACC", L=a.postinc(5))
    p.i("BANZ", n=1, target="clr")


def sci_init(p, off):
    """SCI at DP_SCI + off: 8N1, 115741 baud from LSPCLK 50 MHz (BRR 53), TX/RX on."""
    p.i("MOVW_DP_IMM", C=DP_SCI)
    p.i("MOV_LOC_IMM", L=a.direct(off + 0x0), C=0x0007)   # SCICCR
    p.i("MOV_LOC_IMM", L=a.direct(off + 0x1), C=0x0003)   # SCICTL1: TXENA | RXENA
    p.i("MOV_LOC_IMM", L=a.direct(off + 0x2), C=0x0000)   # SCIHBAUD
    p.i("MOV_LOC_IMM", L=a.direct(off + 0x3), C=53)       # SCILBAUD
    p.i("MOV_LOC_IMM", L=a.direct(off + 0x1), C=0x0023)   # SWRESET released


def puts_routine(p, off):
    """puts: XAR4 = string (one character per word, 0 ends); SCI at DP_SCI + off. LCR/LRETR."""
    p.label("puts")
    p.i("MOVW_DP_IMM", C=DP_SCI)
    p.label("puts_next")
    p.i("MOV_AX_LOC", A=0, L=a.postinc(4))
    p.i("SB", K="EQ", target="puts_done")
    p.label("puts_wait")
    p.i("TBIT_LOC_BIT", L=a.direct(off + 0x4), B=7)       # SCICTL2.TXRDY
    p.i("SB", K="NTC", target="puts_wait")
    p.i("MOV_LOC_AX", A=0, L=a.direct(off + 0x9))         # SCITXBUF
    p.i("SB", K="UNC", target="puts_next")
    p.label("puts_done")
    p.i("LRETR")


def puts(p, label):
    p.i("MOVL_XAR45_IMM", n=0, target=label, rel=False)
    p.i("LCR", target="puts", rel=False)


def save_xar47(p):
    for key in ("MOVL_LOC_XAR4", "MOVL_LOC_XAR5", "MOVL_LOC_XAR6", "MOVL_LOC_XAR7"):
        p.i(key, L=a.SP_INC)


def restore_xar47(p):
    for key in ("MOVL_XAR7_LOC", "MOVL_XAR6_LOC", "MOVL_XAR5_LOC", "MOVL_XAR4_LOC"):
        p.i(key, L=a.SP_DEC)


def send_cmd(p, ipc_type, msgram_hi, slot):
    """IPC_sendCommand(ipcType, IPC_FLAG0, IPC_ADDR_CORRECTION_ENABLE, 0x1001, readData, 10)."""
    p.i("ADDB_SP_IMM", C=6)
    p.i("MOV_ACC_IMM_S", C=0x1001, S=0)
    p.i("MOVL_LOC_ACC", L=a.sp_minus(2))                  # command
    p.i("MOV_ACC_IMM_S", C=msgram_hi, S=4)
    p.i("MOVL_LOC_ACC", L=a.sp_minus(4))                  # addr = readData
    p.i("MOVB_ACC_IMM", C=10)
    p.i("MOVL_LOC_ACC", L=a.sp_minus(6))                  # data = 10
    p.i("MOVL_XAR45_IMM", n=0, C=ipc_type)
    p.i("MOVL_XAR45_IMM", n=1, C=1)                       # addrCorrEnable = true
    p.i("MOVB_ACC_IMM", C=1)                              # IPC_FLAG0
    p.i("LCR", C=SEND_CMD)
    p.i("SUBB_SP_IMM", C=6)
    p.i("MOVW_DP_IMM", C=DP_LS0)
    p.i("MOV_LOC_AX", A=0, L=a.direct(slot))


def write_out(p, name, extra):
    words = p.assemble()
    with open(os.path.join(HERE, name), "w") as f:
        f.write("// Generated by fw_m5.py - do not edit. Load address 0x080000.\n")
        f.write("// " + ", ".join("%s = 0x%06x" % (k, p.labels[k]) for k in extra) + "\n")
        for i in range(0, len(words), 8):
            f.write("  " + ", ".join("0x%04x" % w for w in words[i:i + 8]) + ",\n")
    print("%s: %d words, %s" % (name, len(words), ", ".join("%s=0x%06x" % (k, p.labels[k]) for k in extra)))


# ============================================================================ CPU1
p = a.Program(0x080000)
prologue(p, 0x40)
# Device_init: SysCtl_setClock, SysCtl_setAuxClock, SysCtl_setCMClk
p.i("MOVL_XAR45_IMM", n=0, target="consts", rel=False)
p.i("MOVL_ACC_LOC", L=a.ind(4, 0))                      # SETCLOCK_CFG
p.i("LCR", C=SETCLOCK)
p.i("MOVW_DP_IMM", C=DP_LS0)
p.i("MOV_LOC_AX", A=0, L=a.direct(1))
p.i("MOVL_XAR45_IMM", n=0, target="consts", rel=False)
p.i("MOVL_ACC_LOC", L=a.ind(4, 2))                      # AUXCLOCK_CFG
p.i("LCR", C=SETAUXCLOCK)
p.i("EALLOW")
p.i("MOVW_DP_IMM", C=DP_CLKCFG)
p.i("MOV_LOC_IMM", L=a.direct(0x38), C=0x0000)          # CMCLKCTL: AUXPLL, /1
# SysCtl_selectCPUForPeripheral(SYSCTL_CPUSEL5_SCI, 2, SYSCTL_CPUSEL_CPU2): SCI-B to CPU2
p.i("MOVW_DP_IMM", C=DP_DEVCFG_SEL)
p.i("MOV_LOC_IMM", L=a.direct(0x20), C=0x0002)
p.i("MOV_LOC_IMM", L=a.direct(0x21), C=0x0000)
# GPIO31 output (CPU1), GPIO34 output given to CPU2 (GPBCSEL1 nibble 2 = GPIO_CORE_CPU2)
p.i("MOVW_DP_IMM", C=DP_GPIOCTRL_A)
p.i("MOV_LOC_IMM", L=a.direct(0x0B), C=0x8000)          # GPADIR bit 31
p.i("MOVW_DP_IMM", C=DP_GPIOCTRL_B)
p.i("MOV_LOC_IMM", L=a.direct(0x0A), C=0x0004)          # GPBDIR bit 2 (GPIO34)
p.i("MOV_LOC_IMM", L=a.direct(0x28), C=0x0200)          # GPBCSEL1: GPIO34 -> CPU2
# GS0[0] = 0 while CPU1 still owns GS0 (RAM keeps CPU2's end mark over a reset), then GS0 -> CPU2
p.i("MOVW_DP_IMM", C=0xD000 >> 6)
p.i("MOV_LOC_IMM", L=a.direct(0), C=0x0000)
p.i("MOVW_DP_IMM", C=0x5F440 >> 6)                      # MEMCFG GSxMSEL 0x5F444
p.i("MOV_LOC_IMM", L=a.direct(0x04), C=0x0001)
p.i("MOV_LOC_IMM", L=a.direct(0x05), C=0x0000)
p.i("EDIS")
p.i("MOVW_DP_IMM", C=DP_GPIODATA)
p.i("MOV_LOC_IMM", L=a.direct(0x03), C=0x8000)          # GPASET: GPIO31 high
# readData[i] = i (uint32) in both message RAMs
for base in (0x3A000, 0x39000):
    p.i("MOVL_XAR45_IMM", n=1, C=base)
    p.i("MOVB_ACC_IMM", C=0)
    p.i("MOVL_XAR0123_IMM", n=1, C=9)
    lbl = "fill_%x" % base
    p.label(lbl)
    p.i("MOVL_LOC_ACC", L=a.postinc(5))
    p.i("ADDB_ACC_IMM", C=1)
    p.i("BANZ", n=1, target=lbl)
# Device_bootCPU2(BOOTMODE_BOOT_TO_FLASH_SECTOR0)
p.i("MOVL_XAR45_IMM", n=0, target="consts", rel=False)
p.i("MOVW_DP_IMM", C=DP_IPC)
p.i("MOVL_ACC_LOC", L=a.ind(4, 4))                      # 0x5A00C803
p.i("MOVL_LOC_ACC", L=a.direct(0x22))                   # CPU1TOCPU2IPCBOOTMODE
p.i("MOVB_ACC_IMM", C=1)
p.i("MOVL_LOC_ACC", L=a.direct(SET))                    # flag 0
p.i("EALLOW")
p.i("MOVW_DP_IMM", C=DP_DEVCFG_RES)
p.i("MOVL_ACC_LOC", L=a.ind(4, 6))                      # SYSCTL_REG_KEY, RESET = 0
p.i("MOVL_LOC_ACC", L=a.direct(0x22))                   # CPU2RESCTL
p.i("EDIS")
p.label("w_rst2")
p.i("TBIT_LOC_BIT", L=a.direct(0x24), B=0)              # RSTSTAT.CPU2RES
p.i("SB", K="NTC", target="w_rst2")
# Device_bootCM(BOOTMODE_BOOT_TO_FLASH_SECTOR0)
p.i("MOVL_XAR45_IMM", n=0, target="consts2", rel=False)
p.i("MOVW_DP_IMM", C=DP_IPCCM)
p.i("MOVL_ACC_LOC", L=a.ind(4, 0))                      # 0x5A007D03
p.i("MOVL_LOC_ACC", L=a.direct(0x22))                   # CPU1TOCMIPCBOOTMODE
p.i("MOVB_ACC_IMM", C=1)
p.i("MOVL_LOC_ACC", L=a.direct(SET))
p.i("EALLOW")
p.i("MOVW_DP_IMM", C=DP_CMCONF)
p.i("MOVL_XAR45_IMM", n=0, target="consts", rel=False)
p.i("MOVL_ACC_LOC", L=a.ind(4, 6))                      # SYSCTL_REG_KEY, RESET = 0
p.i("MOVL_LOC_ACC", L=a.direct(0x00))                   # CMRESCTL
p.i("EDIS")
p.label("w_rstcm")
p.i("TBIT_LOC_BIT", L=a.direct(0x00), B=1)              # CMRESCTL.RESETSTS
p.i("SB", K="NTC", target="w_rstcm")
# IPC_clearFlagLtoR(ALL) on both channels
p.i("MOVL_XAR45_IMM", n=0, target="consts2", rel=False)
p.i("MOVL_ACC_LOC", L=a.ind(4, 2))                      # 0xFFFFFFFF
p.i("MOVW_DP_IMM", C=DP_IPC)
p.i("MOVL_LOC_ACC", L=a.direct(CLR))
p.i("MOVW_DP_IMM", C=DP_IPCCM)
p.i("MOVL_LOC_ACC", L=a.direct(CLR))
# PIE: INT1.14 (INT_CIPC1, 0x0E0A) -> isr1, INT11.10 (INT_CMTOCPUXIPC1, 0x0EA2) -> isr_cm1
p.i("EALLOW")
p.i("MOVW_DP_IMM", C=0x0E00 >> 6)
p.i("MOVL_XAR45_IMM", n=1, target="isr1", rel=False)
p.i("MOVL_LOC_XAR5", L=a.direct(0x0A))
p.i("MOVW_DP_IMM", C=0x0E80 >> 6)
p.i("MOVL_XAR45_IMM", n=1, target="isr_cm1", rel=False)
p.i("MOVL_LOC_XAR5", L=a.direct(0x22))
p.i("MOVW_DP_IMM", C=DP_PIECTRL)
p.i("MOV_LOC_IMM", L=a.direct(0x20), C=0x0001)          # ENPIE
p.i("MOV_LOC_IMM", L=a.direct(0x22), C=0x2000)          # PIEIER1.14
p.i("MOV_LOC_IMM", L=a.direct(0x36), C=0x0200)          # PIEIER11.10
p.i("EDIS")
p.i("OR_IER_IMM", C=0x0401)                             # INT1, INT11
p.i("CLRC_MODE", C=a.MODE["INTM"])
# IPC_sync(FLAG31) with CPU2 and the CM: set both, then wait for both
for dp in (DP_IPC, DP_IPCCM):
    p.i("MOVW_DP_IMM", C=dp)
    p.i("MOV_LOC_IMM", L=a.direct(SET + 1), C=0x8000)
for dp, tag in ((DP_IPC, "w_sync2"), (DP_IPCCM, "w_synccm")):
    p.i("MOVW_DP_IMM", C=dp)
    p.label(tag)
    p.i("TBIT_LOC_BIT", L=a.direct(STS + 1), B=15)
    p.i("SB", K="NTC", target=tag)
    p.i("MOV_LOC_IMM", L=a.direct(ACK + 1), C=0x8000)
# both commands before either answer
send_cmd(p, 0, 0x3A00, 2)                               # IPC_CPU1_L_CPU2_R
send_cmd(p, 1, 0x3900, 3)                               # IPC_CPU1_L_CM_R
for dp, tag, slot in ((DP_IPC, "w_ack2", 4), (DP_IPCCM, "w_ackcm", 6)):
    p.i("MOVW_DP_IMM", C=dp)
    p.label(tag)
    p.i("TBIT_LOC_BIT", L=a.direct(FLG), B=0)
    p.i("SB", K="TC", target=tag)
    p.i("MOVL_ACC_LOC", L=a.direct(0x16))               # xxxTOCPU1IPCREPLY
    p.i("MOVW_DP_IMM", C=DP_LS0)
    p.i("MOVL_LOC_ACC", L=a.direct(slot))
# CPU2's flag 1 and the CM's command
p.label("w_isr")
p.i("CMP_LOC_IMM", L=a.direct(0x10), C=0)
p.i("SB", K="EQ", target="w_isr")
p.i("CMP_LOC_IMM", L=a.direct(0x3A), C=0)
p.i("SB", K="EQ", target="w_isr")
# GPIO34 belongs to CPU2: CPU1's CLEAR has no effect. SCI-B belongs to CPU2: reads 0.
p.i("MOVW_DP_IMM", C=DP_GPIODATA)
p.i("MOV_LOC_IMM", L=a.direct(0x0C), C=0x0004)          # GPBCLEAR GPIO34
p.i("MOVW_DP_IMM", C=DP_SCI)
p.i("MOV_AX_LOC", A=0, L=a.direct(0x10))                # SCI-B SCICCR
p.i("MOVW_DP_IMM", C=DP_LS0)
p.i("MOV_LOC_AX", A=0, L=a.direct(0x0E))
# wait for CPU2's end mark in GS0[0]
p.i("MOVW_DP_IMM", C=0xD000 >> 6)
p.label("w_gs")
p.i("CMP_LOC_IMM", L=a.direct(0), C=0xC0DE)
p.i("SB", K="NEQ", target="w_gs")
p.i("MOV_AX_LOC", A=0, L=a.direct(0))
p.i("MOVW_DP_IMM", C=DP_LS0)
p.i("MOV_LOC_AX", A=0, L=a.direct(8))
# ---- IPC time-out: CPU2 stops (held in reset), a command flag to it is never acknowledged
p.i("MOVL_XAR45_IMM", n=0, target="consts2", rel=False)
p.i("EALLOW")
p.i("MOVW_DP_IMM", C=DP_DEVCFG_RES)
p.i("MOVL_ACC_LOC", L=a.ind(4, 4))                      # SYSCTL_REG_KEY | RESET
p.i("MOVL_LOC_ACC", L=a.direct(0x22))                   # CPU2RESCTL
p.i("EDIS")
p.label("w_hold2")
p.i("TBIT_LOC_BIT", L=a.direct(0x24), B=0)              # RSTSTAT.CPU2RES = 0: in reset
p.i("SB", K="TC", target="w_hold2")
p.i("MOVW_DP_IMM", C=DP_IPC)
p.i("MOVB_ACC_IMM", C=4)
p.i("MOVL_LOC_ACC", L=a.direct(SET))                    # IPC_setFlagLtoR(FLAG2)
p.i("MOVL_ACC_LOC", L=a.direct(0x0C))                   # IPCCOUNTERL at the start
p.i("MOVL_XAR6_LOC", L=a.REG["AL"])                     # XAR6 = @ACC
p.i("MOVL_XAR7_IMM", C=TIMEOUT_TICKS)
p.label("w_to")
p.i("TBIT_LOC_BIT", L=a.direct(FLG), B=2)
p.i("SB", K="NTC", target="to_acked")
p.i("MOVL_ACC_LOC", L=a.direct(0x0C))
p.i("SUBL_ACC_LOC", L=0xA6)                             # - @XAR6: ticks waited
p.i("CMPL_ACC_LOC", L=0xA7)                             # @XAR7: limit
p.i("SB", K="LO", target="w_to")
p.i("MOVW_DP_IMM", C=DP_LS0)
p.i("MOVL_LOC_ACC", L=a.direct(0x0A))
p.i("MOV_LOC_IMM", L=a.direct(0x0C), C=1)               # time-out
p.i("SB", K="UNC", target="to_end")
p.label("to_acked")
p.i("MOVW_DP_IMM", C=DP_LS0)
p.i("MOV_LOC_IMM", L=a.direct(0x0C), C=2)               # acknowledged (not expected)
p.label("to_end")
p.i("MOVW_DP_IMM", C=DP_IPC)
p.i("MOVB_ACC_IMM", C=4)
p.i("MOVL_LOC_ACC", L=a.direct(CLR))                    # IPC_clearFlagLtoR(FLAG2)
p.i("MOVL_ACC_LOC", L=a.direct(FLG))
p.i("MOVW_DP_IMM", C=DP_LS0)
p.i("MOV_LOC_AX", A=0, L=a.direct(0x0D))
# ---- report on SCI-A
p.i("SETC_MODE", C=a.MODE["INTM"])                      # DINT
sci_init(p, 0x00)
for slot_checks, ok, bad, tag in (
        ([(4, 0x5555), (2, 1)], "m_cpu2_ok", "m_cpu2_bad", "r1"),
        ([(6, 0x5555), (3, 1), (0x38, 0)], "m_cm_ok", "m_cm_bad", "r2"),
        ([(0x0C, 1)], "m_to_ok", "m_to_bad", "r3")):
    p.i("MOVW_DP_IMM", C=DP_LS0)
    for slot, val in slot_checks:
        p.i("CMP_LOC_IMM", L=a.direct(slot), C=val)
        p.i("SB", K="NEQ", target=tag + "_bad")
    puts(p, ok)
    p.i("SB", K="UNC", target=tag + "_end")
    p.label(tag + "_bad")
    puts(p, bad)
    p.label(tag + "_end")
puts(p, "m_end")
p.i("MOVW_DP_IMM", C=DP_LS0)
p.i("MOV_LOC_IMM", L=a.direct(0), C=0xC0DE)
p.label("idle")
p.i("IDLE")
p.i("SB", K="UNC", target="idle")
puts_routine(p, 0x00)
# ---- isr1: IPC flag 1 from CPU2
p.label("isr1")
p.i("MOVW_DP_IMM", C=DP_LS0)
p.i("INC_LOC", L=a.direct(0x10))
p.i("MOVW_DP_IMM", C=DP_IPC)
p.i("MOV_LOC_IMM", L=a.direct(ACK), C=0x0002)           # IPC_ackFlagRtoL(FLAG1)
p.i("MOVW_DP_IMM", C=DP_PIECTRL)
p.i("MOV_LOC_IMM", L=a.direct(0x21), C=0x0001)          # PIEACK group 1
p.i("IRET")
# ---- isr_cm1: command from the CM (IPC flag 1)
p.label("isr_cm1")
p.i("ASP")
save_xar47(p)
p.i("ADDB_SP_IMM", C=4)
p.i("MOV_LOC_IMM", L=a.sp_minus(1), C=1)                # ipcType = IPC_CPU1_L_CM_R
p.i("MOV_LOC_IMM", L=a.sp_minus(2), C=1)                # addrCorrEnable = true
p.i("MOVL_XAR6_IMM", C=0x8034)
p.i("MOVL_LOC_XAR6", L=a.sp_minus(4))                   # &data
p.i("MOVL_XAR45_IMM", n=0, C=0x8030)                    # &command
p.i("MOVL_XAR45_IMM", n=1, C=0x8032)                    # &addr
p.i("MOVB_ACC_IMM", C=2)                                # IPC_FLAG1
p.i("LCR", C=READ_CMD)
p.i("SUBB_SP_IMM", C=4)
p.i("MOVW_DP_IMM", C=DP_LS0)
p.i("MOV_LOC_AX", A=0, L=a.direct(0x36))
p.i("MOV_LOC_IMM", L=a.direct(0x38), C=0)               # errors
p.i("MOVL_XAR6_LOC", L=a.direct(0x32))                  # addr (C28x word address)
p.i("MOVL_ACC_LOC", L=a.direct(0x34))                   # data (count)
p.i("SUBB_ACC_IMM", C=1)
p.i("MOVL_XAR1_LOC", L=a.REG["AL"])                     # XAR1 = @ACC
p.i("MOV_ACC_IMM_S", C=0x100, S=0)
p.label("chk")
p.i("CMPL_ACC_LOC", L=a.postinc(6))
p.i("SB", K="EQ", target="chk_ok")
p.i("INC_LOC", L=a.direct(0x38))
p.label("chk_ok")
p.i("ADDB_ACC_IMM", C=1)
p.i("BANZ", n=1, target="chk")
p.i("MOVL_XAR45_IMM", n=0, target="consts3", rel=False)
p.i("MOVL_ACC_LOC", L=a.ind(4, 2))                      # 0xAAAA
p.i("CMP_LOC_IMM", L=a.direct(0x30), C=0x3001)          # IPC_CMD_CM_DATA
p.i("SB", K="NEQ", target="resp")
p.i("CMP_LOC_IMM", L=a.direct(0x38), C=0)
p.i("SB", K="NEQ", target="resp")
p.i("MOVL_ACC_LOC", L=a.ind(4, 0))                      # 0x7777
p.label("resp")
p.i("MOVW_DP_IMM", C=DP_IPCCM)
p.i("MOVL_LOC_ACC", L=a.direct(0x1E))                   # CPU1TOCMIPCREPLY
p.i("MOV_LOC_IMM", L=a.direct(ACK), C=0x0002)           # IPC_ackFlagRtoL(FLAG1)
p.i("MOVW_DP_IMM", C=DP_LS0)
p.i("INC_LOC", L=a.direct(0x3A))
p.i("MOVW_DP_IMM", C=DP_PIECTRL)
p.i("MOV_LOC_IMM", L=a.direct(0x21), C=0x0400)          # PIEACK group 11
restore_xar47(p)
p.i("NASP")
p.i("IRET")
if p.pc & 1:
    p.words([0])
p.label("consts")
for v in [SETCLOCK_CFG, AUXCLOCK_CFG, 0x5A00C803, 0xA5A50000]:   # *+XAR4[0..6]
    p.words([v & 0xFFFF, v >> 16])
p.label("consts2")
for v in [0x5A007D03, 0xFFFFFFFF, 0xA5A50001]:
    p.words([v & 0xFFFF, v >> 16])
p.label("consts3")
for v in [0x7777, 0xAAAA]:
    p.words([v & 0xFFFF, v >> 16])
for label, text in (("m_cpu2_ok", "CPU1: CPU2 yanit verdi"), ("m_cpu2_bad", "CPU1: CPU2 hata"),
                    ("m_cm_ok", "CPU1: CM yanit verdi"), ("m_cm_bad", "CPU1: CM hata"),
                    ("m_to_ok", "CPU1: CPU2 durdu, IPC zaman asimi"), ("m_to_bad", "CPU1: zaman asimi olmadi"),
                    ("m_end", "CPU1: M5 bitti")):
    p.label(label)
    p.string(text + "\r\n")
write_out(p, "fw_m5_cpu1.inc", ["isr1", "isr_cm1", "puts", "consts"])

# ============================================================================ CPU2
p = a.Program(0x080000)
prologue(p, 0x20)
p.i("EALLOW")
p.i("MOVW_DP_IMM", C=0x0E00 >> 6)
p.i("MOVL_XAR45_IMM", n=1, target="isr0", rel=False)
p.i("MOVL_LOC_XAR5", L=a.direct(0x08))                  # INT1.13 (INT_CIPC0) vector 0x0E08
p.i("MOVW_DP_IMM", C=DP_PIECTRL)
p.i("MOV_LOC_IMM", L=a.direct(0x20), C=0x0001)          # ENPIE
p.i("MOV_LOC_IMM", L=a.direct(0x22), C=0x1000)          # PIEIER1.13
p.i("EDIS")
p.i("MOVL_XAR45_IMM", n=0, target="consts", rel=False)
p.i("MOVW_DP_IMM", C=DP_IPC)
p.i("MOVL_ACC_LOC", L=a.ind(4, 0))
p.i("MOVL_LOC_ACC", L=a.direct(CLR))                    # IPC_clearFlagLtoR(ALL)
# GPIO34 is CPU2's: SET drives it. GPIO31 is CPU1's: CLEAR has no effect.
p.i("MOVW_DP_IMM", C=DP_GPIODATA)
p.i("MOV_LOC_IMM", L=a.direct(0x0A), C=0x0004)          # GPBSET GPIO34
p.i("MOV_LOC_IMM", L=a.direct(0x05), C=0x8000)          # GPACLEAR GPIO31
# SCI-A is CPU1's: reads 0
p.i("MOVW_DP_IMM", C=DP_SCI)
p.i("MOV_AX_LOC", A=0, L=a.direct(0x00))
p.i("MOVW_DP_IMM", C=DP_LS0)
p.i("MOV_LOC_AX", A=0, L=a.direct(0x1E))
sci_init(p, 0x10)                                       # SCI-B (CPUSEL5: CPU2)
puts(p, "m_ready")
p.i("MOVW_DP_IMM", C=DP_IPC)
p.i("MOV_LOC_IMM", L=a.direct(SET + 1), C=0x8000)       # IPC_sync(FLAG31)
p.label("w_sync")
p.i("TBIT_LOC_BIT", L=a.direct(STS + 1), B=15)
p.i("SB", K="NTC", target="w_sync")
p.i("MOV_LOC_IMM", L=a.direct(ACK + 1), C=0x8000)
p.i("OR_IER_IMM", C=0x0001)
p.i("CLRC_MODE", C=a.MODE["INTM"])
p.i("MOVW_DP_IMM", C=DP_LS0)
p.label("w_cmd")
p.i("CMP_LOC_IMM", L=a.direct(0x1A), C=0)
p.i("SB", K="EQ", target="w_cmd")
p.i("SETC_MODE", C=a.MODE["INTM"])                      # DINT
p.i("CMP_LOC_IMM", L=a.direct(0x1C), C=0x5555)
p.i("SB", K="NEQ", target="cmd_bad")
puts(p, "m_ok")
p.i("SB", K="UNC", target="cmd_end")
p.label("cmd_bad")
puts(p, "m_bad")
p.label("cmd_end")
p.i("MOVW_DP_IMM", C=DP_SCI)
p.label("w_txempty")
p.i("TBIT_LOC_BIT", L=a.direct(0x14), B=6)              # SCI-B SCICTL2.TXEMPTY
p.i("SB", K="NTC", target="w_txempty")
p.i("MOVW_DP_IMM", C=0xD000 >> 6)
p.i("MOV_LOC_IMM", L=a.direct(0), C=0xC0DE)             # GS0[0] (CPU2 owns GS0): end mark
p.i("MOVW_DP_IMM", C=DP_LS0)
p.i("MOV_LOC_IMM", L=a.direct(0), C=0xC0DE)
p.label("idle")
p.i("IDLE")
p.i("SB", K="UNC", target="idle")
puts_routine(p, 0x10)
# ---- isr0: command from CPU1 (IPC flag 0)
p.label("isr0")
p.i("ASP")
save_xar47(p)
p.i("ADDB_SP_IMM", C=4)
p.i("MOV_LOC_IMM", L=a.sp_minus(1), C=2)                # ipcType = IPC_CPU2_L_CPU1_R
p.i("MOV_LOC_IMM", L=a.sp_minus(2), C=1)                # addrCorrEnable = true
p.i("MOVL_XAR6_IMM", C=0x8014)
p.i("MOVL_LOC_XAR6", L=a.sp_minus(4))                   # &data
p.i("MOVL_XAR45_IMM", n=0, C=0x8010)                    # &command
p.i("MOVL_XAR45_IMM", n=1, C=0x8012)                    # &addr
p.i("MOVB_ACC_IMM", C=1)                                # IPC_FLAG0
p.i("LCR", C=READ_CMD)
p.i("SUBB_SP_IMM", C=4)
p.i("MOVW_DP_IMM", C=DP_LS0)
p.i("MOV_LOC_AX", A=0, L=a.direct(0x16))
p.i("MOV_LOC_IMM", L=a.direct(0x18), C=0)               # errors
p.i("MOVL_XAR6_LOC", L=a.direct(0x12))                  # addr
p.i("MOVL_ACC_LOC", L=a.direct(0x14))                   # data (count)
p.i("SUBB_ACC_IMM", C=1)
p.i("MOVL_XAR1_LOC", L=a.REG["AL"])                     # XAR1 = @ACC
p.i("MOVB_ACC_IMM", C=0)
p.label("chk")
p.i("CMPL_ACC_LOC", L=a.postinc(6))
p.i("SB", K="EQ", target="chk_ok")
p.i("INC_LOC", L=a.direct(0x18))
p.label("chk_ok")
p.i("ADDB_ACC_IMM", C=1)
p.i("BANZ", n=1, target="chk")
p.i("MOVL_XAR45_IMM", n=0, target="consts", rel=False)
p.i("MOVL_ACC_LOC", L=a.ind(4, 4))                      # TEST_FAIL 0xAAAA
p.i("CMP_LOC_IMM", L=a.direct(0x10), C=0x1001)          # IPC_CMD_READ_MEM
p.i("SB", K="NEQ", target="resp")
p.i("CMP_LOC_IMM", L=a.direct(0x18), C=0)
p.i("SB", K="NEQ", target="resp")
p.i("MOVL_ACC_LOC", L=a.ind(4, 2))                      # TEST_PASS 0x5555
p.label("resp")
p.i("MOVL_LOC_ACC", L=a.direct(0x1C))
p.i("MOVW_DP_IMM", C=DP_IPC)
p.i("MOVL_LOC_ACC", L=a.direct(0x16))                   # IPC_sendResponse
p.i("MOV_LOC_IMM", L=a.direct(ACK), C=0x0001)           # IPC_ackFlagRtoL(FLAG0)
p.i("MOV_LOC_IMM", L=a.direct(SET), C=0x0002)           # flag 1 -> CPU1
p.i("MOVW_DP_IMM", C=DP_LS0)
p.i("INC_LOC", L=a.direct(0x1A))
p.i("MOVW_DP_IMM", C=DP_PIECTRL)
p.i("MOV_LOC_IMM", L=a.direct(0x21), C=0x0001)          # PIEACK group 1
restore_xar47(p)
p.i("NASP")
p.i("IRET")
if p.pc & 1:
    p.words([0])
p.label("consts")
for v in [0xFFFFFFFF, 0x5555, 0xAAAA]:
    p.words([v & 0xFFFF, v >> 16])
for label, text in (("m_ready", "CPU2: hazir"), ("m_ok", "CPU2: CPU1 komutu dogru"),
                    ("m_bad", "CPU2: CPU1 komutu hatali")):
    p.label(label)
    p.string(text + "\r\n")
write_out(p, "fw_m5_cpu2.inc", ["isr0", "puts", "consts"])
