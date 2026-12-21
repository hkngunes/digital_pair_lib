#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Builds the hand-encoded CPU1 test firmware for CPU1 + CM (flash 0x080000) -> fw_cpu1_cm.inc.
cl2000 is not available here, so the program is encoded with library/cpu/c28x/tools/asm28.py.
It follows C2000Ware's driverlib/f2838x/examples/c28x_cm/ipc/ipc_ex1_basic_c28x1.c (Device_init
clocks, Device_bootCM, IPC_sync, IPC_sendCommand), plus a command from the CM to CPU1 (the CM
program is fw_cm/main_cm.c).

TI's own machine code is called where the example calls driverlib:
  0x088000 SysCtl_setClock, 0x088169 SysCtl_setAuxClock (../../cpu1/tests/ti_driverlib_code.inc)
  0x090000 IPC_sendCommand / IPC_readCommand + IPC_Instance (../../c28x_dual/tests/ti_ipc_code.inc),
           here with ipcType IPC_CPU1_L_CM_R (1): IPC registers 0x5CE40, CMTOCPUXMSGRAM0 0x38000,
           address correction DIV2 (CM byte offset -> C28x word offset)
Calling convention as in ../../c28x_dual/tests/fw_dual.py.

CPU1 (results in LS0, 0x8000..):
  watchdog off, 0x8000..0x803F = 0, SysCtl_setClock -> 200 MHz (0x8001), SysCtl_setAuxClock(DEVICE_AUXSETCLOCK_CFG)
  -> AUXPLL 125 MHz, SysCtl_setCMClk(DIV_1, AUXPLL) (CMCLKCTL = 0): CMCLK 125 MHz,
  readData[0..9] = 0..9 (uint32) in the CPU1->CM message RAM 0x39000,
  Device_bootCM(BOOTMODE_BOOT_TO_FLASH_SECTOR0): BOOTMODE = 0x5A007D03, IPC flag 0,
    CMRESCTL = KEY | 0, wait CMRESCTL.RESETSTS,
  IPC_clearFlagLtoR(CPU1_L_CM_R, ALL), PIE INT11.10 (CM flag 1, INT_CMTOCPUXIPC1) -> isr_cm1, EINT,
  IPC_sync(FLAG31), IPC_sendCommand(CPU1_L_CM_R, FLAG0, addr corr, 0x1001, readData, 10)
    (0x8002 = return), IPC_waitForAck(FLAG0), IPC_getResponse -> 0x8004 (32 bit),
  wait for isr_cm1, SCI-A 115741 baud: "CPU1: CM yanit verdi" or "CPU1: CM hata",
  0x8000 = 0xC0DE, IDLE loop.
  isr_cm1: (ASP/NASP as a C ISR) IPC_readCommand(CPU1_L_CM_R, FLAG1) -> 0x8030/32/34 (command,
    addr, data; 0x8036 = return), checks the words at addr against 0x100 + i (errors 0x8038),
    CPU1TOCMIPCREPLY = 0x7777 (pass) / 0xAAAA, ACK flag 1, 0x803A += 1, PIEACK group 11.
"""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "..", "..", "cpu", "c28x", "tools"))
import asm28 as a  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
SETCLOCK = 0x088000
SETCLOCK_CFG = 0x90870020
SETAUXCLOCK = 0x088169
AUXCLOCK_CFG = 0x81850028      # DEVICE_AUXSETCLOCK_CFG, 25 MHz XTAL: IMULT 40, REFDIV 2, ODIV 4, /1, DCC0
SEND_CMD = 0x090000            # ti_ipc_code.inc
READ_CMD = 0x09002E
DP_IPCCM = 0x5CE40 >> 6
DP_LS0 = 0x8000 >> 6
DP_PIECTRL = 0x0CC0 >> 6       # PIECTRL 0x0CE0 = DP 0x33 offset 0x20
DP_CMCONF = 0x5DC00 >> 6
DP_CLKCFG = 0x5D200 >> 6
SET, CLR, ACK, STS, FLG = 0x04, 0x06, 0x00, 0x02, 0x08


def ipc_sync(p, tag):
    p.i("MOVW_DP_IMM", C=DP_IPCCM)
    p.i("MOV_LOC_IMM", L=a.direct(SET + 1), C=0x8000)   # SET flag 31
    p.label(tag)
    p.i("TBIT_LOC_BIT", L=a.direct(STS + 1), B=15)      # wait STS flag 31
    p.i("SB", K="NTC", target=tag)
    p.i("MOV_LOC_IMM", L=a.direct(ACK + 1), C=0x8000)   # ACK flag 31


p = a.Program(0x080000)
p.i("LB", target="main", rel=False)
p.label("main")
p.i("EALLOW")
p.i("MOVW_DP_IMM", C=0x7000 >> 6)
p.i("MOV_LOC_IMM", L=a.direct(0x29), C=0x0068)          # WDCR: WDDIS
p.i("EDIS")
p.i("SPM", S=1)                                         # SPM 0
# result area LS0 0x8000..0x803F = 0 (RAM keeps its contents over a reset; C start-up clears .bss)
p.i("MOVL_XAR45_IMM", n=1, C=0x8000)
p.i("MOVB_ACC_IMM", C=0)
p.i("MOVL_XAR0123_IMM", n=1, C=0x1F)
p.label("clr")
p.i("MOVL_LOC_ACC", L=a.postinc(5))
p.i("BANZ", n=1, target="clr")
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
p.i("MOV_LOC_IMM", L=a.direct(0x38), C=0x0000)          # CMCLKCTL: CMDIVSRCSEL = AUXPLL, CMCLKDIV = /1
p.i("EDIS")
# readData[i] = i (uint32) at 0x39000 (MSGRAM_CPU_TO_CM)
p.i("MOVL_XAR45_IMM", n=1, C=0x39000)
p.i("MOVB_ACC_IMM", C=0)
p.i("MOVL_XAR0123_IMM", n=1, C=9)
p.label("fill")
p.i("MOVL_LOC_ACC", L=a.postinc(5))
p.i("ADDB_ACC_IMM", C=1)
p.i("BANZ", n=1, target="fill")
# Device_bootCM(BOOTMODE_BOOT_TO_FLASH_SECTOR0)
p.i("MOVL_XAR45_IMM", n=0, target="consts", rel=False)
p.i("MOVW_DP_IMM", C=DP_IPCCM)
p.i("MOVL_ACC_LOC", L=a.ind(4, 4))                      # BOOT_KEY | CM_BOOT_FREQ_125MHZ | 0x03
p.i("MOVL_LOC_ACC", L=a.direct(0x22))                   # CPU1TOCMIPCBOOTMODE
p.i("MOVB_ACC_IMM", C=1)
p.i("MOVL_LOC_ACC", L=a.direct(SET))                    # IPC_setFlagLtoR(FLAG0)
p.i("EALLOW")
p.i("MOVW_DP_IMM", C=DP_CMCONF)
p.i("MOVL_ACC_LOC", L=a.ind(4, 6))                      # SYSCTL_REG_KEY, RESET = 0
p.i("MOVL_LOC_ACC", L=a.direct(0x00))                   # CMRESCTL
p.i("EDIS")
p.label("w_rst")
p.i("TBIT_LOC_BIT", L=a.direct(0x00), B=1)              # CMRESCTL.RESETSTS
p.i("SB", K="NTC", target="w_rst")
# IPC_clearFlagLtoR(IPC_CPU1_L_CM_R, ALL)
p.i("MOVW_DP_IMM", C=DP_IPCCM)
p.i("MOVL_XAR45_IMM", n=0, target="consts2", rel=False)
p.i("MOVL_ACC_LOC", L=a.ind(4, 0))                      # 0xFFFFFFFF
p.i("MOVL_LOC_ACC", L=a.direct(CLR))
# PIE: INT11.10 (INT_CMTOCPUXIPC1, vector 0x0EA2) -> isr_cm1
p.i("EALLOW")
p.i("MOVW_DP_IMM", C=0x0E80 >> 6)
p.i("MOVL_XAR45_IMM", n=1, target="isr_cm1", rel=False)
p.i("MOVL_LOC_XAR5", L=a.direct(0x22))
p.i("MOVW_DP_IMM", C=DP_PIECTRL)
p.i("MOV_LOC_IMM", L=a.direct(0x20), C=0x0001)          # ENPIE
p.i("MOV_LOC_IMM", L=a.direct(0x36), C=0x0200)          # PIEIER11.10
p.i("EDIS")
p.i("OR_IER_IMM", C=0x0400)                             # INT11
p.i("CLRC_MODE", C=a.MODE["INTM"])
ipc_sync(p, "w_sync")
# IPC_sendCommand(IPC_CPU1_L_CM_R, IPC_FLAG0, IPC_ADDR_CORRECTION_ENABLE, 0x1001, readData, 10)
p.i("ADDB_SP_IMM", C=6)
p.i("MOV_ACC_IMM_S", C=0x1001, S=0)
p.i("MOVL_LOC_ACC", L=a.sp_minus(2))                    # command
p.i("MOV_ACC_IMM_S", C=0x3900, S=4)
p.i("MOVL_LOC_ACC", L=a.sp_minus(4))                    # addr = readData (0x39000)
p.i("MOVB_ACC_IMM", C=10)
p.i("MOVL_LOC_ACC", L=a.sp_minus(6))                    # data = 10
p.i("MOVL_XAR45_IMM", n=0, C=1)                         # ipcType = IPC_CPU1_L_CM_R
p.i("MOVL_XAR45_IMM", n=1, C=1)                         # addrCorrEnable = true
p.i("MOVB_ACC_IMM", C=1)                                # IPC_FLAG0
p.i("LCR", C=SEND_CMD)
p.i("SUBB_SP_IMM", C=6)
p.i("MOVW_DP_IMM", C=DP_LS0)
p.i("MOV_LOC_AX", A=0, L=a.direct(2))
# IPC_waitForAck(FLAG0), IPC_getResponse
p.i("MOVW_DP_IMM", C=DP_IPCCM)
p.label("w_ack")
p.i("TBIT_LOC_BIT", L=a.direct(FLG), B=0)
p.i("SB", K="TC", target="w_ack")
p.i("MOVL_ACC_LOC", L=a.direct(0x16))                   # CMTOCPU1IPCREPLY
p.i("MOVW_DP_IMM", C=DP_LS0)
p.i("MOVL_LOC_ACC", L=a.direct(4))
# wait for the CM's command (isr_cm1)
p.label("w_cm")
p.i("CMP_LOC_IMM", L=a.direct(0x3A), C=0)
p.i("SB", K="EQ", target="w_cm")
# SCI-A (LSPCLK 50 MHz after SysCtl_setClock: BRR 53 = 115741 baud)
p.i("MOVL_XAR45_IMM", n=0, target="msg_ok", rel=False)
p.i("CMP_LOC_IMM", L=a.direct(4), C=0x5555)
p.i("SB", K="NEQ", target="bad")
p.i("CMP_LOC_IMM", L=a.direct(0x38), C=0)
p.i("SB", K="EQ", target="sci")
p.label("bad")
p.i("MOVL_XAR45_IMM", n=0, target="msg_bad", rel=False)
p.label("sci")
p.i("MOVW_DP_IMM", C=0x7200 >> 6)
p.i("MOV_LOC_IMM", L=a.direct(0x0), C=0x0007)
p.i("MOV_LOC_IMM", L=a.direct(0x1), C=0x0003)
p.i("MOV_LOC_IMM", L=a.direct(0x2), C=0x0000)
p.i("MOV_LOC_IMM", L=a.direct(0x3), C=53)
p.i("MOV_LOC_IMM", L=a.direct(0x1), C=0x0023)
p.label("next")
p.i("MOV_AX_LOC", A=0, L=a.postinc(4))
p.i("SB", K="EQ", target="done")
p.label("wait")
p.i("TBIT_LOC_BIT", L=a.direct(0x4), B=7)
p.i("SB", K="NTC", target="wait")
p.i("MOV_LOC_AX", A=0, L=a.direct(0x9))
p.i("SB", K="UNC", target="next")
p.label("done")
p.i("MOVW_DP_IMM", C=DP_LS0)
p.i("MOV_LOC_IMM", L=a.direct(0), C=0xC0DE)
p.label("idle")
p.i("IDLE")
p.i("SB", K="UNC", target="idle")
# ---- isr_cm1: command from the CM (IPC flag 1)
p.label("isr_cm1")
p.i("ASP")                                              # align SP like a C ISR (32-bit stack words)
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
p.i("MOVL_XAR1_LOC", L=0xA9)                            # XAR1 = @ACC
p.i("MOV_ACC_IMM_S", C=0x100, S=0)
p.label("chk")
p.i("CMPL_ACC_LOC", L=a.postinc(6))
p.i("SB", K="EQ", target="chk_ok")
p.i("INC_LOC", L=a.direct(0x38))
p.label("chk_ok")
p.i("ADDB_ACC_IMM", C=1)
p.i("BANZ", n=1, target="chk")
p.i("MOVL_XAR45_IMM", n=0, target="consts2", rel=False)
p.i("MOVL_ACC_LOC", L=a.ind(4, 4))                      # 0xAAAA
p.i("CMP_LOC_IMM", L=a.direct(0x30), C=0x3001)          # IPC_CMD_CM_DATA
p.i("SB", K="NEQ", target="resp")
p.i("CMP_LOC_IMM", L=a.direct(0x38), C=0)
p.i("SB", K="NEQ", target="resp")
p.i("MOVL_ACC_LOC", L=a.ind(4, 2))                      # 0x7777
p.label("resp")
p.i("MOVW_DP_IMM", C=DP_IPCCM)
p.i("MOVL_LOC_ACC", L=a.direct(0x1E))                   # IPC_sendResponse: CPU1TOCMIPCREPLY
p.i("MOV_LOC_IMM", L=a.direct(ACK), C=0x0002)           # IPC_ackFlagRtoL(FLAG1)
p.i("MOVW_DP_IMM", C=DP_LS0)
p.i("INC_LOC", L=a.direct(0x3A))
p.i("MOVW_DP_IMM", C=DP_PIECTRL)
p.i("MOV_LOC_IMM", L=a.direct(0x21), C=0x0400)          # PIEACK group 11
p.i("NASP")
p.i("IRET")
if p.pc & 1:
    p.words([0])
p.label("consts")
for v in [SETCLOCK_CFG, AUXCLOCK_CFG, 0x5A007D03, 0xA5A50000]:   # *+XAR4[0..6]
    p.words([v & 0xFFFF, v >> 16])
p.label("consts2")
for v in [0xFFFFFFFF, 0x7777, 0xAAAA]:
    p.words([v & 0xFFFF, v >> 16])
p.label("msg_ok")
p.string("CPU1: CM yanit verdi\r\n")
p.label("msg_bad")
p.string("CPU1: CM hata\r\n")

words = p.assemble()
extra = ["isr_cm1", "consts", "consts2"]
with open(os.path.join(HERE, "fw_cpu1_cm.inc"), "w") as f:
    f.write("// Generated by fw_cpu1_cm.py - do not edit. Load address 0x080000.\n")
    f.write("// " + ", ".join("%s = 0x%06x" % (k, p.labels[k]) for k in extra) + "\n")
    for i in range(0, len(words), 8):
        f.write("  " + ", ".join("0x%04x" % w for w in words[i:i + 8]) + ",\n")
print("fw_cpu1_cm.inc: %d words, %s" % (len(words), ", ".join("%s=0x%06x" % (k, p.labels[k]) for k in extra)))
