#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Encodes the small programs used by test_core.cpp -> core_progs.inc (tools/asm28.py)."""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "tools"))
import asm28 as a  # noqa: E402

BASE = 0x8000
progs = {}


def prog(name, build):
    p = a.Program(BASE)
    build(p)
    p.i("ESTOP0")
    progs[name] = (p.assemble(), dict(p.labels))


def xar2(p):
    p.i("MOVL_XAR0123_IMM", n=2, C=0x9000)


prog("add_ovf", lambda p: (xar2(p), p.i("MOVL_ACC_LOC", L=a.ind(2)), p.i("ADDB_ACC_IMM", C=1)))
prog("add_sat", lambda p: (xar2(p), p.i("SETC_MODE", C=a.MODE["OVM"]), p.i("MOVL_ACC_LOC", L=a.ind(2)),
                           p.i("ADDB_ACC_IMM", C=1)))
prog("sub_borrow", lambda p: (p.i("MOVB_ACC_IMM", C=0), p.i("SUBB_ACC_IMM", C=1),
                              p.i("MOVL_XAR0123_IMM", n=3, C=0x9200), p.i("MOVL_LOC_ACC", L=a.ind(3)),
                              p.i("ADDB_ACC_IMM", C=1)))
prog("shift", lambda p: (p.i("SETC_MODE", C=a.MODE["SXM"]), p.i("MOV_ACC_IMM_S", S=4, C=0x8000),
                         p.i("MOVL_XAR0123_IMM", n=3, C=0x9200), p.i("MOVL_LOC_ACC", L=a.postinc(3)),
                         p.i("SFR_ACC_IMM", S=3), p.i("MOVL_LOC_ACC", L=a.postinc(3)),
                         p.i("LSL_ACC_IMM", S=7)))
prog("mpy", lambda p: (xar2(p), p.i("MOV_T_LOC", L=a.ind(2, 0)), p.i("MPY_ACC_T_LOC", L=a.ind(2, 1))))
prog("rpt_fill", lambda p: (p.i("MOVL_XAR0123_IMM", n=3, C=0x9100), p.i("MOVB_AX_IMM", A=0, C=0x55),
                            p.i("RPT_IMM", C=4), p.i("MOV_LOC_AX", A=0, L=a.postinc(3))))
prog("subcu", lambda p: (xar2(p), p.i("MOV_ACC_IMM_S", S=0, C=1000), p.i("RPT_IMM", C=15),
                         p.i("SUBCU_ACC_LOC", L=a.ind(2, 2))))


def call_banz(p):
    p.i("MOVL_XAR0123_IMM", n=1, C=4)
    p.i("MOVB_ACC_IMM", C=0)
    p.label("loop")
    p.i("ADDB_ACC_IMM", C=3)
    p.i("BANZ", n=1, target="loop")
    p.i("LCR", target="sub", rel=False)
    p.i("ESTOP0")
    p.label("sub")
    p.i("ADDB_ACC_IMM", C=100)
    p.i("LRETR")


prog("call_banz", call_banz)


def cmp_branch(p):
    xar2(p)
    p.i("MOVB_AX_IMM", A=0, C=5)
    p.i("CMP_AX_LOC", A=0, L=a.ind(2))      # 5 - (-3): signed GT, unsigned LO
    p.i("SB", K="GT", target="gt")
    p.i("MOVB_AX_IMM", A=1, C=2)
    p.i("ESTOP0")
    p.label("gt")
    p.i("MOVB_AX_IMM", A=1, C=1)
    p.i("SB", K="LO", target="lo")
    p.i("ESTOP0")
    p.label("lo")
    p.i("ADDB_AX_IMM", A=1, C=0x10)


prog("cmp_branch", cmp_branch)


def irq(p):
    p.i("OR_IER_IMM", C=0x0001)
    p.i("CLRC_MODE", C=a.MODE["INTM"])
    p.i("MOVB_ACC_IMM", C=7)
    p.label("spin")
    p.i("SB", K="UNC", target="spin")
    p.label("isr")
    p.i("MOVB_XAR6_IMM", C=0x42)            # XAR6 is not part of the automatic context
    p.i("MOVB_ACC_IMM", C=0x99)             # ACC is: IRET must restore 7
    p.i("IRET")


prog("irq", irq)


def fpu_basic(p):
    xar2(p)
    p.i("F_SETFLG", C=(0x200 >> 5) << 16 | (0x200 & 0x1F) << 11 | 0x200)   # RNDF32 = 1
    p.i("F_MOVIZ", a=0, C=0x4040)              # R0H = 3.0
    p.i("F_MOVIZ", a=1, C=0x3FC0)              # R1H = 1.5
    p.i("F_MPYF32", a=2, b=0, c=1)             # R2H = 4.5
    p.i("F_ADDF32", a=3, b=2, c=0)             # R3H = 7.5
    p.i("F_CMPF32", a=3, b=2)                  # 7.5 > 4.5: ZF = NF = 0
    p.i("F_MOVST0", C=0x14)                    # MOVST0 NF,ZF -> ST0.N, ST0.Z
    p.i("F_F32TOI16R", a=4, b=3)               # 8 (ties to even)
    p.i("F_F32TOI32", a=5, b=3)                # 7 (truncate)
    p.i("F_NEGF32", a=6, b=3, K=15)            # -7.5, UNCF updates NF
    p.i("F_SUBF32_IMM", a=7, b=0, C=0x4120)    # R7H = 10.0 - 3.0 = 7.0
    p.i("F_MOV32_LOC_RA", a=3, L=a.ind(2))     # [0x9000] = R3H


prog("fpu_basic", fpu_basic)


def rptb(p):
    p.i("MOVB_ACC_IMM", C=0)
    p.i("F_RPTB_IMM", C=(2 << 16) | 4)         # block of 2 words, 4 + 1 times
    p.i("ADDB_ACC_IMM", C=1)
    p.i("ADDB_ACC_IMM", C=2)


prog("rptb", rptb)


def dbg(p):
    """Debugger test: calls, recursion, RPT, IDLE, ESTOP0, an ISR."""
    p.i("OR_IER_IMM", C=0x0001)
    p.i("CLRC_MODE", C=a.MODE["INTM"])
    p.i("MOVB_ACC_IMM", C=0)
    p.i("MOVL_XAR0123_IMM", n=3, C=0x9100)
    p.label("call_f")
    p.i("LCR", target="f", rel=False)
    p.label("rpt")
    p.i("RPT_IMM", C=4)
    p.label("rpt_insn")
    p.i("MOV_LOC_AX", A=0, L=a.postinc(3))
    p.label("after_rpt")
    p.i("MOVL_XAR0123_IMM", n=2, C=3)
    p.label("call_rec")
    p.i("LCR", target="rec", rel=False)
    p.label("idle")
    p.i("IDLE")
    p.label("after_idle")
    p.i("ADDB_ACC_IMM", C=0x10)
    p.label("estop")
    p.i("ESTOP0")
    p.label("after_estop")
    p.i("ADDB_ACC_IMM", C=0x20)
    p.label("spin")
    p.i("SB", K="UNC", target="spin")
    p.label("f")
    p.i("ADDB_ACC_IMM", C=2)
    p.label("f_call_g")
    p.i("LCR", target="g", rel=False)
    p.label("f_ret")
    p.i("LRETR")
    p.label("f_end")
    p.label("g")
    p.i("ADDB_ACC_IMM", C=4)
    p.i("LRETR")
    p.label("rec")
    p.i("BANZ", n=2, target="down")
    p.i("LRETR")
    p.label("down")
    p.i("LCR", target="rec", rel=False)
    p.label("down_ret")
    p.i("ADDB_ACC_IMM", C=1)
    p.i("LRETR")
    p.label("isr")
    p.i("MOVB_XAR6_IMM", C=0x42)
    p.i("IRET")
    p.label("end")


prog("dbg", dbg)

with open(os.path.join(HERE, "core_progs.inc"), "w") as f:
    f.write("// Generated by gen_core_progs.py - do not edit. All programs load at 0x%06x.\n" % BASE)
    for name, (words, labels) in progs.items():
        lab = ", ".join("%s=0x%06x" % kv for kv in labels.items())
        f.write("static const std::vector<uint16_t> P_%s = {  // %s\n    " % (name, lab or "-"))
        f.write(", ".join("0x%04x" % w for w in words) + "};\n")
    for k, v in progs["dbg"][1].items():
        f.write("static const uint32_t L_%s = 0x%06x;\n" % (k, v))
print("ok", {k: len(v[0]) for k, v in progs.items()})
