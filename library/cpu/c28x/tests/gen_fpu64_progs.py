#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Encodes the small FPU64 programs used by test_fpu64.cpp -> fpu64_progs.inc (tools/asm28.py).

Data layout used by the tests: x[] doubles at 0x9000, y[] at 0x9100, results at 0x9200
(4 words per double, low word first, like TI's compiler)."""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "tools"))
import asm28 as a  # noqa: E402

BASE = 0x8000
progs = {}


def setflg(flag, val):
    return dict(C=(flag >> 5) << 16 | (flag & 0x1F) << 11 | val)


RNDF64 = 0x400


def prog(name, build):
    p = a.Program(BASE)
    build(p)
    p.i("ESTOP0")
    progs[name] = (p.assemble(), dict(p.labels))


def ptrs(p):
    p.i("MOVL_XAR0123_IMM", n=2, C=0x9200)          # XAR2 -> results
    p.i("MOVL_XAR45_IMM", n=0, C=0x9000)          # XAR4 -> x[]
    p.i("MOVL_XAR45_IMM", n=1, C=0x9100)          # XAR5 -> y[]


def ld64(p, r, ptr):                                  # Rr = *XARptr++ (double)
    p.i("D_MOV32_RAL_LOC", a=r, K=15, L=a.postinc(ptr))
    p.i("F_MOV32_RA_LOC", a=r, K=15, L=a.postinc(ptr))


def st64(p, r, ptr):                                  # *XARptr++ = Rr
    p.i("D_MOV32_LOC_RAL", a=r, L=a.postinc(ptr))
    p.i("F_MOV32_LOC_RA", a=r, L=a.postinc(ptr))


def dot(p):
    """s = sum x[i]*y[i], i = 0..3, with MACF64 || MOV32 (R3 += R2, R2 = R1*R0)."""
    ptrs(p)
    p.i("F_SETFLG", **setflg(RNDF64, RNDF64))
    p.i("D_ZERO", a=3)                                # R3 = 0 (64-bit form, A-F7)
    p.i("F_ZERO", a=2)                                # R2H = 0: a zero exponent reads as 0.0
    ld64(p, 0, 4)
    ld64(p, 1, 5)
    for _ in range(3):
        p.i("D_PMAC32_LDL", d=2, e=1, f=0, a=0, L=a.postinc(4))   # R3+=R2, R2=R1*R0 || R0L=x
        p.i("F_MOV32_RA_LOC", a=0, K=15, L=a.postinc(4))
        ld64(p, 1, 5)
    p.i("D_PMAC32_LDH", d=2, e=1, f=0, a=6, L=a.ind(4))          # last product, dummy load
    p.i("D_ADDF64", a=3, b=3, c=2)
    st64(p, 3, 2)


def newton_div(p):
    """r = x[0] / y[0] by EINVF64 and three Newton-Raphson steps in a RPTB block."""
    ptrs(p)
    p.i("F_SETFLG", **setflg(RNDF64, RNDF64))
    ld64(p, 0, 4)
    ld64(p, 1, 5)
    p.i("D_EINVF64", a=2, b=1)
    p.i("F_RPTB_IMM", C=(9 << 16) | 2)               # 9-word block, 2 + 1 times
    p.i("D_MPYF64", a=3, b=2, c=1)                   # R3 = Ye*B
    p.i("NOP_LOC", L=0)
    p.i("D_SUBF64_IMM", a=3, b=3, C=0x4000)          # R3 = 2.0 - R3
    p.i("NOP_LOC", L=0)
    p.i("D_MPYF64", a=2, b=2, c=3)                   # Ye = Ye*R3
    p.i("NOP_LOC", L=0)
    p.i("D_MPYF64", a=0, b=0, c=2)
    st64(p, 0, 2)


def moves(p):
    """MOVIX/MOVXI, MOVDD32 delay line (+4 words), F32DTOF64 (+2 words), F64TOF32, F32TOF64."""
    ptrs(p)
    p.i("F_MOVIZ", a=0, C=0x4004)                     # R0H = 0x40040000
    p.i("D_MOVIX_RAL", a=0, C=0x1234)                 # R0L = 0x1234xxxx
    p.i("D_MOVXI_RAL", a=0, C=0x5678)                 # R0L = 0x12345678
    st64(p, 0, 2)                                     # [0x9200] = R0
    p.i("D_MOVDD32_RAL", a=1, L=a.ind(4, 0))          # R1L = x0.L, [0x9004] = x0.L
    p.i("D_MOVDD32_RAH", a=1, L=a.ind(4, 2))          # R1H = x0.H, [0x9006] = x0.H
    st64(p, 1, 2)                                     # [0x9204] = R1
    p.i("D_F32DTOF64", a=2, L=a.ind(5, 0))           # R2 = (double)y-single, [0x9102] = [0x9100]
    st64(p, 2, 2)                                     # [0x9208] = R2
    p.i("D_F64TOF32", a=3, b=1)                       # R3H = (float)R1
    p.i("F_MOV32_LOC_RA", a=3, L=a.postinc(2))       # [0x920C] = R3H
    p.i("D_F32TOF64", a=4, b=3)
    st64(p, 4, 2)                                     # [0x920E] = (double)(float)x0


def cond(p):
    """CMPF64 + MOVST0 + conditional MOV64/NEGF64/MOV32 RaL, MAXF64||MOV64, MINF64||MOV64."""
    ptrs(p)
    ld64(p, 0, 4)                                     # R0 = x0
    ld64(p, 1, 4)                                     # R1 = x1
    ld64(p, 6, 4)                                     # R6 = x2 (tag value)
    p.i("D_CMPF64", a=0, b=1)                         # x0 vs x1
    p.i("F_MOVST0", C=0x14)                           # NF, ZF -> ST0.N, ST0.Z
    p.i("D_MOV64", a=2, b=0, K=2)                     # R2 = R0 if GT
    p.i("D_NEGF64", a=3, b=0, K=4)                    # R3 = -R0 if LT else R0
    p.i("D_MOV64", a=4, b=0, K=15)                    # R4 = R0 (flags)
    p.i("D_MAXF64_MOV", a=4, b=1, c=5, d=6)           # if R4 < R1: R4 = R1, R5 = R6
    p.i("D_MOV32_RAL_LOC", a=7, K=1, L=a.ind(4, 0))   # R7L = x3.L only if EQ (flags from MAXF64)
    st64(p, 2, 2)
    st64(p, 3, 2)
    st64(p, 4, 2)
    st64(p, 5, 2)
    st64(p, 7, 2)


def save_restore(p):
    """SAVE/RESTORE shadow R0H..R7H and STF only (SPRUHS1C 2.3.1); RnL keeps its value."""
    p.i("MOVL_XAR0123_IMM", n=2, C=0x9200)
    p.i("F_MOVIZ", a=1, C=0x3F80)                     # R1H = 1.0
    p.i("D_MOVXI_RAL", a=1, C=0x1111)                 # R1L = 0x00001111 (low half)
    p.i("F_SAVE", **setflg(RNDF64, RNDF64))           # shadow, then RND64 = 1
    p.i("F_MOVIZ", a=1, C=0x4000)                     # R1H = 2.0
    p.i("D_MOVXI_RAL", a=1, C=0x2222)
    p.i("F_MOV32_LOC_STF", L=a.postinc(2))           # [0x9200] = STF (RND64 set)
    p.i("F_RESTORE")
    st64(p, 1, 2)                                     # [0x9202] = R1 (R1H back to 1.0, R1L 0x2222)
    p.i("F_MOV32_LOC_STF", L=a.postinc(2))           # [0x9206] = STF after RESTORE


def fpu64_word(p):
    """One FPU64 instruction: with Config::fpu64 = false it is undefined (ITRAP)."""
    p.i("D_ADDF64", a=0, b=1, c=2)


for name, fn in (("dot", dot), ("newton_div", newton_div), ("moves", moves), ("cond", cond),
                 ("save_restore", save_restore), ("fpu64_word", fpu64_word)):
    prog(name, fn)

with open(os.path.join(HERE, "fpu64_progs.inc"), "w") as f:
    f.write("// Generated by gen_fpu64_progs.py - do not edit. All programs load at 0x%06x.\n" % BASE)
    for name, (words, labels) in progs.items():
        lab = ", ".join("%s=0x%06x" % kv for kv in labels.items())
        f.write("static const std::vector<uint16_t> F_%s = {  // %s\n    " % (name, lab or "-"))
        f.write(", ".join("0x%04x" % w for w in words) + "};\n")
print("ok", {k: len(v[0]) for k, v in progs.items()})
