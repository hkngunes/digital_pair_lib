#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Golden vectors for the FPU64 instructions -> vectors/fpu64_golden.txt (used by test_fpu64).

The expected results are computed here with exact rational arithmetic (fractions.Fraction)
and an explicit IEEE 754 rounding routine (round to nearest even / toward zero), not with
the C++ model and not with the host FPU. Model rules applied on top of IEEE 754 (see
DOGRULAMA_NOTLARI.md A-F1/A-F2/A-F8): denormal inputs count as zero, a denormal result
becomes signed zero with LUF=1, a result that rounds to infinity from finite inputs sets
LVF=1 (round-toward-zero gives the largest finite value instead and no LVF).

Line format (hex):  words | stf_in | R0 R1 R2 (64 bit each) | R0_expected | stf_mask stf_expected
The instruction always reads R1/R2 (or R0 for MAXF64/MINF64/CMPF64) and writes R0 or R0H.
"""
import os
import random
import struct
import sys
from fractions import Fraction

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "tools"))
import asm28 as a  # noqa: E402

LVF, LUF, NF, ZF, RND32, RND64 = 0x01, 0x02, 0x04, 0x08, 0x200, 0x400
R0_INIT = 0x5A5A5A5A_A5A5A5A5
SIGN = 1 << 63


def bits_d(x): return struct.unpack("<Q", struct.pack("<d", x))[0]
def bits_f(x): return struct.unpack("<I", struct.pack("<f", x))[0]


def frac64(b):
    """Value of a double bit pattern (denormal -> 0). None for inf/NaN."""
    e = (b >> 52) & 0x7FF
    m = b & ((1 << 52) - 1)
    s = -1 if b >> 63 else 1
    if e == 0x7FF:
        return None
    if e == 0:
        return Fraction(0)
    return s * Fraction((1 << 52) | m, 1 << 52) * Fraction(2) ** (e - 1023)


def frac32(b):
    e = (b >> 23) & 0xFF
    m = b & ((1 << 23) - 1)
    s = -1 if b >> 31 else 1
    if e == 0xFF:
        return None
    if e == 0:
        return Fraction(0)
    return s * Fraction((1 << 23) | m, 1 << 23) * Fraction(2) ** (e - 127)


def rnd(q, p, emin, emax, nearest):
    """Round |q| > 0 to p significant bits. Returns (Fraction or 'inf', underflowed)."""
    a_ = abs(q)
    e = a_.numerator.bit_length() - a_.denominator.bit_length()
    if Fraction(2) ** e > a_:
        e -= 1
    ee = max(e, emin)
    ulp = Fraction(2) ** (ee - (p - 1))
    m = a_ / ulp
    mi = m.numerator // m.denominator
    rem = m - mi
    if nearest and (rem > Fraction(1, 2) or (rem == Fraction(1, 2) and mi & 1)):
        mi += 1
    v = mi * ulp
    maxf = (2 - Fraction(2) ** (1 - p)) * Fraction(2) ** emax
    if v > maxf:
        return ("inf" if nearest else maxf), False
    return v, v < Fraction(2) ** emin


def pack64(v, neg):
    if v == "inf":
        return (0x7FF << 52) | (SIGN if neg else 0)
    return bits_d(float(v)) | (SIGN if neg else 0)


def round64(q, nearest, zero_neg=False):
    """IEEE double from an exact value -> (bits, lvf, luf) with the model's rules."""
    if q == 0:
        return (SIGN if zero_neg else 0), False, False
    v, sub = rnd(q, 53, -1022, 1023, nearest)
    neg = q < 0
    if v == "inf":
        return pack64(v, neg), True, False
    if sub and v != 0:
        return (SIGN if neg else 0), False, True
    if v == 0:
        return (SIGN if neg else 0), False, False
    return pack64(v, neg), False, False


def round32(q, nearest):
    if q == 0:
        return 0
    v, sub = rnd(q, 24, -126, 127, nearest)
    neg = q < 0
    s = 0x80000000 if neg else 0
    if v == "inf":
        return 0x7F800000 | s
    if sub:
        return s
    return bits_f(float(v)) | s


def ftz(b):
    return b & SIGN if ((b >> 52) & 0x7FF) == 0 else b


lines = []


def emit(words, stf, r0, r1, r2, exp, mask, val):
    w = " ".join("%04x" % x for x in words)
    lines.append("%s | %03x | %016x %016x %016x | %016x | %03x %03x" % (w, stf, r0, r1, r2, exp, mask, val))


def arith(op, x, y, nearest):
    fx, fy = frac64(ftz(x)), frac64(ftz(y))
    if fx is None or fy is None:
        return None
    sx, sy = bool(ftz(x) >> 63), bool(ftz(y) >> 63)
    if op == "MPY":
        return round64(fx * fy, nearest, zero_neg=sx != sy)
    if op == "ADD":
        return round64(fx + fy, nearest, zero_neg=sx and sy)
    return round64(fx - fy, nearest, zero_neg=sx and not sy)   # SUB


def interesting(rng, n):
    vals = [bits_d(v) for v in (0.0, -0.0, 1.0, -1.0, 3.0, 0.1, -0.3, 1e300, -1e300, 1e-300, 2.0 ** -1022,
                                1.7976931348623157e308, 1 + 2.0 ** -52, 2.0 ** 52 + 0.5, 1e15 + 0.3)]
    vals += [0x0000000000000001, 0x800FFFFFFFFFFFFF]     # denormals (input -> 0)
    for _ in range(n):
        e = rng.choice([rng.randint(-60, 60), rng.randint(-1022, 1023), rng.randint(-40, 40)])
        vals.append(bits_d(rng.uniform(1, 2) * 2.0 ** e * rng.choice([1, -1])))
    return vals


def main():
    rng = random.Random(28388)
    vals = interesting(rng, 40)
    # three-operand arithmetic, both rounding modes
    for key, op in (("D_MPYF64", "MPY"), ("D_ADDF64", "ADD"), ("D_SUBF64", "SUB")):
        words = a.encode(key, a=0, b=1, c=2)
        for k in range(70):
            x, y = rng.choice(vals), rng.choice(vals)
            if op == "ADD" and k % 4 == 0:                   # near-cancellation / ties
                y = bits_d(-struct.unpack("<d", struct.pack("<Q", x))[0] * (1 + 2.0 ** -52)) if frac64(x) else y
            for nearest in (True, False):
                r = arith(op, x, y, nearest)
                if r is None:
                    continue
                bits, lvf, luf = r
                emit(words, RND64 if nearest else 0, R0_INIT, x, y, bits, LVF | LUF,
                     (LVF if lvf else 0) | (LUF if luf else 0))
    # ties to even: 1 + 2^-53 (exact tie), 1 + 3*2^-53
    for y in (2.0 ** -53, 3 * 2.0 ** -53, -(2.0 ** -54)):
        for nearest in (True, False):
            bits, lvf, luf = arith("ADD", bits_d(1.0), bits_d(y), nearest)
            emit(a.encode("D_ADDF64", a=0, b=1, c=2), RND64 if nearest else 0, R0_INIT, bits_d(1.0), bits_d(y),
                 bits, LVF | LUF, 0)
    # #16F immediate forms: Ra = Rb op #imm, SUBF64 Ra = #imm - Rb
    for key, op in (("D_MPYF64_IMM", "MPY"), ("D_ADDF64_IMM", "ADD"), ("D_SUBF64_IMM", "SUB")):
        for imm in (0x4040, 0xBFC0, 0x3DCD, 0x7F00):
            x = rng.choice(vals)
            immd = bits_d(struct.unpack("<f", struct.pack("<I", imm << 16))[0])
            r = arith(op, immd, x, True) if op == "SUB" else arith(op, x, immd, True)
            if r is None:
                continue
            emit(a.encode(key, a=0, b=1, C=imm), RND64, R0_INIT, x, 0, r[0], LVF | LUF,
                 (LVF if r[1] else 0) | (LUF if r[2] else 0))
    # reciprocal estimate (model: correctly rounded)
    for x in vals[:30]:
        fx = frac64(ftz(x))
        if fx is None:
            continue
        if fx == 0:
            exp, lvf, luf = 0x7FF0000000000000 | (ftz(x) & SIGN), True, False
        else:
            exp, lvf, luf = round64(1 / fx, True)
        emit(a.encode("D_EINVF64", a=0, b=1), RND64, R0_INIT, x, 0, exp, LVF | LUF,
             (LVF if lvf else 0) | (LUF if luf else 0))
    # conversions to integers (truncate, saturate)
    ints = vals + [bits_d(v) for v in (2147483647.9, 2147483648.0, -2147483649.0, 4294967295.5, 4294967296.0,
                                      -0.9, 9.3e18, -9.3e18, 1.9e19, 2.0 ** 63, -(2.0 ** 63))]
    for x in ints:
        fx = frac64(ftz(x))
        if fx is None:
            continue
        t = int(fx)                                           # truncates toward zero
        i32 = max(-2 ** 31, min(2 ** 31 - 1, t)) & 0xFFFFFFFF
        u32 = max(0, min(2 ** 32 - 1, t))
        i64 = max(-2 ** 63, min(2 ** 63 - 1, t)) & (2 ** 64 - 1)
        u64 = max(0, min(2 ** 64 - 1, t))
        emit(a.encode("D_F64TOI32", a=0, b=1), 0, R0_INIT, x, 0, (i32 << 32) | (R0_INIT & 0xFFFFFFFF), 0, 0)
        emit(a.encode("D_F64TOUI32", a=0, b=1), 0, R0_INIT, x, 0, (u32 << 32) | (R0_INIT & 0xFFFFFFFF), 0, 0)
        emit(a.encode("D_F64TOI64", a=0, b=1), 0, R0_INIT, x, 0, i64, 0, 0)
        emit(a.encode("D_F64TOUI64", a=0, b=1), 0, R0_INIT, x, 0, u64, 0, 0)
    # integer -> double
    for v in (0, 1, -1, 7, 2 ** 31 - 1, -2 ** 31, 0xFFFFFFFF, 2 ** 53 + 1, 2 ** 63 - 1, -2 ** 63, 2 ** 64 - 1,
              2 ** 62 + 2 ** 9 + 1, -(2 ** 62 + 2 ** 10 + 2 ** 9)):
        for nearest in (True, False):
            stf = RND64 if nearest else 0
            if -2 ** 31 <= v < 2 ** 31:
                emit(a.encode("D_I32TOF64", a=0, b=1), stf, R0_INIT, (v & 0xFFFFFFFF) << 32, 0,
                     round64(Fraction(v), nearest)[0], 0, 0)
            if 0 <= v < 2 ** 32:
                emit(a.encode("D_UI32TOF64", a=0, b=1), stf, R0_INIT, v << 32, 0, round64(Fraction(v), nearest)[0], 0, 0)
            if -2 ** 63 <= v < 2 ** 63:
                emit(a.encode("D_I64TOF64", a=0, b=1), stf, R0_INIT, v & (2 ** 64 - 1), 0,
                     round64(Fraction(v), nearest)[0], 0, 0)
            if 0 <= v < 2 ** 64:
                emit(a.encode("D_UI64TOF64", a=0, b=1), stf, R0_INIT, v, 0, round64(Fraction(v), nearest)[0], 0, 0)
    # double <-> single
    for x in vals + [bits_d(v) for v in (1 + 2.0 ** -24, 1 + 3 * 2.0 ** -24, 3.4028235677973366e38, 1e-40)]:
        fx = frac64(ftz(x))
        if fx is None:
            continue
        for nearest in (True, False):
            r32 = round32(fx, nearest) if fx != 0 else ((ftz(x) >> 32) & 0x80000000)
            emit(a.encode("D_F64TOF32", a=0, b=1), RND32 if nearest else 0, R0_INIT, x, 0,
                 (r32 << 32) | (R0_INIT & 0xFFFFFFFF), 0, 0)
    for f in (0.0, -0.0, 1.5, -3.25e-20, 3.4e38, 1e-40, 1.1754943508222875e-38):
        b32 = bits_f(f)
        fx = frac32(b32)
        exp = bits_d(float(fx)) if fx != 0 else (b32 & 0x80000000) << 32
        z = ((exp >> 52) & 0x7FF) == 0
        emit(a.encode("D_F32TOF64", a=0, b=1), 0, R0_INIT, b32 << 32, 0, exp, ZF | NF,
             (ZF if z else 0) | (NF if (exp >> 63 and not z) else 0))
    # FRACF64, ABSF64, NEGF64 (UNCF)
    for x in vals:
        fx = frac64(ftz(x))
        if fx is None:
            continue
        m = abs(fx)
        fr = m - (m.numerator // m.denominator)
        neg = bool(ftz(x) >> 63)
        emit(a.encode("D_FRACF64", a=0, b=1), 0, R0_INIT, x, 0, (bits_d(float(fr)) | (SIGN if neg else 0)), 0, 0)
        ab = ftz(x) & ~SIGN
        emit(a.encode("D_ABSF64", a=0, b=1), 0, R0_INIT, x, 0, ab, ZF | NF, ZF if fx == 0 else 0)
        ng = ftz(x) ^ SIGN
        emit(a.encode("D_NEGF64", a=0, b=1, K=15), 0, R0_INIT, x, 0, ng, ZF | NF,
             ZF if fx == 0 else (NF if ng >> 63 else 0))
    # compare / max / min (R0 against R2)
    for k in range(60):
        x, y = rng.choice(vals), rng.choice(vals)
        if k % 6 == 0:
            y = x
        fx, fy = frac64(ftz(x)), frac64(ftz(y))
        if fx is None or fy is None:
            continue
        fl = (ZF if fx == fy else 0) | (NF if fx < fy else 0)
        emit(a.encode("D_CMPF64", a=0, b=2), 0, x, 0, y, x, ZF | NF, fl)
        mx = y if fx < fy else x
        mn = y if fx > fy else x
        emit(a.encode("D_MAXF64", a=0, b=2), 0, x, 0, y, ftz(mx) if frac64(ftz(mx)) == 0 and mx & ((1 << 52) - 1) else mx, ZF | NF, fl)
        emit(a.encode("D_MINF64", a=0, b=2), 0, x, 0, y, ftz(mn) if frac64(ftz(mn)) == 0 and mn & ((1 << 52) - 1) else mn, ZF | NF, fl)
    out = os.path.join(HERE, "vectors", "fpu64_golden.txt")
    with open(out, "w") as f:
        f.write("# Generated by gen_fpu64_golden.py (exact rational reference, seed 28388) - do not edit.\n")
        f.write("# words | stf_in | R0 R1 R2 | R0 expected | stf mask, stf expected\n")
        f.write("\n".join(lines) + "\n")
    print("ok", len(lines), "vectors")


if __name__ == "__main__":
    main()
