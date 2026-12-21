#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Tiny table-driven C28x encoder for tests (no syntax parser on purpose).

Every instruction is written as (KEY, fields) where KEY is a row of src/opcodes.def and
fields fill the pattern letters: L (loc field), A, n, m, S, B, K (condition), C (immediate).
Branch targets are labels; the Program class resolves them in a second pass.
The encodings come from the same table the decoder uses; the table itself is checked
against TI dis2000 output (tests/vectors) and against cl2000 code from C2000Ware.
"""
import os
import re

HERE = os.path.dirname(os.path.abspath(__file__))
DEF = os.path.join(HERE, "..", "src", "opcodes.def")

COND = dict(NEQ=0, EQ=1, GT=2, GEQ=3, LT=4, LEQ=5, HI=6, HIS=7, C=7, LO=8, NC=8, LOS=9,
            NOV=10, OV=11, NTC=12, TC=13, NBIO=14, UNC=15)
MODE = dict(SXM=0x01, OVM=0x02, TC=0x04, C=0x08, INTM=0x10, DBGM=0x20, PAGE0=0x40, VMAP=0x80)


def load_table(path=DEF):
    t = {}
    rx = re.compile(r'^X\((\w+),\s*"([^"]+)",\s*(nullptr|"[^"]+")')
    for line in open(path):
        m = rx.match(line.strip())
        if m:
            w2 = None if m.group(3) == "nullptr" else m.group(3).strip('"')
            t[m.group(1)] = (m.group(2).replace(" ", ""), w2.replace(" ", "") if w2 else None)
    return t


TABLE = load_table()
TABLE.update(load_table(os.path.join(HERE, "..", "src", "fpu_opcodes.def")))
TABLE.update(load_table(os.path.join(HERE, "..", "src", "fpu64_opcodes.def")))


# loc field helpers (AMODE = 0)
def direct(off):            return off & 0x3F          # @off (DP relative)
def sp_minus(off):          return 0x40 | (off & 0x3F)  # *-SP[off]
def postinc(n):             return 0x80 | n             # *XARn++
def predec(n):              return 0x88 | n             # *--XARn
def ind(n, off=0):          return 0xC0 | ((off & 7) << 3) | n   # *+XARn[off]
SP_INC = 0xBD                                            # *SP++
SP_DEC = 0xBE                                            # *--SP
REG = dict(AH=0xA8, AL=0xA9, PH=0xAA, PL=0xAB, TH=0xAC, SP=0xAD,
           **{f"AR{i}": 0xA0 + i for i in range(8)})


def encode(key, **f):
    w1p, w2p = TABLE[key]
    pat = w1p + (w2p or "")
    counts = {}
    for ch in pat:
        if ch not in "01x":
            counts[ch] = counts.get(ch, 0) + 1
    used = {k: 0 for k in counts}
    bits = []
    for ch in pat:
        if ch in "01":
            bits.append(int(ch))
        elif ch == "x":
            bits.append(0)
        else:
            v = f.get(ch, 0)
            if ch == "K" and isinstance(v, str):
                v = COND[v]
            n = counts[ch]
            i = used[ch]
            used[ch] += 1
            bits.append((v >> (n - 1 - i)) & 1)
    words = []
    for i in range(0, len(bits), 16):
        w = 0
        for b in bits[i:i + 16]:
            w = (w << 1) | b
        words.append(w)
    return words


class Program:
    def __init__(self, base):
        self.base = base
        self.items = []      # (addr, key, fields, label_field, label, kind)
        self.labels = {}
        self.pc = base

    def label(self, name):
        self.labels[name] = self.pc

    def i(self, key, target=None, rel=True, **f):
        n = len(encode(key, **{k: (v if not isinstance(v, str) or k == "K" else 0) for k, v in f.items()}))
        self.items.append((self.pc, key, f, target, rel))
        self.pc += n
        return self

    def words(self, ws):
        self.items.append((self.pc, None, list(ws), None, None))
        self.pc += len(ws)

    def string(self, s):
        self.words([ord(c) for c in s] + [0])

    def assemble(self):
        out = []
        for addr, key, f, target, rel in self.items:
            if key is None:
                out.extend(f)
                continue
            f = dict(f)
            if target is not None:
                t = self.labels[target]
                f["C"] = ((t - addr) if rel else t)
                if key in ("SB", "SBF_EQ"):
                    f["C"] &= 0xFF
                elif rel:
                    f["C"] &= 0xFFFF
            out.extend(encode(key, **f))
        return out
