#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Links functions from TI's C2000Ware f2838x driverlib (driverlib.lib, cl2000 EABI output)
into one block of C28x machine code -> ti_driverlib_code.inc (test input, used unchanged).

Usage: extract_ti_code.py <c2000ware>/driverlib/f2838x/driverlib/ccs/Release/driverlib.lib
The library is not in this repository (C2000Ware, BSD-3-Clause, github.com/TexasInstruments/
c2000ware-core-sdk). The output keeps TI's machine code word for word; only the call
targets (relocations) are filled in, as the TI linker would do.

What is linked: the functions named in ROOTS and everything they call. Calls to the C run-
time library (rts2800_fpu64_eabi.lib, not in C2000Ware) go to small stand-ins written here
(STUBS), placed after TI's code. Only the relocation type that these functions use is
handled (R_C28X 0x14: 22-bit absolute address of LCR); anything else stops the script.
"""
import os
import struct
import sys

BASE = 0x088000          # load/link address (word address): flash sector E (FLASH4)
ROOTS = ["SysCtl_setClock", "SysCtl_getClock", "SysCtl_setAuxClock", "SysCtl_getAuxClock"]
# __c28xabi_divf: float R0H = R0H / R1H. The model has TMU0: DIVF32 R0H,R0H,R1H ; LRETR
# (TMU result is IEEE single precision correctly rounded, like the RTS routine).
STUBS = {"__c28xabi_divf": [0xE274, 0x0040, 0x0006]}
R_C28X_LCR22 = 0x14


def ar_members(path):
    data = open(path, "rb").read()
    assert data[:8] == b"!<arch>\n", "not an ar archive"
    pos, names = 8, None
    while pos + 60 <= len(data):
        hdr = data[pos:pos + 60]
        name = hdr[:16].decode().strip()
        size = int(hdr[48:58].decode().strip())
        body = data[pos + 60:pos + 60 + size]
        pos += 60 + size + (size & 1)
        if name == "//":
            names = body
            continue
        if name == "/" or name == "/SYM64/":
            continue
        if name.startswith("/") and names is not None:
            off = int(name[1:])
            name = names[off:names.index(b"/\n", off)].decode()
        yield name.rstrip("/"), body


class Obj:
    def __init__(self, name, d):
        self.name, self.d = name, d
        assert d[:4] == b"\x7fELF" and d[4] == 1 and d[5] == 1, name
        shoff, = struct.unpack_from("<I", d, 0x20)
        shentsize, shnum, shstrndx = struct.unpack_from("<HHH", d, 0x2E)
        self.sh = [struct.unpack_from("<IIIIIIIIII", d, shoff + i * shentsize) for i in range(shnum)]
        strtab = self.sh[shstrndx]
        self.secname = [self.cstr(strtab[4] + s[0]) for s in self.sh]
        self.syms = []
        for i, s in enumerate(self.sh):
            if s[1] == 2:   # SYMTAB
                link = self.sh[s[6]]
                for k in range(s[5] // 16):
                    nm, val, size, info, other, shndx = struct.unpack_from("<IIIBBH", d, s[4] + 16 * k)
                    self.syms.append((self.cstr(link[4] + nm), val, size, info, shndx))

    def cstr(self, off):
        e = self.d.index(b"\0", off)
        return self.d[off:e].decode()

    def words(self, idx):
        s = self.sh[idx]
        raw = self.d[s[4]:s[4] + s[5]]
        return list(struct.unpack("<%dH" % (len(raw) // 2), raw))

    def rels(self, idx):
        out = []
        for i, s in enumerate(self.sh):
            if s[1] == 9 and s[7] == idx:   # SHT_REL for this section
                for k in range(s[5] // 8):
                    off, info = struct.unpack_from("<II", self.d, s[4] + 8 * k)
                    nm, val, size, sinfo, shndx = self.syms[info >> 8]
                    # a symbol defined in this object (static functions too) is resolved
                    # here, anything else by its global name
                    local = (self.name, nm) if 0 < shndx < len(self.sh) and (sinfo & 0xF) == 2 else None
                    out.append((off, info & 0xFF, local or nm))
        return out


def keyname(key):
    return key[1] if isinstance(key, tuple) else key


def main():
    lib = sys.argv[1]
    defs = {}   # global name or (object, local name) -> (obj, section index, value)
    for name, body in ar_members(lib):
        if not body.startswith(b"\x7fELF"):
            continue
        o = Obj(name, body)
        for nm, val, size, info, shndx in o.syms:
            if (info & 0xF) == 2 and 0 < shndx < len(o.sh):   # FUNC
                defs[(name, nm)] = (o, shndx, val)
                if (info >> 4) == 1:                          # GLOBAL
                    defs[nm] = (o, shndx, val)
    order, todo, seen = [], list(ROOTS), set()
    while todo:
        fn = todo.pop(0)
        if fn in seen or fn in STUBS:
            continue
        seen.add(fn)
        if fn not in defs:
            sys.exit("undefined: " + fn)
        o, idx, val = defs[fn]
        assert val == 0, fn + ": function not at its section start"
        order.append(fn)
        for off, typ, target in o.rels(idx):
            if typ != R_C28X_LCR22:
                sys.exit("%s: relocation type 0x%x not handled" % (fn, typ))
            todo.append(target)
    addr, layout, code = BASE, {}, {}
    for fn in order:
        o, idx, _ = defs[fn]
        code[fn] = o.words(idx)
        layout[fn] = addr
        addr += len(code[fn])
    used_stubs = sorted({t for fn in order for _, _, t in defs[fn][0].rels(defs[fn][1]) if t in STUBS})
    for s in used_stubs:
        code[s] = list(STUBS[s])
        layout[s] = addr
        addr += len(code[s])
    for fn in order:
        o, idx, _ = defs[fn]
        w = code[fn]
        for off, typ, target in o.rels(idx):
            a = layout[target]
            assert (w[off] & 0xFFC0) == 0x7640, "%s+0x%x: not LCR #22" % (fn, off)
            w[off] = 0x7640 | (a >> 16)
            w[off + 1] = a & 0xFFFF
    words = []
    for fn in order + used_stubs:
        words += code[fn]
    out = os.path.join(os.path.dirname(os.path.abspath(__file__)), "ti_driverlib_code.inc")
    with open(out, "w") as f:
        f.write("// Generated by extract_ti_code.py - do not edit.\n")
        f.write("// Machine code from TI C2000Ware driverlib (f2838x, ccs/Release/driverlib.lib, built by TI with\n")
        f.write("// cl2000), copied unchanged; call targets filled in for the load address below.\n")
        f.write("// Copyright (c) Texas Instruments Incorporated, BSD-3-Clause (C2000Ware license).\n")
        f.write("// Stand-ins (not TI code): %s\n" % (", ".join(used_stubs) or "none"))
        f.write("static const uint32_t kTiCodeBase = 0x%06x;\n" % BASE)
        for fn in order + used_stubs:
            f.write("static const uint32_t k_%s = 0x%06x;   // %d words\n" % (keyname(fn), layout[fn], len(code[fn])))
        f.write("static const std::vector<uint16_t> kTiCode = {\n")
        for i in range(0, len(words), 10):
            f.write("    " + ", ".join("0x%04x" % x for x in words[i:i + 10]) + ",\n")
        f.write("};\n")
    print("%d words: %s" % (len(words), ", ".join("%s@0x%x" % (keyname(f), layout[f]) for f in order + used_stubs)))


if __name__ == "__main__":
    main()
