# SPDX-License-Identifier: Apache-2.0
"""Builds a small C28x program the way cl2000 delivers one, for the debugger tests: an ELF .out
with code and constants, a function that runs from RAM, symbols, and a DWARF 3 line table for
dbg.c next to it. cl2000 is not available here, so the code (library/cpu/c28x/tools/asm28.py), the
ELF and the line table are made by hand; addresses in the line table count words.

  python3 c28x_debug_fw.py FOLDER      writes FOLDER/cpu1/dbg.out and dbg.c"""
import os
import struct
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "cpu", "c28x", "tools"))
import asm28 as a  # noqa: E402

SRC = """// dbg.c: debugger test program (built by c28x_debug_fw.py)
int counter;
int last;

void add(int n) {
    counter += n;
}

void ramfunc(void) {
    last = counter;
}

int main(void) {
    disable_watchdog(); copy_ramfuncs();
    counter = 0;
    for (;;) {
        add(2);
        counter++;
        ramfunc();
    }
}
"""
FLASH, COUNTER, LAST, RAMFUNC = 0x080000, 0x9000, 0x9001, 0xA000
CONST = [0x761F, 0xFFFF, 0x0000, 0x7640]     # looks like code: must not be listed


class Prog(a.Program):
    def __init__(self, base):
        super().__init__(base)
        self.rows = []

    def line(self, n):
        self.rows.append((self.pc, n))


def program():
    r = Prog(RAMFUNC)
    r.label("ramfunc")
    r.line(10)
    r.i("MOVW_DP_IMM", C=COUNTER >> 6)
    r.i("MOV_AX_LOC", A=0, L=a.direct(COUNTER & 63))
    r.i("MOV_LOC_AX", A=0, L=a.direct(LAST & 63))
    r.line(11)
    r.i("LRETR")
    ram = r.assemble()

    p = Prog(FLASH)
    p.i("LB", target="main", rel=False)           # codestart, no line
    p.label("add")
    p.line(6)
    p.i("MOVW_DP_IMM", C=COUNTER >> 6)
    p.i("ADD_LOC_AX", A=0, L=a.direct(COUNTER & 63))
    p.line(7)
    p.i("LRETR")
    p.label("main")
    p.line(14)
    p.i("EALLOW")
    p.i("MOVW_DP_IMM", C=0x7000 >> 6)
    p.i("MOV_LOC_IMM", L=a.direct(0x29), C=0x0068)
    p.i("EDIS")
    p.i("MOVL_XAR7_IMM", target="load", rel=False)
    p.i("MOVL_XAR45_IMM", n=0, C=RAMFUNC)
    p.i("RPT_IMM", C=len(ram) - 1)
    p.i("PREAD_LOC_XAR7", L=a.postinc(4))
    p.line(15)
    p.i("MOVW_DP_IMM", C=COUNTER >> 6)
    p.i("MOV_LOC_IMM", L=a.direct(COUNTER & 63), C=0)
    p.label("loop")
    p.line(17)
    p.i("MOVB_AX_IMM", A=0, C=2)
    p.i("LCR", target="add", rel=False)
    p.label("ret_add")
    p.line(18)
    p.i("MOVW_DP_IMM", C=COUNTER >> 6)
    p.i("INC_LOC", L=a.direct(COUNTER & 63))
    p.line(19)
    p.i("LCR", C=RAMFUNC)
    p.line(16)
    p.i("SB", K="UNC", target="loop")
    p.label("end")
    p.label("const")
    p.pc += len(CONST)
    p.label("load")                                # load address of ramfunc
    p.pc -= len(CONST)
    return p, p.assemble(), r, ram


def uleb(v):
    o = b""
    while True:
        b, v = v & 0x7F, v >> 7
        o += bytes([b | (0x80 if v else 0)])
        if not v:
            return o


def sleb(v):
    o = b""
    while True:
        b, v = v & 0x7F, v >> 7
        done = (v == 0 and not b & 0x40) or (v == -1 and b & 0x40)
        o += bytes([b | (0 if done else 0x80)])
        if done:
            return o


def line_table(seqs):
    """DWARF 3 .debug_line: seqs = [(rows [(addr, line)], end addr)]."""
    prog = b""
    for rows, end in seqs:
        addr, line = rows[0][0], 1
        prog += b"\0" + uleb(5) + b"\2" + struct.pack("<I", addr)
        for x, n in rows:
            prog += b"\2" + uleb(x - addr) + b"\3" + sleb(n - line) + b"\1"
            addr, line = x, n
        prog += b"\2" + uleb(end - addr) + b"\0" + uleb(1) + b"\1"
    hdr = bytes([1, 1, 0xFB, 14, 13]) + bytes([0, 1, 1, 1, 1, 0, 0, 0, 1, 0, 0, 1])
    hdr += b"C:/work/proj\0" + b"\0" + b"dbg.c\0" + b"\1\0\0" + b"\0"
    body = struct.pack("<HI", 3, len(hdr)) + hdr + prog
    return struct.pack("<I", len(body)) + body


def words(ws):
    return b"".join(struct.pack("<H", w & 0xFFFF) for w in ws)


def build_elf(lines=True):
    p, text, r, ram = program()
    L = dict(p.labels)
    secs = [(".text", 1, 6, FLASH, words(text)), (".const", 1, 2, L["const"], words(CONST)),
            (".TI.ramfunc", 1, 6, RAMFUNC, words(ram))]
    seg = [(FLASH, FLASH, 0), (L["const"], L["const"], 1), (RAMFUNC, L["load"], 2)]    # run, load, section
    syms = [("add", L["add"], L["main"] - L["add"], 2, 1), ("main", L["main"], L["end"] - L["main"], 2, 1),
            ("ramfunc", RAMFUNC, len(ram), 2, 3), ("counter", COUNTER, 1, 1, 4), ("last", LAST, 1, 1, 4)]
    strtab, symtab = b"\0", b"\0" * 16
    for n, v, size, typ, shndx in syms:
        symtab += struct.pack("<IIIBBH", len(strtab), v, size * 2, 0x10 | typ, 0, shndx)
        strtab += n.encode() + b"\0"
    secs.append((".bss", 8, 3, COUNTER, b""))
    if lines:
        secs.append((".debug_line", 1, 0, 0, line_table([(p.rows, L["end"]), (r.rows, RAMFUNC + len(ram))])))
    nsym = len(secs) + 1
    secs += [(".symtab", 2, 0, 0, symtab), (".strtab", 3, 0, 0, strtab)]
    names = b"\0"
    name_at = []
    for n in [s[0] for s in secs] + [".shstrtab"]:
        name_at.append(len(names))
        names += n.encode() + b"\0"
    secs.append((".shstrtab", 3, 0, 0, names))
    off = 52 + 32 * len(seg)
    body, offs = b"", []
    for s in secs:
        offs.append(off + len(body))
        body += s[4] + b"\0" * (-len(s[4]) % 4)
    ph = b"".join(struct.pack("<8I", 1, offs[i], run, load, len(secs[i][4]), len(secs[i][4]), 5, 4) for run, load, i in seg)
    sh = b"\0" * 40
    for i, (n, typ, fl, ad, d) in enumerate(secs):
        link, ent = (nsym + 1, 16) if typ == 2 else (0, 0)
        sh += struct.pack("<10I", name_at[i], typ, fl, ad, offs[i], len(d) or 4 * (typ == 8), link, 0, 4, ent)
    eh = b"\x7fELF\1\1\1" + b"\0" * 9 + struct.pack("<HHIIIIIHHHHHH", 2, 141, 1, FLASH, 52, off + len(body), 0, 52, 32,
                                                   len(seg), 40, len(secs) + 1, len(secs))
    L.update(ramfunc=RAMFUNC, counter=COUNTER, last=LAST)
    return eh + ph + body + sh, L


def write(folder, lines=True):
    d = os.path.join(folder, "cpu1")
    os.makedirs(d, exist_ok=True)
    elf, labels = build_elf(lines)
    with open(os.path.join(d, "dbg.out"), "wb") as f:
        f.write(elf)
    with open(os.path.join(d, "dbg.c"), "w", encoding="utf-8") as f:
        f.write(SRC)
    return labels


if __name__ == "__main__":
    print({k: hex(v) for k, v in write(sys.argv[1]).items()})
