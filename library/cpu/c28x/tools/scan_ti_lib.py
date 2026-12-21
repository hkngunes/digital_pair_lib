#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Decode every executable section of a C28x EABI library (.lib = ar archive of ELF objects)
with c28x_dis and report how many instructions decode, which are undefined and which FPU64
instructions occur.

Usage: scan_ti_lib.py <path/to/c28x_dis> <library.lib> [--fpu64]

Only run it on libraries whose license allows disassembly (for example C2000Ware driverlib,
BSD-3-Clause). Several TI libraries (TI TSPA) forbid it; see DOGRULAMA_NOTLARI.md.
"""
import collections
import os
import struct
import subprocess
import sys
import tempfile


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
        if name in ("/", "/SYM64/"):
            continue
        if name.startswith("/") and names is not None:
            off = int(name[1:])
            name = names[off:names.index(b"/\n", off)].decode()
        yield name.rstrip("/"), body


def exec_sections(d):
    if d[:4] != b"\x7fELF":
        return
    shoff, = struct.unpack_from("<I", d, 0x20)
    shentsize, shnum = struct.unpack_from("<HH", d, 0x2E)
    for i in range(shnum):
        s = struct.unpack_from("<IIIIIIIIII", d, shoff + i * shentsize)
        if s[1] == 1 and (s[2] & 4) and s[5]:          # PROGBITS + EXECINSTR
            yield d[s[4]:s[4] + s[5]]


def main():
    dis, lib = sys.argv[1], sys.argv[2]
    flags = ["--fpu64"] if "--fpu64" in sys.argv[3:] else []
    mn, undef = collections.Counter(), collections.Counter()
    nsec = nins = 0
    for _, body in ar_members(lib):
        for data in exec_sections(body):
            nsec += 1
            with tempfile.NamedTemporaryFile(suffix=".bin", delete=False) as f:
                f.write(data)
            out = subprocess.run([dis] + flags + [f.name], capture_output=True, text=True).stdout
            os.unlink(f.name)
            for line in out.splitlines():
                parts = line.split("\t")
                if len(parts) < 3:
                    continue
                nins += 1
                t = parts[2].strip()
                if t.startswith(".word"):
                    undef[t] += 1
                mn[t.split()[0] if t else ""] += 1
    print("%d sections, %d instructions, %d undefined" % (nsec, nins, sum(undef.values())))
    f64 = {k: v for k, v in mn.items() if "F64" in k or k in ("MOV64", "MOVDD32", "MOVIX")}
    print("FPU64 instructions:", dict(sorted(f64.items())) or "none")
    if undef:
        print("undefined (most frequent):", undef.most_common(15))


if __name__ == "__main__":
    main()
