# SPDX-License-Identifier: Apache-2.0
"""Address -> source line of an ELF file from its .debug_line section (DWARF 2, 3 and 4).

For the C28x (TI cl2000 .out, EABI): no objdump knows that processor, but the line table does not
depend on it. Python standard library only. rows() returns None when the file has no usable table."""
import struct


def _sections(d):
    if d[:4] != b"\x7fELF" or d[4] != 1 or d[5] != 1:
        return {}
    shoff, = struct.unpack_from("<I", d, 32)
    entsize, num, strndx = struct.unpack_from("<HHH", d, 46)
    if not shoff or not num or strndx >= num:
        return {}
    sh = [struct.unpack_from("<10I", d, shoff + i * entsize) for i in range(num)]
    st = sh[strndx]
    out = {}
    for s in sh:
        a = st[4] + s[0]
        name = d[a:d.index(b"\0", a)].decode("ascii", "replace")
        if s[1] != 8 and not (s[2] & 0x800):   # not NOBITS, not compressed
            out[name] = d[s[4]:s[4] + s[5]]
    return out


class _R:
    def __init__(self, d, p):
        self.d, self.p = d, p

    def u(self, n):
        v = int.from_bytes(self.d[self.p:self.p + n], "little")
        if self.p + n > len(self.d):
            raise ValueError("short .debug_line")
        self.p += n
        return v

    def s8(self):
        v = self.u(1)
        return v - 256 if v & 0x80 else v

    def uleb(self):
        v = sh = 0
        while True:
            b = self.u(1)
            v |= (b & 0x7F) << sh
            sh += 7
            if not b & 0x80:
                return v

    def sleb(self):
        v = sh = 0
        while True:
            b = self.u(1)
            v |= (b & 0x7F) << sh
            sh += 7
            if not b & 0x80:
                return v - (1 << sh) if b & 0x40 else v

    def cstr(self):
        e = self.d.index(b"\0", self.p)
        s = self.d[self.p:e].decode("utf-8", "replace")
        self.p = e + 1
        return s


def rows(path):
    """(sequences, files): sequences = [[(addr, file index, line), ..., (end addr, -1, 0)], ...]."""
    try:
        with open(path, "rb") as f:
            sec = _sections(f.read())
        d = sec.get(".debug_line")
        if not d:
            return None
        files, fidx, seqs, p = [], {}, [], 0
        while p + 10 < len(d):
            r = _R(d, p)
            n = r.u(4)
            if n >= 0xFFFFFFF0 or n == 0:
                break
            end = p + 4 + n
            ver = r.u(2)
            if 2 <= ver <= 4:
                _unit(_R(d[:end], r.p), ver, end, files, fidx, seqs)
            p = end
        return (seqs, files) if seqs else None
    except (OSError, ValueError, struct.error, IndexError):
        return None


def _unit(r, ver, end, files, fidx, seqs):
    hl = r.u(4)
    prog = r.p + hl
    min_len = r.u(1)
    if ver >= 4:
        r.u(1)                     # maximum operations per instruction (VLIW)
    r.u(1)                         # default_is_stmt
    line_base, line_range, op_base = r.s8(), r.u(1), r.u(1)
    oplen = [0] + [r.u(1) for _ in range(op_base - 1)]
    dirs = [""]
    while True:
        s = r.cstr()
        if not s:
            break
        dirs.append(s)
    names = [None]

    def add_file(name):
        di = r.uleb()
        r.uleb()
        r.uleb()
        absolute = name[:1] in "/\\" or name[1:2] == ":"
        full = name if absolute or not 0 < di < len(dirs) else dirs[di].rstrip("/\\") + "/" + name
        if full not in fidx:
            fidx[full] = len(files)
            files.append(full)
        names.append(fidx[full])

    while True:
        s = r.cstr()
        if not s:
            break
        add_file(s)
    r.p = prog
    addr, fil, line, seq = 0, 1, 1, []

    def emit():
        seq.append((addr, names[fil] if 0 < fil < len(names) else -1, line))

    while r.p < end:
        op = r.u(1)
        if op >= op_base:
            op -= op_base
            addr += (op // line_range) * min_len
            line += line_base + op % line_range
            emit()
        elif op == 0:
            n = r.uleb()
            nxt = r.p + n
            sub = r.u(1) if n else 0
            if sub == 1:                       # end of sequence
                seq.append((addr, -1, 0))
                if len(seq) > 1:
                    seqs.append(seq)
                addr, fil, line, seq = 0, 1, 1, []
            elif sub == 2:
                addr = r.u(n - 1)
            elif sub == 3:
                add_file(r.cstr())
            r.p = nxt
        elif op == 1:
            emit()
        elif op == 2:
            addr += r.uleb() * min_len
        elif op == 3:
            line += r.sleb()
        elif op == 4:
            fil = r.uleb()
        elif op == 8:
            addr += ((255 - op_base) // line_range) * min_len
        elif op == 9:
            addr += r.u(2)
        else:                                  # column, is_stmt, basic block ...: not needed
            for _ in range(oplen[op]):
                r.uleb()


def match(seqs, starts):
    """Fit the table to a word-addressed listing. starts = set of instruction addresses.
    The addresses are expected in words; a table in bytes, or with byte advances, is recognised by
    its rows falling on instruction starts. Returns {addr: (file, line)} for every instruction, or
    None when no reading fits (then no lines are shown rather than wrong ones)."""
    ways = (lambda s0, a: a, lambda s0, a: a // 2, lambda s0, a: s0 + (a - s0) // 2)
    order = sorted(starts)
    if not order:
        return None
    best, best_q = None, 0.0
    for way in ways:
        hit = tot = 0
        fitted = []
        for s in seqs:
            q = [(way(s[0][0], a), f, l) for a, f, l in s]
            if q[0][0] < order[0] or q[0][0] > order[-1]:
                continue                       # code that was not linked in (address 0)
            fitted.append(q)
            tot += len(q) - 1
            hit += sum(1 for a, f, l in q[:-1] if a in starts)
        if tot and hit / tot > best_q:
            best, best_q = fitted, hit / tot
    if best is None or best_q < 0.95:
        return None
    out = {}
    import bisect
    for q in best:
        q = sorted(q[:-1], key=lambda x: x[0]) + [q[-1]]    # stable: the last row of an address wins
        i, k = bisect.bisect_left(order, q[0][0]), 0
        while i < len(order) and order[i] < q[-1][0]:
            while k + 1 < len(q) - 1 and q[k + 1][0] <= order[i]:
                k += 1
            if q[k][1] >= 0 and q[k][2] > 0:
                out[order[i]] = (q[k][1], q[k][2])
            i += 1
    return out
