#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""dt_monitor: live monitor of a running digital twin (library/monitor/README.md).

Starts the simulator (dt_board_sim --monitor ...) as its own process, reads its shared memory
from this separate process (other CPU cores) and serves the monitor windows to the browser:
  /       single page (default): processor left, board top right, units bottom right
  /windows the three views as separate windows
  /board  board view (buttons and reset work, LEDs light)
  /cpu    processor view: package pins + the CPU model's monitor tool
  /units  every unit in its own tab (registers, signals, values, serial console, events)
  /debug  debugger: halt, step, breakpoints, source + disassembly, variables, memory

Python 3.8+ standard library only. Linux, WSL2 and macOS; Windows: see README.
  python3 library/monitor/gui/dt_monitor.py boards/ek_tm4c123gxl.yaml --flash boards/ek_tm4c123gxl/flash_demo
  python3 library/monitor/gui/dt_monitor.py --attach            # only watch an already running simulator
  python3 library/monitor/gui/dt_monitor.py ... --debug         # start under the debugger (halted at main)
"""
import argparse
import glob
import json
import mmap
import os
import queue
import re
import shutil
import signal
import struct
import subprocess
import sys
import threading
import time
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse, parse_qs

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import dwarf_lines  # noqa: E402
WEB = os.path.join(HERE, "web")
LIB = os.path.abspath(os.path.join(HERE, "..", ".."))           # library/
ROOT = os.path.abspath(os.path.join(LIB, ".."))                  # dijital-ikiz/

MAGIC = 0x4E4D5444
HDR = struct.Struct("<IIII IIII II dd d Q II III II III d Q II".replace(" ", ""))
HDR_FIELDS = ("magic version header_size total_size layout_off layout_len data_off data_len seq status "
              "sim_time_s wall_time_s rt_factor sample_count sim_pid valid_off cmd_off cmd_slots cmd_slot_size "
              "cmd_head cmd_tail ring_off ring_count ring_size speed monitor_ns layout_seq monitor_heartbeat").split()
OFF_CMD_HEAD = 92
OFF_HEARTBEAT = 132


def shm_default_path(name):
    if "/" in name or "\\" in name:
        return name
    if os.path.isdir("/dev/shm"):
        return os.path.join("/dev/shm", name)
    import tempfile
    return os.path.join(tempfile.gettempdir(), name)


# ---------------------------------------------------------------------------------------------
class Segment:
    """Reader of the simulator's shared memory (layout: library/monitor/include/dt/mon/shm.hpp)."""

    def __init__(self, path):
        self.path = path
        self.f = open(path, "r+b")
        self.mm = mmap.mmap(self.f.fileno(), 0)
        h = self.header()
        if h["magic"] != MAGIC:
            raise RuntimeError("not ready")
        self.h0 = h
        raw = self.mm[h["layout_off"]:h["layout_off"] + h["layout_len"]]
        self.layout = json.loads(raw.decode("utf-8"))
        self.keys, fmts = [], []
        self.channels = self.layout["channels"]
        self.unpackers = []
        for i, c in enumerate(self.channels):
            t = c["t"]
            self.keys.append(c["c"] + "." + c["n"])
            self.unpackers.append((c["o"], {"u32": "<I", "u64": "<Q", "f64": "<d"}[t], i))
        self.ring_pos = [None] * h["ring_count"]
        self.cmd_lock = threading.Lock()
        self.ino = os.fstat(self.f.fileno()).st_ino

    def header(self):
        return dict(zip(HDR_FIELDS, HDR.unpack_from(self.mm, 0)))

    def replaced(self):
        try:
            if os.stat(self.path).st_ino != self.ino or os.path.getsize(self.path) != self.h0["total_size"]:
                return True
            h = self.header()
            return h["magic"] != MAGIC or h["sim_pid"] != self.h0["sim_pid"]
        except (OSError, ValueError):
            return True

    def snapshot(self):
        """Consistent copy of the values (seqlock)."""
        h0 = self.h0
        for _ in range(50):
            s1 = struct.unpack_from("<I", self.mm, 32)[0]
            if s1 & 1:
                time.sleep(0.0002)
                continue
            data = self.mm[h0["data_off"]:h0["data_off"] + h0["data_len"]]
            valid = self.mm[h0["valid_off"]:h0["valid_off"] + len(self.channels)]
            hdr = self.header()
            if struct.unpack_from("<I", self.mm, 32)[0] == s1:
                vals = {}
                for (off, fmt, i), k in zip(self.unpackers, self.keys):
                    vals[k] = struct.unpack_from(fmt, data, off)[0] if valid[i] else None
                return hdr, vals
        return None, None

    def rings(self):
        """New text of every ring since the last call: {index: str}."""
        h = self.h0
        out = {}
        for i in range(h["ring_count"]):
            base = h["ring_off"] + i * (8 + h["ring_size"])
            w = struct.unpack_from("<Q", self.mm, base)[0]
            r = self.ring_pos[i]
            if r is None or w < r:          # first read, or a new simulator run reused the file
                r = max(0, w - h["ring_size"])
            if w == r:
                self.ring_pos[i] = w
                continue
            if w - r > h["ring_size"]:
                r = w - h["ring_size"]
            n = w - r
            start = r % h["ring_size"]
            first = min(n, h["ring_size"] - start)
            b = self.mm[base + 8 + start:base + 8 + start + first]
            if first < n:
                b += self.mm[base + 8:base + 8 + (n - first)]
            self.ring_pos[i] = w
            out[i] = b.decode("utf-8", "replace")
        return out

    def command(self, line):
        h = self.h0
        data = line.encode("utf-8")[:h["cmd_slot_size"] - 1] + b"\0"
        with self.cmd_lock:
            head = struct.unpack_from("<I", self.mm, OFF_CMD_HEAD)[0]
            tail = struct.unpack_from("<I", self.mm, 96)[0]
            if head - tail >= h["cmd_slots"]:
                return False
            off = h["cmd_off"] + (head % h["cmd_slots"]) * h["cmd_slot_size"]
            self.mm[off:off + len(data)] = data
            struct.pack_into("<I", self.mm, OFF_CMD_HEAD, (head + 1) & 0xFFFFFFFF)
        return True

    def close(self):
        try:
            self.mm.close()
            self.f.close()
        except Exception:
            pass


# ---------------------------------------------------------------------------------------------
def elf_symbols(path):
    """FUNC/OBJECT symbols of a 32-bit little-endian ELF: [[addr, size, name], ...] sorted."""
    try:
        with open(path, "rb") as f:
            d = f.read()
        if d[:4] != b"\x7fELF" or d[4] != 1:
            return []
        shoff, = struct.unpack_from("<I", d, 0x20)
        shentsize, shnum = struct.unpack_from("<HH", d, 0x2E)
        secs = [struct.unpack_from("<IIIIIIIIII", d, shoff + i * shentsize) for i in range(shnum)]
        out = []
        for s in secs:
            if s[1] != 2:  # SHT_SYMTAB
                continue
            strtab = secs[s[6]]
            for o in range(s[4], s[4] + s[5], 16):
                name, value, size, info = struct.unpack_from("<IIIB", d, o)
                if (info & 0xF) not in (1, 2) or not name:
                    continue
                nb = d[strtab[4] + name:d.index(b"\0", strtab[4] + name)]
                out.append([value & ~1 if (info & 0xF) == 2 else value, size, nb.decode("ascii", "replace")])
        out.sort()
        return out
    except Exception:
        return []


def elf_objects(path, ram_lo=0x20000000):
    """Global and static variables in RAM (OBJECT symbols, ram_lo-0x3FFFFFFF): [[addr, size, name], ...]."""
    try:
        with open(path, "rb") as f:
            d = f.read()
        if d[:4] != b"\x7fELF" or d[4] != 1:
            return []
        shoff, = struct.unpack_from("<I", d, 0x20)
        shentsize, shnum = struct.unpack_from("<HH", d, 0x2E)
        secs = [struct.unpack_from("<IIIIIIIIII", d, shoff + i * shentsize) for i in range(shnum)]
        out = []
        for s in secs:
            if s[1] != 2:
                continue
            strtab = secs[s[6]]
            for o in range(s[4], s[4] + s[5], 16):
                name, value, size, info = struct.unpack_from("<IIIB", d, o)
                if (info & 0xF) != 1 or not name or not (ram_lo <= value < 0x40000000) or not size:
                    continue
                nb = d[strtab[4] + name:d.index(b"\0", strtab[4] + name)]
                out.append([value, size, nb.decode("ascii", "replace")])
        out.sort()
        return out
    except Exception:
        return []


def find_objdump():
    """A disassembler that knows ARM: the Arm GNU toolchain's objdump, else LLVM's (any version)."""
    for n in ("arm-none-eabi-objdump",):
        p = shutil.which(n)
        if p:
            return p
    p = shutil.which("llvm-objdump")
    if p:
        return p
    for d in os.environ.get("PATH", "").split(os.pathsep):
        for c in sorted(glob.glob(os.path.join(d, "llvm-objdump-*")), reverse=True):
            if os.access(c, os.X_OK):
                return c
    return None


_LINE_LLVM = re.compile(r"^; (.+):(\d+)$")
_LINE_GNU = re.compile(r"^(\S.*?):(\d+)(?: \(discriminator \d+\))?$")
_FUNC = re.compile(r"^([0-9a-fA-F]+) <(.+)>:$")
_INSN = re.compile(r"^\s+([0-9a-fA-F]+):\s+(.*)$")
_RAW = re.compile(r"^((?:[0-9a-fA-F]{2} )+|[0-9a-fA-F]{4,8}(?: [0-9a-fA-F]{4})? )\s*")


def resolve_source(path, elf):
    """The source file named in the debug info, also when the ELF was built in another folder:
    the longest tail of its path found under dijital-ikiz/ or next to the ELF."""
    if os.path.isfile(path):
        return path
    parts = [x for x in re.split(r"[\\/]", path) if x and not x.endswith(":")]
    for k in range(len(parts)):
        for base in (ROOT, os.path.dirname(elf)):
            c = os.path.join(base, *parts[k:])
            if os.path.isfile(c):
                return c
    return None


_code_cache = {}


def code_listing(elf, ram_lo=0x20000000):
    """Disassembly with source lines of the flash ELF, for the debugger window (/api/code).
    insns: [addr, text, file index or -1, line, line_start]; line_start = first instruction of a
    run of instructions of one source line (what line stepping stops on)."""
    if not elf:
        return {"ok": False, "why": "Flash klasöründe .elf yok (yalnız .bin/.hex): kaynak ve sembol gösterilemez."}
    try:
        key = (elf, os.path.getmtime(elf))
    except OSError:
        return {"ok": False, "why": "ELF okunamadı: " + elf}
    if key in _code_cache:
        return _code_cache[key]
    tool = find_objdump()
    res = {"ok": False, "elf": elf, "tool": tool, "insns": [], "funcs": [], "files": [], "src": {},
           "vars": elf_objects(elf, ram_lo)}
    if not tool:
        res["why"] = ("Disassembler bulunamadı: arm-none-eabi-objdump ya da llvm-objdump gerekir "
                      "(Ubuntu: sudo apt install binutils-arm-none-eabi). Kesme noktası sembol adıyla yine konabilir.")
        _code_cache[key] = res
        return res
    try:
        out = subprocess.run([tool, "-d", "-l", "--no-show-raw-insn", elf], capture_output=True, text=True,
                             timeout=60).stdout
    except Exception as e:
        res["why"] = "%s çalışmadı: %s" % (tool, e)
        return res
    files, fidx = [], {}
    cur_file, cur_line, func = -1, 0, None
    prev_key = None
    for ln in out.splitlines():
        m = _FUNC.match(ln)
        if m:
            func = [int(m.group(1), 16), 0, m.group(2)]
            res["funcs"].append(func)
            cur_file, cur_line, prev_key = -1, 0, None
            continue
        m = _LINE_LLVM.match(ln) or (_LINE_GNU.match(ln) if not ln.startswith((" ", "\t", ";")) else None)
        if m and not _INSN.match(ln):
            path = m.group(1)
            if path not in fidx:
                fidx[path] = len(files)
                files.append(path)
            cur_file, cur_line = fidx[path], int(m.group(2))
            continue
        m = _INSN.match(ln)
        if m and func is not None:
            a = int(m.group(1), 16)
            text = m.group(2).replace("\t", " ").strip()
            text = _RAW.sub("", text, count=1) if text[:1] in "0123456789abcdef" and " " in text else text
            text = re.sub(r"\s+", " ", text)
            is_data = text.startswith(".")
            k = (cur_file, cur_line)
            start = (not is_data) and cur_file >= 0 and k != prev_key
            prev_key = k if not is_data else None
            res["insns"].append([a, text, -1 if is_data else cur_file, cur_line, 1 if start else 0])
            func[1] = a + 2 - func[0]
    shown, src = read_sources(files, elf)
    res.update(ok=True, files=shown, src=src)
    _code_cache[key] = res
    return res


def read_sources(files, elf):
    """(names to show, {file index: lines}) of the source files named in the debug info."""
    src, shown = {}, []
    for i, f in enumerate(files):
        r = resolve_source(f, elf)
        shown.append(os.path.relpath(r, ROOT) if r and r.startswith(ROOT) else (r or f))
        if r:
            try:
                with open(r, encoding="utf-8", errors="replace") as fh:
                    src[str(i)] = fh.read().splitlines()
            except OSError:
                pass
    return shown, src


# ---- processors with several cores (monitor.yaml debug: cores:), C28x ------------------------
C28X_EXTS = (".out", ".elf", ".hex", ".txt", ".s19", ".s28", ".s37", ".mot", ".srec", ".bin")


def newest_file(folder, exts):
    """The program file the C2000 model programs from a flash folder: the newest one."""
    best = None
    try:
        for n in os.listdir(folder):
            p = os.path.join(folder, n)
            if n[0] != "." and os.path.splitext(n)[1].lower() in exts and os.path.isfile(p):
                t = os.path.getmtime(p)
                if best is None or t > best[0]:
                    best = (t, p)
    except OSError:
        pass
    return best[1] if best else None


def find_arm_elf(folder):
    """An ARM ELF (.elf, .out, .axf) in a flash folder."""
    try:
        for n in sorted(os.listdir(folder)):
            p = os.path.join(folder, n)
            if n[0] == "." or os.path.splitext(n)[1].lower() not in (".elf", ".out", ".axf"):
                continue
            with open(p, "rb") as f:
                h = f.read(20)
            if h[:4] == b"\x7fELF" and h[18:20] == b"\x28\x00":
                return p
    except OSError:
        pass
    return None


def find_c28x_list(sim_exe):
    """The C28x lister (library/soc/c2000_common/tools/c28x_list.cpp), built with the simulator."""
    for d in (os.path.dirname(sim_exe) if sim_exe else None, os.path.join(ROOT, "build", "sim")):
        for n in ("c28x_list", "c28x_list.exe"):
            if d and os.path.isfile(os.path.join(d, n)):
                return os.path.join(d, n)
    return shutil.which("c28x_list")


def c28x_listing(path, fpu64, tool):
    """code_listing() of a C28x program file. Addresses count 16-bit words ("word": true). Source
    lines come from the ELF's line table, when it has one that fits the code."""
    res = {"ok": False, "word": True, "elf": path, "tool": tool, "insns": [], "funcs": [], "files": [], "src": {}, "vars": []}
    if not path:
        res["why"] = "Flash klasöründe program dosyası yok (.out, .hex, .bin ...)."
        return res
    if not tool:
        res["why"] = "c28x_list bulunamadı: simülatörü yeniden derleyin (README bölüm 1). Durulan yerin komutları yine gösterilir."
        return res
    try:
        key = (path, os.path.getmtime(path), fpu64, tool, os.path.getmtime(tool))
        if key in _code_cache:
            return _code_cache[key]
        p = subprocess.run([tool] + (["--fpu64"] if fpu64 else []) + [path], capture_output=True, text=True,
                           errors="replace", timeout=60)
    except (OSError, subprocess.SubprocessError) as e:
        res["why"] = "c28x_list çalışmadı: %s" % e
        return res
    if p.returncode:
        res["why"] = p.stderr.strip() or "c28x_list hata verdi"
        return res
    fmt = ""
    for ln in p.stdout.splitlines():
        f = ln.split(" ", 4)
        if f[0] == "I":
            text = ln.split(" ", 3)[3]
            res["insns"].append([int(f[1], 16), text, -1, 0, 0])
        elif f[0] == "S":
            a, n = int(f[1], 16), int(f[2], 16)
            if f[3] == "F":
                res["funcs"].append([a, n, f[4]])
            elif n and a < 0x80000:                 # RAM: below the flash
                res["vars"].append([a, n, f[4]])
        elif f[0] == "F":
            fmt = ln[2:]
    fn = res["funcs"]
    for i, x in enumerate(fn):                      # a label without a size reaches up to the next function
        if not x[1]:
            x[1] = (fn[i + 1][0] if i + 1 < len(fn) else x[0] + 1) - x[0]
    t = dwarf_lines.rows(path)
    if t is None:
        res["note"] = ("Dosyada satır bilgisi yok (cl2000 -g / --symdebug:dwarf ile derlenmiş EABI .out gerekir): "
                       "yalnız makine komutları.")
    else:
        m = dwarf_lines.match(t[0], {x[0] for x in res["insns"]})
        if m is None:
            res["note"] = "Dosyadaki satır bilgisi koda oturmadı: yanlış satır göstermemek için yalnız makine komutları."
        else:
            prev = None
            for x in res["insns"]:
                fl = m.get(x[0])
                if fl:
                    x[2], x[3], x[4] = fl[0], fl[1], 1 if fl != prev else 0
                prev = fl
            res["files"], res["src"] = read_sources(t[1], path)
            if not res["src"]:
                res["note"] = ("Satır bilgisi var ama kaynak dosyaları bulunamadı: onları flash klasörüne, .out'un yanına "
                               "kopyalayın.")
    if fmt != "TI ELF":
        res["note"] = (res.get("note", "") + " Bu biçim (%s) kod ile sabitleri ayırmaz: tablolar da komut gibi görünebilir." % fmt).strip()
    res["ok"] = True
    _code_cache[key] = res
    return res


def core_code(layout, core, sim_exe):
    """/api/code?core=NAME: the listing of one core of the board's processor."""
    cpu = ((layout.get("view") or {}).get("cpu_view") or {}).get("cpu")
    typ = next((c["type"] for c in layout["components"] if c["id"] == cpu), None)
    dbg = ((layout.get("contracts") or {}).get(typ) or {}).get("debug") or {}
    k = next((x for x in dbg.get("cores", []) if x["name"] == core), None)
    if k is None:
        return {"ok": False, "why": "Çekirdek yok: " + core}
    folder = os.path.join(layout.get("flash_dir", ""), k.get("flash", ""))
    if k.get("isa") == "c28x":
        return c28x_listing(newest_file(folder, C28X_EXTS), bool(k.get("fpu64")), find_c28x_list(sim_exe))
    return code_listing(find_arm_elf(folder), ram_lo=0x1FFF0000)


def find_elf(folder):
    try:
        for n in sorted(os.listdir(folder)):
            if n.endswith(".elf"):
                return os.path.join(folder, n)
    except OSError:
        pass
    return None


# ---------------------------------------------------------------------------------------------
class Hub:
    """Reads the segment at the sampling rate and fans the changes out to the browser windows."""

    def __init__(self, shm_path, rate):
        self.shm_path = shm_path
        self.rate = rate
        self.seg = None
        self.clients = set()
        self.lock = threading.Lock()
        self.values = {}
        self.header = {}
        self.ring_text = {}       # ring index -> recent text (kept for new windows)
        self.symbols = []
        self.gen = 0              # increments when a new simulator run (new layout) appears
        self.status = "waiting"
        self.sim = None           # SimProcess, set by main
        threading.Thread(target=self.loop, daemon=True).start()

    def broadcast(self, msg):
        data = json.dumps(msg, separators=(",", ":"))
        with self.lock:
            for q in list(self.clients):
                try:
                    q.put_nowait(data)
                except queue.Full:
                    pass

    def attach(self):
        try:
            seg = Segment(self.shm_path)
        except Exception:
            return False
        self.seg = seg
        self.values = {}
        self.ring_text = {}
        elf = find_elf(seg.layout.get("flash_dir", ""))
        self.symbols = elf_symbols(elf) if elf else []
        seg.layout["elf"] = elf
        self.gen += 1
        self.broadcast({"type": "layout", "gen": self.gen})
        return True

    def loop(self):
        period = 1.0 / max(1.0, self.rate)
        beat = 0
        while True:
            t0 = time.monotonic()
            try:
                if self.seg is None or self.seg.replaced():
                    if self.seg is not None:
                        self.seg.close()
                        self.seg = None
                        self.status = "waiting"
                    if not os.path.exists(self.shm_path) or not self.attach():
                        time.sleep(0.2)
                        continue
                seg = self.seg
                hdr, vals = seg.snapshot()
                if hdr is not None:
                    beat += 1
                    struct.pack_into("<I", seg.mm, OFF_HEARTBEAT, beat & 0xFFFFFFFF)
                    changed = {k: v for k, v in vals.items() if self.values.get(k, 0.5) != v}
                    self.values = vals
                    rings = seg.rings()
                    for i, t in rings.items():
                        self.ring_text[i] = (self.ring_text.get(i, "") + t)[-32768:]
                    st = ("finished" if hdr["status"] & 4 else "halted" if hdr["status"] & 8
                          else "paused" if hdr["status"] & 2 else "running")
                    if self.sim is not None and not self.sim.alive() and st != "finished":
                        st = "stopped"
                    self.status = st
                    self.header = {k: hdr[k] for k in ("sim_time_s", "wall_time_s", "rt_factor", "sample_count",
                                                       "speed", "monitor_ns", "sim_pid")}
                    self.header["status"] = st
                    if changed or rings or True:
                        self.broadcast({"type": "update", "h": self.header, "v": changed,
                                        "r": {str(k): v for k, v in rings.items()}})
            except Exception as e:  # keep the monitor alive whatever happens
                print("[dt_monitor] read error:", e, file=sys.stderr)
                time.sleep(0.5)
            time.sleep(max(0.0, period - (time.monotonic() - t0)))

    def full(self):
        if self.seg is None:
            return {"type": "full", "gen": self.gen, "layout": None, "status": self.status}
        return {"type": "full", "gen": self.gen, "layout": self.seg.layout, "h": self.header,
                "v": self.values, "rings": {str(k): v for k, v in self.ring_text.items()},
                "symbols": self.symbols, "status": self.status,
                "sim": self.sim.info() if self.sim else None}


# ---------------------------------------------------------------------------------------------
class SimProcess:
    """The simulator as a child process (restartable = power cycle)."""

    def __init__(self, cmd, cores, log_path, shm_path=None, debug=False):
        self.shm_path = shm_path
        self.base_cmd = cmd
        self.cmd = cmd
        self.debug = debug
        self.cores = cores
        self.log_path = log_path
        self.p = None
        self.log = None

    def start(self, debug=None):
        """(Re)start = power cycle. debug: True starts under the debugger (halted before the first
        instruction, dt_board_sim --debug-halt), False without, None as last time."""
        self.stop()
        if debug is not None:
            self.debug = debug
        self.cmd = self.base_cmd + (["--debug-halt"] if self.debug else [])
        if self.shm_path and os.path.exists(self.shm_path):
            try:
                os.remove(self.shm_path)          # the new run creates a new segment (new layout)
            except OSError:
                pass
        self.log = open(self.log_path, "ab")
        self.log.write(("\n==== " + time.strftime("%H:%M:%S") + " " + " ".join(self.cmd) + "\n").encode())
        self.log.flush()
        self.p = subprocess.Popen(self.cmd, stdout=self.log, stderr=subprocess.STDOUT, cwd=ROOT)
        if self.cores and hasattr(os, "sched_setaffinity"):
            try:
                os.sched_setaffinity(self.p.pid, self.cores)
            except OSError:
                pass

    def alive(self):
        return self.p is not None and self.p.poll() is None

    def stop(self):
        if self.p is not None and self.p.poll() is None:
            self.p.terminate()
            try:
                self.p.wait(3)
            except subprocess.TimeoutExpired:
                self.p.kill()
        self.p = None
        if self.log:
            self.log.close()
            self.log = None

    def info(self):
        return {"cmd": self.cmd, "alive": self.alive(), "log": self.log_path, "debug": self.debug,
                "cores": sorted(self.cores) if self.cores else None}


# ---------------------------------------------------------------------------------------------
PAGES = {"/": "all.html", "/windows": "index.html", "/board": "board.html", "/cpu": "cpu.html", "/units": "units.html",
         "/debug": "debug.html"}
TYPES = {".html": "text/html; charset=utf-8", ".js": "text/javascript; charset=utf-8", ".css": "text/css; charset=utf-8",
         ".svg": "image/svg+xml", ".json": "application/json"}


def make_handler(hub):
    class H(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, *a):
            pass

        def send_body(self, code, body, ctype):
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def send_file(self, path):
            try:
                with open(path, "rb") as f:
                    body = f.read()
            except OSError:
                return self.send_body(404, b"not found", "text/plain")
            self.send_body(200, body, TYPES.get(os.path.splitext(path)[1], "application/octet-stream"))

        def do_GET(self):
            u = urlparse(self.path)
            p = u.path
            if p in PAGES:
                return self.send_file(os.path.join(WEB, PAGES[p]))
            if p.startswith("/static/"):
                name = os.path.basename(p)
                return self.send_file(os.path.join(WEB, name))
            if p == "/plugin":
                # a unit's GUI plugin (e.g. the CPU monitor tool), only files named by the layout
                comp = parse_qs(u.query).get("comp", [""])[0]
                seg = hub.seg
                if seg:
                    for c in seg.layout["components"]:
                        if c["id"] == comp and c.get("plugin"):
                            return self.send_file(c["plugin"])
                return self.send_body(404, b"no plugin", "text/plain")
            if p == "/api/code":
                seg = hub.seg
                core = parse_qs(u.query).get("core", [""])[0]
                if seg and core:
                    exe = hub.sim.base_cmd[0] if hub.sim else default_sim_binary()
                    return self.send_body(200, json.dumps(core_code(seg.layout, core, exe)).encode(), "application/json")
                elf = seg.layout.get("elf") if seg else None
                return self.send_body(200, json.dumps(code_listing(elf)).encode(), "application/json")
            if p == "/api/full":
                return self.send_body(200, json.dumps(hub.full()).encode(), "application/json")
            if p == "/api/stream":
                return self.stream()
            self.send_body(404, b"not found", "text/plain")

        def do_POST(self):
            n = int(self.headers.get("Content-Length", "0") or 0)
            body = self.rfile.read(n).decode("utf-8") if n else ""
            try:
                req = json.loads(body) if body else {}
            except ValueError:
                req = {}
            p = urlparse(self.path).path
            if p == "/api/cmd":
                ok = hub.seg is not None and hub.seg.command(str(req.get("cmd", "")))
                return self.send_body(200 if ok else 503, json.dumps({"ok": bool(ok)}).encode(), "application/json")
            if p == "/api/power":
                if hub.sim is None:
                    return self.send_body(409, b'{"ok":false,"why":"attach mode"}', "application/json")
                act = req.get("action")
                if act == "off":
                    hub.sim.stop()
                elif act == "debug":          # start (again) under the debugger
                    hub.sim.start(debug=True)
                elif act == "nodebug":        # start (again) without it
                    hub.sim.start(debug=False)
                elif act == "mode":           # only choose how the next power cycle starts
                    hub.sim.debug = bool(req.get("debug"))
                else:
                    hub.sim.start()
                return self.send_body(200, b'{"ok":true}', "application/json")
            self.send_body(404, b"not found", "text/plain")

        def stream(self):
            q = queue.Queue(maxsize=200)
            with hub.lock:
                hub.clients.add(q)
            try:
                self.send_response(200)
                self.send_header("Content-Type", "text/event-stream")
                self.send_header("Cache-Control", "no-store")
                self.send_header("Connection", "keep-alive")
                self.end_headers()
                self.wfile.write(("data: " + json.dumps(hub.full()) + "\n\n").encode())
                self.wfile.flush()
                while True:
                    try:
                        m = q.get(timeout=5)
                    except queue.Empty:
                        m = None
                    if m is None:
                        self.wfile.write(b": keepalive\n\n")
                    elif '"type":"layout"' in m[:40]:
                        self.wfile.write(("data: " + json.dumps(hub.full()) + "\n\n").encode())
                    else:
                        self.wfile.write(("data: " + m + "\n\n").encode())
                    self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError, OSError):
                pass
            finally:
                with hub.lock:
                    hub.clients.discard(q)

    return H


# ---------------------------------------------------------------------------------------------
def default_sim_binary():
    for c in (os.path.join(ROOT, "build", "sim", "dt_board_sim"), os.path.join(ROOT, "build", "sim", "dt_board_sim.exe"),
              os.path.join(ROOT, "build", "sim", "Release", "dt_board_sim.exe")):
        if os.path.exists(c):
            return c
    return shutil.which("dt_board_sim")


def split_cores(spec):
    n = os.cpu_count() or 1
    if n < 2:
        return None, None
    if spec:
        a, b = spec.split(":")
        parse = lambda s: {int(x) for x in s.split(",") if x != ""}
        return parse(a), parse(b)
    return {0}, set(range(1, n))   # simulator on core 0, monitor and browser elsewhere


def main():
    ap = argparse.ArgumentParser(description="Live monitor of a dt_board_sim digital twin (library/monitor/README.md)")
    ap.add_argument("board", nargs="?", default=os.path.join(ROOT, "boards", "ek_tm4c123gxl.yaml"), help="board file")
    ap.add_argument("--monitor", help="monitor file (default: <board>.monitor.yaml)")
    ap.add_argument("--flash", help="flash folder with the binary (default: flash.dir of the board file)")
    ap.add_argument("--sim", help="dt_board_sim binary (default: dijital-ikiz/build/sim/dt_board_sim)")
    ap.add_argument("--attach", action="store_true", help="do not start the simulator, only watch the shared memory")
    ap.add_argument("--shm", help="shared memory name or path (default dt_monitor_<board>.shm)")
    ap.add_argument("--speed", type=float, help="1 = real time, 0 = as fast as possible")
    ap.add_argument("--port", type=int, default=8765)
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--no-browser", action="store_true")
    ap.add_argument("--cores", help="SIM:MON core lists, e.g. 0:1,2,3 (Linux). Default: simulator on core 0")
    ap.add_argument("--rate", type=float, default=30.0, help="window updates per second")
    ap.add_argument("--debug", action="store_true",
                    help="start under the debugger: halted before the first instruction, debug pane open (README)")
    ap.add_argument("sim_args", nargs="*", help="extra dt_board_sim options after --")
    a = ap.parse_args()

    board = os.path.abspath(a.board)
    mon = os.path.abspath(a.monitor) if a.monitor else board[:-5] + ".monitor.yaml" if board.endswith(".yaml") else None
    bname = os.path.basename(board)[:-5]
    shm_name = a.shm or ("dt_monitor_" + bname + ".shm")
    shm_path = shm_default_path(shm_name)

    sim_cores, mon_cores = split_cores(a.cores)
    if mon_cores and hasattr(os, "sched_setaffinity"):
        try:
            os.sched_setaffinity(0, mon_cores)
        except OSError:
            pass

    sim = None
    if not a.attach:
        exe = a.sim or default_sim_binary()
        if not exe:
            sys.exit("dt_monitor: dt_board_sim not found; build it (README) or give --sim")
        cmd = [exe, board, "--monitor", mon, "--shm", shm_path, "--no-stop", "--time", "1e9"]
        if a.flash:
            cmd += ["--flash", os.path.abspath(a.flash)]
        if a.speed is not None:
            cmd += ["--speed", str(a.speed)]
        cmd += a.sim_args
        sim = SimProcess(cmd, sim_cores, os.path.join(os.path.dirname(shm_path), "dt_monitor_" + bname + ".log"), shm_path,
                         debug=a.debug)
        sim.start()
        print("[dt_monitor] simulator:", " ".join(cmd))
        print("[dt_monitor] simulator log:", sim.log_path)

    hub = Hub(shm_path, a.rate)
    hub.sim = sim
    srv = ThreadingHTTPServer((a.host, a.port), make_handler(hub))
    srv.daemon_threads = True
    url = "http://%s:%d/" % ("localhost" if a.host in ("127.0.0.1", "0.0.0.0") else a.host, a.port)
    print("[dt_monitor] monitor (single page):", url, " separate windows: board:", url + "board", " cpu:", url + "cpu",
          " units:", url + "units", " debug:", url + "debug")
    if sim_cores:
        print("[dt_monitor] cores: simulator", sorted(sim_cores), "monitor", sorted(mon_cores))
    if not a.no_browser:
        threading.Timer(1.0, lambda: webbrowser.open(url)).start()

    def bye(*_):
        if sim:
            sim.stop()
        os._exit(0)

    signal.signal(signal.SIGINT, bye)
    signal.signal(signal.SIGTERM, bye)
    try:
        srv.serve_forever()
    finally:
        bye()


if __name__ == "__main__":
    main()
