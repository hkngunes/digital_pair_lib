#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Debugger of the F28388D's three cores through live monitoring (README "Debug"), on Hakan's
board: dt_board_sim with the board's monitor file, commands and values through the shared memory,
code listings through dt_monitor.py's functions (no browser needed).

  python3 library/monitor/tests/test_monitor_f28388d.py [--sim build/sim/dt_board_sim]
Exit code 0 = all checks passed."""
import argparse
import os
import subprocess
import sys
import tempfile
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
sys.path.insert(0, os.path.join(HERE, "..", "gui"))
sys.path.insert(0, HERE)
import c28x_debug_fw as fw  # noqa: E402
import dt_monitor as m  # noqa: E402
import dwarf_lines  # noqa: E402

fails = 0


def check(cond, what):
    global fails
    print(("  ok   " if cond else "  FAIL ") + what, flush=True)
    if not cond:
        fails += 1


class Sim:
    def __init__(self, exe, flash, *more):
        self.shm = m.shm_default_path("dt_monitor_selftest_f28388d.shm")
        if os.path.exists(self.shm):
            os.remove(self.shm)
        self.p = subprocess.Popen([exe, os.path.join(ROOT, "boards", "f28388d_kart.yaml"), "--monitor", "auto", "--shm",
                                   self.shm, "--flash", flash, "--no-stop", "--time", "1e9", "--speed", "1", *more],
                                  stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, cwd=ROOT)
        self.seg = None
        t0 = time.time()
        while self.seg is None and time.time() - t0 < 60 and self.p.poll() is None:
            try:
                self.seg = m.Segment(self.shm)
            except Exception:
                time.sleep(0.1)
        if self.seg is None:
            raise RuntimeError("the simulator did not start")
        self.text = {}

    def v(self):
        h, v = self.seg.snapshot()
        self.h = h
        return {k[4:]: x for k, x in v.items() if k.startswith("mcu.")}

    def cmd(self, s):
        self.seg.command("mcu " + s)

    def wait(self, cond, t=10.0):
        """Poll the values until cond(values); returns the last values."""
        t0 = time.time()
        while True:
            v = self.v()
            if cond(v) or time.time() - t0 > t:
                return v
            time.sleep(0.02)

    def run(self, core, s):
        """A run command and the next halt of that core."""
        n = self.v()[core + "_dbg_halt_count"]
        self.cmd(s)
        return self.wait(lambda v: v[core + "_dbg_halt_count"] > n and v[core + "_dbg_halted"])

    def reply(self, core, start, t=5.0):
        ring = next(i for i, r in enumerate(self.seg.layout["rings"]) if r["c"] == "mcu" and r["n"] == core + "_debug")
        t0 = time.time()
        while time.time() - t0 < t:
            for i, x in self.seg.rings().items():
                self.text[i] = self.text.get(i, "") + x
            got = [ln for ln in self.text.get(ring, "").splitlines() if ln.startswith(start)]
            if got:
                return got
            time.sleep(0.05)
        return []

    def close(self):
        self.seg.command("sim stop")
        try:
            self.p.wait(5)
        except subprocess.TimeoutExpired:
            self.p.kill()


def listing(exe):
    print("code listing (c28x_list, line table)")
    tool = m.find_c28x_list(exe)
    check(tool is not None, "c28x_list is built next to the simulator")
    with tempfile.TemporaryDirectory() as d:
        L = fw.write(d)
        out = os.path.join(d, "cpu1", "dbg.out")
        r = m.c28x_listing(out, True, tool)
        at = {x[0]: x for x in r["insns"]}
        check(r["ok"] and r["word"] and "note" not in r, "listing with source lines")
        check(at[L["ret_add"] - 2][1] == "LCR 0x%x" % L["add"] and at[L["loop"]][3:] == [17, 1], "instructions carry their line")
        check(L["ramfunc"] in at and at[L["ramfunc"]][3] == 10, "a RAM function is listed where it runs")
        check(L["const"] not in at, "constants are not listed as code")
        check([L["add"], 4, "add"] in r["funcs"] and [L["counter"], 1, "counter"] in r["vars"], "functions and variables, sizes in words")
        check(r["src"].get("0", [""] * 6)[5].strip() == "counter += n;", "source found next to the .out")
        seqs, _ = dwarf_lines.rows(out)
        starts = set(at)
        want = dwarf_lines.match(seqs, starts)
        check(dwarf_lines.match([[(a * 2, f, n) for a, f, n in s] for s in seqs], starts) == want, "line table in bytes: recognised")
        check(dwarf_lines.match([[(a + 1, f, n) for a, f, n in s] for s in seqs], starts) is None, "line table that does not fit: refused")
        fw.write(d, lines=False)
        os.utime(out, (1, 1))
        r = m.c28x_listing(out, True, tool)
        check(r["ok"] and "satır bilgisi yok" in r.get("note", "") and not any(x[4] for x in r["insns"]), "no line table: said so, instructions only")


def one_core(exe):
    print("CPU1 with symbols: start halted, breakpoints, steps, RAM function")
    with tempfile.TemporaryDirectory() as d:
        L = fw.write(d)
        s = Sim(exe, d, "--debug-halt")
        try:
            v = s.wait(lambda v: v["cpu1_dbg_halted"] and s.h["status"] & 8)
            check(v["cpu1_pc"] == 0x080000 and v["cpu1_dbg_reason"] == 1 and v["cpu1_instructions"] == 0, "--debug-halt: CPU1 at its entry point")
            check(not v["cpu2_dbg_halted"] and not v["cm_dbg_halted"], "only CPU1 is halted")
            t = s.h["sim_time_s"]
            time.sleep(0.3)
            s.v()
            check(s.h["sim_time_s"] == t, "simulated time stands still")
            s.cmd("bp_set cpu1 0x%x" % L["main"])
            v = s.run("cpu1", "continue all")
            check(v["cpu1_pc"] == L["main"] and v["cpu1_dbg_reason"] == 2, "breakpoint at main")
            s.cmd("bp_clear cpu1 all")
            s.cmd("bp_set cpu1 0x%x" % L["loop"])
            v = s.run("cpu1", "continue cpu1")
            check(v["cpu1_pc"] == L["loop"], "breakpoint in the loop")
            s.cmd("bp_clear cpu1 all")
            v = s.run("cpu1", "step cpu1 2")
            check(v["cpu1_pc"] == L["add"], "two instruction steps: inside add()")
            n = v["cpu1_instructions"]
            v = s.run("cpu1", "step_range cpu1 0x%x 0x%x over" % (L["add"], L["main"]))
            check(v["cpu1_pc"] == L["ret_add"] and v["cpu1_instructions"] == n + 3, "step out of add()")
            v = s.run("cpu1", "step_range cpu1 0x%x 0x%x over" % (L["ret_add"], L["ret_add"] + 3))
            check(v["cpu1_dbg_reason"] == 3 and v["cpu1_pc"] == L["ret_add"] + 3, "source line step")
            s.cmd("bp_set cpu1 0x%x" % L["ramfunc"])
            v = s.run("cpu1", "continue all")
            check(v["cpu1_pc"] == L["ramfunc"] and v["cpu1_dbg_reason"] == 2, "breakpoint in a function that runs from RAM")
            s.cmd("mem cpu1 0x9000 2")
            r = s.reply("cpu1", "mem 0x00009000 ")
            check(r and r[0].split()[2] == "00030000", "memory in words: counter = 3, last = 0 (%s)" % r)
            s.cmd("dis cpu1 0x%x 4" % L["ramfunc"])
            r = s.reply("cpu1", "dis ")
            check(len(r) == 4 and r[0] == "dis 0x00A000 2 MOVW DP,#0x240" and r[3].endswith("LRETR"), "disassembly from memory")
            for i in range(17):
                s.cmd("bp_set cpu1 0x%x" % (0x81000 + i))
            check(bool(s.reply("cpu1", "error ")), "17th breakpoint is refused with a message")
            check(s.v()["cpu1_dbg_bp_count"] == 16, "16 breakpoints")
            s.cmd("bp_clear cpu1 all")
            s.cmd("continue all")
            v = s.wait(lambda v: not s.h["status"] & 8)
            t = s.h["sim_time_s"]
            time.sleep(0.4)
            v = s.v()
            check(s.h["sim_time_s"] > t and not v["cpu1_dbg_halted"], "runs on")
        finally:
            s.close()


def three_cores(exe):
    print("three cores (the board's own programs)")
    s = Sim(exe, os.path.join(ROOT, "boards", "f28388d_kart", "flash"), "--debug-halt")
    try:
        s.wait(lambda v: v["cpu1_dbg_halted"])
        check(s.v()["dbg_hold_all"] == 1, "a halt freezes everything by default")
        s.cmd("bp_set cpu2 0x80000")               # CPU2 is still in reset
        v = s.run("cpu2", "continue all")
        check(v["cpu2_pc"] == 0x080000 and v["cpu2_dbg_reason"] == 2 and v["cpu2_running"], "breakpoint at CPU2's first instruction, set before CPU1 released it")
        n1, n2, nm = v["cpu1_instructions"], v["cpu2_instructions"], v["cm_instructions"]
        for _ in range(5):
            v = s.run("cpu2", "step cpu2 1")
        check(v["cpu2_instructions"] == n2 + 5, "five steps of CPU2")
        check(v["cpu1_instructions"] - n1 < 400, "CPU1 moves with it, not away (%d instructions)" % (v["cpu1_instructions"] - n1))
        # take CPU1 too while everything is frozen
        v = s.run("cpu1", "halt cpu1")
        check(s.h["status"] & 8 and v["cpu1_dbg_halted"], "halt another core while frozen")
        n1, n2 = v["cpu1_instructions"], v["cpu2_instructions"]
        v = s.run("cpu1", "step cpu1 1")
        v = s.run("cpu1", "step cpu1 1")
        check(v["cpu1_instructions"] == n1 + 2 and v["cpu2_instructions"] == n2, "steps of CPU1 leave the halted CPU2 where it is")
        s.cmd("bp_clear cpu2 all")
        s.cmd("continue all")
        v = s.wait(lambda v: v["cm_state"] == 2 and v["cm_instructions"] > nm + 1000)
        check(not v["cpu1_dbg_halted"] and not v["cpu2_dbg_halted"], "continue all")
        # the CM
        v = s.run("cm", "halt cm")
        nm = v["cm_instructions"]
        v = s.run("cm", "step cm 1 isr")
        check(v["cm_dbg_reason"] == 3 and v["cm_instructions"] <= nm + 1 and s.h["status"] & 8, "CM: halt and step")
        s.cmd("mem cm 0x200000 16")
        r = s.reply("cm", "mem 0x00200000 ")
        check(r and len(r[0].split()[2]) == 32, "CM memory in bytes")
        s.cmd("continue all")
        # only the halted core waits
        s.cmd("hold core")
        v = s.wait(lambda v: not v["dbg_hold_all"] and not s.h["status"] & 8 and not v["cpu2_running"] and v["cpu1_dbg_idle"])
        check(v["cpu2_dbg_held"] == 1 and v["cpu1_dbg_held"] == 0, "the program ended with CPU2 back in reset: shown")
        v = s.run("cpu1", "halt cpu1")
        t, c1, cm = s.h["sim_time_s"], v["cpu1_instructions"], v["cm_instructions"]
        time.sleep(0.5)
        v = s.v()
        check(s.h["sim_time_s"] > t and not s.h["status"] & 8 and v["cpu1_instructions"] == c1 and v["cm_instructions"] > cm,
              "hold core: CPU1 waits, the CM and the board run on")
        v = s.run("cpu1", "step cpu1 1")
        check(v["cpu1_instructions"] == c1 + 1, "step in this mode")
        s.cmd("continue cpu1")
        v = s.wait(lambda v: not v["cpu1_dbg_halted"])
        check(not v["cpu1_dbg_halted"], "CPU1 runs on")
        r = m.core_code(s.seg.layout, "cpu2", exe)
        check(r["ok"] and r["insns"][0][0] == 0x080000, "listing of CPU2's program")
        r = m.core_code(s.seg.layout, "cm", exe)
        check(not r["ok"] and ".elf" in r["why"], "CM with only a .bin: said so")
        # RESET keeps a breakpoint
        s.cmd("hold all")
        s.cmd("bp_set cpu1 0x80000")
        s.seg.command("sw_rst click 0.05")
        v = s.wait(lambda v: v["cpu1_dbg_halted"])
        check(v["cpu1_pc"] == 0x080000 and v["cpu1_dbg_reason"] == 2, "RESET button: CPU1 stops at its breakpoint again")
    finally:
        s.close()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--sim", default=m.default_sim_binary())
    a = ap.parse_args()
    listing(a.sim)
    one_core(a.sim)
    three_cores(a.sim)
    print("PASS" if not fails else "FAIL: %d checks" % fails)
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
