#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Integration test of live monitoring: runs dt_board_sim with the demo firmware and the board's
monitor file, then checks values and commands through the shared memory (no browser needed).

  python3 library/monitor/tests/test_monitor.py [--sim build/sim/dt_board_sim]
Exit code 0 = all checks passed."""
import argparse
import os
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
sys.path.insert(0, os.path.join(HERE, "..", "gui"))
import dt_monitor as m  # noqa: E402

fails = 0


def check(cond, what):
    global fails
    print(("  ok   " if cond else "  FAIL ") + what)
    if not cond:
        fails += 1


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--sim", default=m.default_sim_binary())
    a = ap.parse_args()
    shm = m.shm_default_path("dt_monitor_selftest.shm")
    if os.path.exists(shm):
        os.remove(shm)
    flash = os.path.join(ROOT, "boards", "ek_tm4c123gxl", "flash_demo")
    cmd = [a.sim, os.path.join(ROOT, "boards", "ek_tm4c123gxl.yaml"), "--monitor", "auto", "--shm", shm,
           "--flash", flash, "--no-stop", "--time", "1e9", "--speed", "1"]
    p = subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, cwd=ROOT)
    try:
        t0 = time.time()
        seg = None
        while time.time() - t0 < 60:
            try:
                seg = m.Segment(shm)
                break
            except Exception:
                time.sleep(0.2)
        check(seg is not None, "shared memory appears")
        if seg is None:
            return 1
        time.sleep(2.0)

        def snap():
            return seg.snapshot()

        h, v = snap()
        check(h["sim_time_s"] > 1.0, "simulation runs (t=%.2f s)" % h["sim_time_s"])
        check(0.5 < h["rt_factor"] < 1.5, "paced to real time (x%.2f)" % h["rt_factor"])
        check(v["mcu.state"] in (0, 1), "CPU running or sleeping")
        check(v["sysctl.sig.sysclk_hz"] == 80e6, "sysclk 80 MHz (generic signal probe)")
        check(v["uart0.reg.UARTCTL"] == 0x301, "UART0 CTL register through the debug path")
        check(v["gpiof.mode[1]"] == 2, "PF1 is a GPIO output (gpio probe)")
        text = seg.rings()[0]
        check("canli izleme demosu" in text and "POR" in text, "console ring: banner with POR")

        seg.command("sw1 press"); time.sleep(0.2); seg.command("sw1 release"); time.sleep(1.2)
        h, v = snap()
        check(v["gpiof.mode[1]"] == 3 and v["gpiof.pmc[1]"] == 5, "SW1 -> PWM mode (PF1 alt function 5)")
        on0 = [v["led_rgb.on_time_s[%d]" % i] for i in range(3)]
        t0s = h["sim_time_s"]
        time.sleep(2.0)   # one breathing period: average brightness about 1/3
        h, v = snap()
        duty = [(v["led_rgb.on_time_s[%d]" % i] - on0[i]) / (h["sim_time_s"] - t0s) for i in range(3)]
        check(0.02 < max(duty) < 0.98, "PWM dims the LED (duty %s)" % ["%.2f" % d for d in duty])

        seg.command("sw_rst press"); time.sleep(0.4)
        h, v = snap()
        check(v["sw_rst.pressed"] == 1 and v["gpiof.mode[1]"] == 0, "RESET held: GPIO back to reset values")
        check(not any(v["led_rgb.on[%d]" % i] for i in range(3)), "RESET held: LEDs off")
        seg.command("sw_rst release"); time.sleep(1.0)
        text = seg.rings()[0]
        check("EXT (RESET dugmesi)" in text, "after RESET the firmware reports reset cause EXT")

        seg.command("icdi send 68"); time.sleep(0.6)
        check("Komutlar:" in seg.rings()[0], "UART input reaches the firmware (help printed)")

        seg.command("sim pause"); time.sleep(0.3)
        h1, _ = snap(); time.sleep(0.5); h2, _ = snap()
        check(h2["status"] & 2 and h1["sim_time_s"] == h2["sim_time_s"], "pause stops simulated time")
        seg.command("sim resume"); time.sleep(0.5)
        seg.command("icdi send 78"); time.sleep(0.6)   # 'x': HardFault on purpose
        h, v = snap()
        check(v["mcu.exception"] == 3, "CPU monitor shows HardFault (exception 3)")
        check(v["mcu.cfsr"] & 0x8000 and v["mcu.bfar"] == 0xFFFFFFF0, "CFSR.BFARVALID and BFAR = 0xFFFFFFF0")
        seg.command("sim stop")
        p.wait(10)
    finally:
        if p.poll() is None:
            p.kill()
    print("PASS" if not fails else "FAIL: %d checks" % fails)
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
