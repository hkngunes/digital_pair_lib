#!/usr/bin/env python3
"""Save the test output of the board (or the emulator's pty / TCP port) to a file.

usage:
  capture_serial.py /dev/ttyACM0 board.log          Linux (Stellaris ICDI virtual COM port)
  capture_serial.py COM5 board.log                  Windows
  capture_serial.py tcp:127.0.0.1:5000 emu.log      emulator icdi_vcp in tcp mode
Stops at the "END" line or after --timeout seconds (default 120). Needs pyserial for
serial ports:  python3 -m pip install pyserial
Press RESET on the LaunchPad after starting this script to get the whole log.
"""
import socket
import sys
import time


def main(argv):
    if len(argv) < 2:
        print(__doc__)
        return 2
    port, out = argv[0], argv[1]
    timeout = float(argv[argv.index("--timeout") + 1]) if "--timeout" in argv else 120.0
    if port.startswith("tcp:"):
        _, host, p = port.split(":")
        s = socket.create_connection((host, int(p)))
        s.settimeout(0.5)
        read = lambda: s.recv(4096)
    else:
        import serial  # pyserial
        ser = serial.Serial(port, 115200, timeout=0.5)
        read = lambda: ser.read(4096)
    buf = b""
    t_end = time.time() + timeout
    with open(out, "wb") as f:
        while time.time() < t_end:
            try:
                data = read()
            except socket.timeout:
                data = b""
            if not data:
                continue
            f.write(data)
            f.flush()
            sys.stdout.write(data.decode("utf-8", "replace"))
            sys.stdout.flush()
            buf = (buf + data)[-4096:]
            if b"\nEND " in buf and buf.rstrip().endswith((b"PASS", b"FAIL", b"fatal")):
                break
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
