#!/usr/bin/env python3
"""Compare the UART logs of the test firmware: real board vs digital twin.

usage:
  compare_logs.py board.log emulator.log      differences, exit code 1 if any
  compare_logs.py board.log                   summary of one log (failures listed)
options:
  --vals      also print VAL lines (measured values) side by side
  --ignore K  ignore keys that start with K (may repeat), e.g. --ignore boot.RESC

Line formats (see README.md):
  TEST <suite>.<case> PASS|FAIL|SKIP [detail]
  GOLD <suite>.<key> 0x<hex>
  REG  <suite>.<name> 0x<addr> 0x<value>
  VAL  <suite>.<key> <text>
When a log holds several BEGIN sections (reset tests), the last value of a key wins.
"""
import sys


def parse(path):
    tests, gold, vals, meta = {}, {}, {}, {}
    with open(path, encoding="utf-8", errors="replace") as f:
        for raw in f:
            line = raw.strip()
            parts = line.split(" ", 3)
            if not parts or not parts[0]:
                continue
            kind = parts[0]
            if kind == "TEST" and len(parts) >= 3:
                tests[parts[1]] = (parts[2], parts[3] if len(parts) > 3 else "")
            elif kind == "GOLD" and len(parts) >= 3:
                gold[parts[1]] = parts[2]
            elif kind == "REG" and len(parts) >= 3:
                gold[parts[1]] = " ".join(parts[2:])
            elif kind == "VAL" and len(parts) >= 2:
                vals[parts[1]] = " ".join(parts[2:])
            elif kind in ("BEGIN", "SUMMARY", "GOLDCRC", "END", "FATAL"):
                meta[kind] = line
    return tests, gold, vals, meta


def keep(key, ignore):
    return not any(key.startswith(i) for i in ignore)


def main(argv):
    show_vals = "--vals" in argv
    ignore = [argv[i + 1] for i, a in enumerate(argv) if a == "--ignore" and i + 1 < len(argv)]
    files = [a for i, a in enumerate(argv) if not a.startswith("--") and (i == 0 or argv[i - 1] != "--ignore")]
    if len(files) == 1:
        tests, gold, vals, meta = parse(files[0])
        for k in ("BEGIN", "SUMMARY", "GOLDCRC", "END", "FATAL"):
            if k in meta:
                print(meta[k])
        bad = [(k, v) for k, v in tests.items() if v[0] == "FAIL"]
        for k, (r, d) in bad:
            print(f"FAIL {k} {d}")
        if show_vals:
            for k, v in vals.items():
                print(f"VAL  {k} {v}")
        return 1 if bad or "END" not in meta else 0
    if len(files) != 2:
        print(__doc__)
        return 2
    a, b = parse(files[0]), parse(files[1])
    na, nb = files[0], files[1]
    diffs = 0
    print(f"A = {na}\nB = {nb}")
    for k in ("SUMMARY", "GOLDCRC", "END"):
        print(f"{k:8} A: {a[3].get(k, '-')}\n{'':8} B: {b[3].get(k, '-')}")
    print("\n# TEST results that differ")
    for k in sorted(set(a[0]) | set(b[0])):
        if not keep(k, ignore):
            continue
        ra, rb = a[0].get(k, ("missing", "")), b[0].get(k, ("missing", ""))
        if ra[0] != rb[0]:
            diffs += 1
            print(f"{k}\n   A: {ra[0]} {ra[1]}\n   B: {rb[0]} {rb[1]}")
    print("\n# GOLD / REG values that differ")
    for k in sorted(set(a[1]) | set(b[1])):
        if not keep(k, ignore):
            continue
        va, vb = a[1].get(k, "missing"), b[1].get(k, "missing")
        if va != vb:
            diffs += 1
            print(f"{k:40} A: {va:24} B: {vb}")
    if show_vals:
        print("\n# VAL (measured, informative)")
        for k in sorted(set(a[2]) | set(b[2])):
            print(f"{k:32} A: {a[2].get(k, '-')}\n{'':32} B: {b[2].get(k, '-')}")
    print(f"\n{diffs} difference(s)")
    return 1 if diffs else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
