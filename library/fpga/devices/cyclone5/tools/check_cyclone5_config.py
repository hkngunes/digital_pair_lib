#!/usr/bin/env python3
"""Check the Cyclone V components of a board file (YAML) against device limits.

For every component whose type is intel_cyclone5_<device> it converts params/blocks/pins/plls
(or images: [{name, blocks, pins}, ...]) to the line format of the C++ checker and runs it,
so the rules are the same as in the SystemC model (dt::fpga::cyclone5::check).

Usage: check_cyclone5_config.py [--checker PATH] [--expect ok|fail] board.yaml
  --checker  cv5_check binary (default: $CV5_CHECK or ./build/cyclone5/cv5_check)
  --expect   for tests: exit 0 when the result matches (ok = fits, fail = refused)
"""
import argparse, os, re, subprocess, sys
import yaml

PARAMS = {"part", "msel", "as_width", "as_dclk_hz", "as_read", "auto_restart", "por_delay_s", "init_time_s",
          "clock_hz", "fabric_clock", "irq_count", "addr_space", "unmapped", "unknown_cost"}
COMP_KEYS = {"id", "type", "params", "blocks", "pins", "plls", "images"}
PREFIX = "intel_cyclone5_"


def device_of_part(part):
    # 5CEFA7U19I7N -> 5CEA7 (5C + variant E + member A7; option letter dropped)
    m = re.match(r"^(5C)(E)([A-Z])(A\d)", part.upper())
    return (m.group(1) + m.group(2) + m.group(4)) if m else None


def to_lines(comp, where):
    lines, errs = [], []
    unknown = set(comp) - COMP_KEYS
    if unknown:
        errs.append(f"{where}: unknown keys {sorted(unknown)}; allowed {sorted(COMP_KEYS)}")
    dev = comp["type"][len(PREFIX):].upper()
    params = comp.get("params") or {}
    for k, v in params.items():
        if k not in PARAMS:
            errs.append(f"{where}.params.{k}: unknown; allowed {sorted(PARAMS)}")
            continue
        if isinstance(v, bool):
            v = "true" if v else "false"
        lines.append(f"{k} {v}")
    part = str(params.get("part", "5CEFA7U19I7N"))
    if device_of_part(part) != dev:
        errs.append(f"{where}.params.part: '{part}' is not a {dev} part (type {comp['type']})")
    if "images" in comp and ("blocks" in comp or "pins" in comp):
        errs.append(f"{where}: use either images: [...] or blocks/pins, not both")
    images = comp.get("images") or [{"blocks": comp.get("blocks", []), "pins": comp.get("pins", [])}]
    for i, img in enumerate(images):
        lines.append(f"image {i} {img.get('name', '')}".rstrip())
        for j, b in enumerate(img.get("blocks") or []):
            for k in ("id", "type", "base"):
                if k not in b:
                    errs.append(f"{where}.images[{i}].blocks[{j}]: missing '{k}'")
            bp = b.get("params") or {}
            if any(re.search(r"\s", str(v)) for v in bp.values()):
                errs.append(f"{where}.images[{i}].blocks[{j}]: parameter values must not contain spaces")
            kv = " ".join(f"{k}={str(v).lower() if isinstance(v, bool) else v}" for k, v in bp.items())
            lines.append(f"block {b.get('id')} {b.get('type')} {b.get('base', 0)} {b.get('irq', -1)} {kv}".rstrip())
        for p in img.get("pins") or []:
            lines.append(f"pin {p.get('pin')} {p.get('block')} {p.get('signal')}")
    for p in comp.get("plls") or []:
        outs = " ".join(str(f) for f in p.get("out_hz", []))
        lines.append(f"pll {p.get('id', 'pll1')} {p.get('lock_time_s', 1e-3)} {outs}")
    return lines, errs


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("board")
    ap.add_argument("--checker", default=os.environ.get("CV5_CHECK", "build/cyclone5/cv5_check"))
    ap.add_argument("--expect", choices=["ok", "fail"])
    a = ap.parse_args()
    data = yaml.safe_load(open(a.board, encoding="utf-8"))
    comps = [(i, c) for i, c in enumerate(data.get("components") or []) if str(c.get("type", "")).startswith(PREFIX)]
    if not comps:
        print(f"{a.board}: no {PREFIX}* component")
        return 1
    bad = False
    for i, c in comps:
        where = f"components[{i}] ({c.get('id')})"
        lines, errs = to_lines(c, where)
        for e in errs:
            print(f"error: {e}")
        bad |= bool(errs)
        r = subprocess.run([a.checker, "-"], input="\n".join(lines) + "\n", capture_output=True, text=True)
        print(f"{where}:")
        sys.stdout.write(r.stdout + r.stderr)
        bad |= r.returncode != 0
    if a.expect:
        return 0 if (a.expect == "fail") == bad else 1
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
