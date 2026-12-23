#!/usr/bin/env python3
"""Validate a board file (boards/<name>.yaml): JSON Schema first, then meaning.

Usage: validate_board.py boards/ek_tm4c123gxl.yaml [--library DIR]

Meaning checks (same rules as library/sim, dt_board_sim):
  - every component type has a manifest (library/**/manifest.yaml, name field)
  - every param name exists in that manifest; type, min/max and enum are respected
  - every endpoint names an existing component and a port of its manifest; port arrays
    need an index inside count, scalar ports must not have one
  - direction: 'from' is an output (out/inout/initiator), 'to' an input (in/inout/target);
    a bus_router id alone may be used as a 'to' for initiators and as a 'from' with at:
  - interface types match: clock/analog = number, irq/reset/signal = bool (signal with
    width > 1 = 32-bit vector), net with net or bool, bus with bus
  - an input has at most one driver; via: irq_or for several drivers
  - via: emif_bridge: bus initiator (EMIF) to bus target (FPGA), params from the emif_bridge
    manifest, base = start of a chip select, one bridge per chip select
  - bus windows (at/size) do not overlap per router and have a size
  - flash.target names a component
Prints one line per problem: <file>: <yaml path>: <message>. Exit code 1 if any error.
Warnings (W:) do not fail."""
import json, pathlib, re, sys
import yaml, jsonschema

HERE = pathlib.Path(__file__).resolve().parent
LIB_DEFAULT = HERE.parent.parent


def load_manifests(lib):
    out = {}
    for f in sorted(lib.rglob("manifest.yaml")):
        if any(p.startswith(".") for p in f.parts):
            continue
        try:
            m = yaml.safe_load(open(f, encoding="utf-8"))
        except yaml.YAMLError as e:
            print(f"W: {f}: manifest does not parse: {e}")
            continue
        if isinstance(m, dict) and m.get("name"):
            m["_path"] = str(f)
            out[m["name"]] = m
    return out


END_RE = re.compile(r"^([A-Za-z_]\w*)(?:\.([A-Za-z_]\w*)(?:\[(\d+)\])?)?$")


def ctype(port):
    """C++ value type a port carries: bool, u32, double, net, bus."""
    i = port.get("iface")
    if i in ("clock", "analog"):
        return "double"
    if i == "net":
        return "net"
    if i == "bus":
        return "bus"
    if i == "signal" and int(port.get("width", 1)) > 1:
        return "u32"
    return "bool"


def main():
    args = sys.argv[1:]
    lib = LIB_DEFAULT
    if "--library" in args:
        k = args.index("--library"); lib = pathlib.Path(args[k + 1]); del args[k:k + 2]
    if len(args) != 1:
        print(__doc__); return 2
    fn = args[0]
    errs, warns = [], []
    def err(path, msg): errs.append(f"{fn}: {path}: {msg}")
    def warn(path, msg): warns.append(f"{fn}: {path}: W: {msg}")

    try:
        board = yaml.safe_load(open(fn, encoding="utf-8"))
    except yaml.YAMLError as e:
        print(f"{fn}: (parse): {e}\n  ipucu: akış eşlemesinde ({{ ... }}) köşeli parantezli uçları tırnaklayın: \"sysctl.uart_clk_en[0]\"")
        return 1
    schema = json.loads((HERE.parent / "board.schema.json").read_text())
    for e in sorted(jsonschema.Draft202012Validator(schema).iter_errors(board), key=lambda e: list(e.path)):
        err("/".join(str(p) for p in e.path) or "(root)", e.message)
    if errs:
        print("\n".join(errs)); return 1

    def check_params(path, m, given):
        mp = m.get("params") or {}
        for k, v in given.items():
            if k not in mp:
                err(f"{path}.params.{k}", f"unknown parameter for '{m['name']}' (known: {', '.join(mp)})")
                continue
            d = mp[k] or {}
            t = d.get("type")
            if v is None:
                continue
            ok = {"integer": isinstance(v, int) and not isinstance(v, bool),
                  "number": isinstance(v, (int, float)) and not isinstance(v, bool),
                  "boolean": isinstance(v, bool), "string": isinstance(v, str),
                  "array": isinstance(v, list), "object": isinstance(v, dict)}.get(t, True)
            if not ok:
                err(f"{path}.params.{k}", f"expected {t}, got {v!r}")
                continue
            if t in ("integer", "number"):
                if d.get("min") is not None and v < d["min"]:
                    err(f"{path}.params.{k}", f"{v} below min {d['min']}")
                if d.get("max") is not None and v > d["max"]:
                    err(f"{path}.params.{k}", f"{v} above max {d['max']}")
            if d.get("enum") and v not in d["enum"]:
                err(f"{path}.params.{k}", f"{v!r} not in {d['enum']}")

    mans = load_manifests(lib)
    comps = {}
    for i, c in enumerate(board["components"]):
        path = f"components[{i}]({c['id']})"
        if c["id"] in comps:
            err(path, f"duplicate id '{c['id']}'")
        m = mans.get(c["type"])
        if not m:
            err(path + ".type", f"no manifest named '{c['type']}' in {lib} (kütüphane eksiği?)")
            continue
        comps[c["id"]] = m
        given = dict(c.get("params") or {})
        for k in ("blocks", "pins", "images", "plls"):   # the FPGA design may stand beside params
            if k in c:
                if k not in (m.get("params") or {}):
                    err(f"{path}.{k}", f"'{c['type']}' has no '{k}'")
                elif k in given:
                    err(f"{path}.{k}", "given twice (beside params and inside it)")
                else:
                    given[k] = c[k]
        check_params(path, m, given)

    def resolve(path, text):
        mm = END_RE.match(text)
        if not mm:
            err(path, f"bad endpoint '{text}'"); return None
        cid, port, idx = mm.group(1), mm.group(2), mm.group(3)
        if cid not in comps:
            err(path, f"no component '{cid}'"); return None
        m = comps[cid]
        if port is None:
            return {"comp": cid, "port": None, "m": m, "key": cid}
        ports = m.get("ports") or {}
        if port not in ports:
            err(path, f"'{m['name']}' has no port '{port}' (ports: {', '.join(ports)})"); return None
        p = ports[port] or {}
        cnt = p.get("count")
        if cnt and idx is None:
            err(path, f"'{text}': port array, index [0..{cnt - 1}] needed"); return None
        if not cnt and idx is not None:
            err(path, f"'{text}': port is not an array"); return None
        if cnt and int(idx) >= cnt:
            err(path, f"'{text}': index out of range (count {cnt})"); return None
        return {"comp": cid, "port": port, "p": p, "m": m, "key": text}

    driven = {}
    windows = {}
    bridged = {}
    for i, c in enumerate(board.get("connections") or []):
        path = f"connections[{i}]"
        fr = c["from"] if isinstance(c["from"], list) else [c["from"]]
        to = c["to"] if isinstance(c["to"], list) else [c["to"]]
        F = [resolve(f"{path}.from", x) for x in fr]
        T = [resolve(f"{path}.to", x) for x in to]
        if None in F or None in T:
            continue
        if "at" in c:
            if len(F) != 1 or len(T) != 1 or F[0]["port"] or F[0]["m"]["name"] != "bus_router":
                err(path, "at: needs from = one bus_router id and one bus target"); continue
            t = T[0]
            if not t["port"] or (t["p"].get("iface"), t["p"].get("dir")) != ("bus", "target"):
                err(f"{path}.to", f"'{t['key']}' is not a bus target"); continue
            size = c.get("size") or t["p"].get("window_size") or t["m"].get("window_size")
            if not size:
                err(path, "size missing and the manifest has no window_size"); continue
            base = c["at"]
            for (b0, s0, who) in windows.setdefault(F[0]["comp"], []):
                if base < b0 + s0 and b0 < base + size:
                    err(path, f"window 0x{base:08X}+0x{size:X} overlaps {who} at 0x{b0:08X}+0x{s0:X}")
            windows[F[0]["comp"]].append((base, size, t["key"]))
            continue
        if "params" in c and c.get("via") != "emif_bridge":
            err(path, "params: only with via: emif_bridge"); continue
        if c.get("via") == "emif_bridge":
            br = mans.get("emif_bridge")
            if not br:
                err(path, f"no manifest named 'emif_bridge' in {lib}"); continue
            if len(F) != 1 or len(T) != 1:
                err(path, "via emif_bridge: exactly one 'from' and one 'to'"); continue
            for e, end, d in ((F[0], "from", "initiator"), (T[0], "to", "target")):
                if not e["port"] or (e["p"].get("iface"), e["p"].get("dir")) != ("bus", d):
                    err(f"{path}.{end}", f"'{e['key']}' is not a bus {d}")
            p = c.get("params") or {}
            check_params(path, br, p)
            # one chip select per connection (emif16_core: EMIF1 CS2-CS4, EMIF2 CS2)
            cs_at = {1: {2: 0x100000, 3: 0x300000, 4: 0x380000}, 2: {2: 0x2000}}.get(p.get("emif", 1), {})
            cs = p.get("cs", 2)
            if "base" in p:
                found = [k for k, b in cs_at.items() if b == p["base"]]
                if not found:
                    err(f"{path}.params.base", f"{p['base']:#x} is not a chip-select window start (" +
                        ", ".join(f"CS{k} {b:#x}" for k, b in cs_at.items()) + ")"); continue
                if "cs" in p and found[0] != cs:
                    err(f"{path}.params", "base and cs disagree"); continue
                cs = found[0]
            who = bridged.setdefault((F[0]["key"], cs), path)
            if who != path:
                err(path, f"{F[0]['key']} CS{cs} already goes to an FPGA in {who}")
            continue
        if c.get("via"):
            if len(T) != 1:
                err(path, "via irq_or: exactly one 'to'"); continue
            for f in F:
                if not f["port"] or ctype(f["p"]) != "bool" or f["p"].get("dir") not in ("out", "inout"):
                    err(f"{path}.from", f"'{f['key']}' is not a bool output")
            t = T[0]
            if not t["port"] or ctype(t["p"]) != "bool" or t["p"].get("dir") not in ("in", "inout"):
                err(f"{path}.to", f"'{t['key']}' is not a bool input")
            elif t["key"] in driven:
                err(f"{path}.to", f"'{t['key']}' already driven by {driven[t['key']]}")
            else:
                driven[t["key"]] = path
            continue
        f0 = F[0]
        # bus
        if f0["port"] and f0["p"].get("iface") == "bus":
            if f0["p"].get("dir") != "initiator":
                err(f"{path}.from", f"'{f0['key']}' is a bus target: the initiator goes in 'from'"); continue
            for t in T:
                if t["port"] is None and t["m"]["name"] == "bus_router":
                    continue
                if not t["port"] or (t["p"].get("iface"), t["p"].get("dir")) != ("bus", "target"):
                    err(f"{path}.to", f"'{t['key']}' is not a bus target or a bus_router")
                    continue
                pf, pt = f0["p"].get("protocol", "tlm_lt"), t["p"].get("protocol", "tlm_lt")
                if pf != pt:
                    warn(f"{path}", f"protocol {pf} -> {pt}")
            continue
        if f0["port"] is None:
            err(f"{path}.from", f"'{f0['key']}' needs a port (or at: for a bus_router)"); continue
        nets = [x for x in F + T if ctype(x["p"]) == "net"]
        if nets:
            for f in F:
                if ctype(f["p"]) not in ("net", "bool") or (ctype(f["p"]) == "bool" and f["p"].get("dir") not in ("out", "inout")):
                    err(f"{path}.from", f"'{f['key']}' cannot drive a net")
            for t in T:
                if ctype(t["p"]) == "bool":
                    if t["p"].get("dir") not in ("in", "inout"):
                        err(f"{path}.to", f"'{t['key']}' cannot read a net")
                    elif t["key"] in driven:
                        err(f"{path}.to", f"'{t['key']}' already driven by {driven[t['key']]}")
                    else:
                        driven[t["key"]] = path
                elif ctype(t["p"]) != "net":
                    err(f"{path}.to", f"'{t['key']}' ({t['p'].get('iface')}) cannot connect to a net")
            continue
        if len(F) != 1:
            err(path, "several 'from' need via: irq_or"); continue
        if f0["p"].get("dir") not in ("out", "inout"):
            err(f"{path}.from", f"'{f0['key']}' is an input ({f0['p'].get('dir')}); 'from' must be an output")
            continue
        for t in T:
            if not t["port"]:
                err(f"{path}.to", f"'{t['key']}' needs a port"); continue
            if t["p"].get("dir") not in ("in", "inout"):
                err(f"{path}.to", f"'{t['key']}' is an output; 'to' must be an input"); continue
            if "pmc" in c:
                if t["port"] != "alt":
                    err(path, "pmc: only for a GPIO alt[] input")
                continue
            if ctype(f0["p"]) != ctype(t["p"]):
                err(f"{path}.to", f"'{f0['key']}' ({f0['p'].get('iface')}, {ctype(f0['p'])}) cannot drive '{t['key']}' ({t['p'].get('iface')}, {ctype(t['p'])})")
                continue
            if t["key"] in driven:
                err(f"{path}.to", f"'{t['key']}' already driven by {driven[t['key']]}")
            else:
                driven[t["key"]] = path

    fl = board.get("flash") or {}
    if fl.get("target"):
        tid = fl["target"].split(".")[0]
        if tid not in comps:
            err("flash.target", f"no component '{tid}'")
        elif comps[tid].get("kind") != "memory" and "flash_dir" not in (comps[tid].get("params") or {}):
            # a processor that keeps its own flash folder (ti_f28388d: cpu1/, cpu2/, cm/) is fine too
            warn("flash.target", f"'{tid}' is not a memory component")
    if fl.get("dir"):
        d = pathlib.Path(fn).parent / fl["dir"]
        if not d.is_dir():
            warn("flash.dir", f"folder {d} does not exist yet")

    for w in warns:
        print(w)
    for e in errs:
        print(e)
    if not errs:
        n = len(board.get("connections") or [])
        print(f"{fn}: OK ({len(comps)} components, {n} connections, {len(mans)} manifests in library)")
    return 1 if errs else 0


if __name__ == "__main__":
    sys.exit(main())
