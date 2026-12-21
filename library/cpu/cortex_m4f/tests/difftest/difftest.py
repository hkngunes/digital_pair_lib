#!/usr/bin/env python3
"""Differential test: random Thumb-2/DSP/FPU instruction blocks run on QEMU
(mps2-an386, Cortex-M4F; used only as a reference oracle, not linked) and on
tools/m4f_run. Final r0-r12, APSR (NZCVQ+GE), s0-s31, FPSCR and a 256-byte
scratch buffer must match bit for bit.

usage: difftest.py --runner build/m4f_run [--count 200] [--seed 1] [--len 40] [--keep DIR] [--jobs 4] [--cm]
--cm: the core as the F28388D CM (no FPU, 64 interrupts): integer/DSP instructions only, built with
-mfloat-abi=soft, m4f_run --no-fpu --num-irq 64 (QEMU keeps its Cortex-M4F; the integer results
must be the same). Added 2026-12-21 for plan step M4.
Needs: arm-none-eabi-gcc, qemu-system-arm."""
import argparse, os, random, struct, subprocess, sys, tempfile, concurrent.futures as cf

HERE = os.path.dirname(os.path.abspath(__file__))
DST = [f"r{i}" for i in range(11)]            # r11 = memory base, r12 = small index
SRC = DST + ["r11", "r12"]
LOW = [f"r{i}" for i in range(8)]
CONDS = ["eq", "ne", "cs", "cc", "mi", "pl", "vs", "vc", "hi", "ls", "ge", "lt", "gt", "le"]

INT_POOL = [0, 1, 2, 0xFFFFFFFF, 0x7FFFFFFF, 0x80000000, 0x8000, 0x7FFF, 0xFFFF, 0x10000, 0xFF, 0x80,
            0x7F, 0xFFFF8000, 0x80008000, 0x7FFF7FFF, 0x01010101, 0x80808080, 0x7F7F7F7F, 31, 32, 33, 255, 256]
FP_POOL = [0x00000000, 0x80000000, 0x3F800000, 0xBF800000, 0x7F800000, 0xFF800000, 0x7FC00000, 0xFFC00001,
           0x7F800001, 0xFFA00000, 0x00000001, 0x807FFFFF, 0x00400000, 0x7F7FFFFF, 0xFF7FFFFF, 0x00800000,
           0x80800000, 0x4B000000, 0x4F000000, 0xCF000000, 0x4F800000, 0x3F000000, 0x3FC00000, 0x40490FDB,
           0x47800000, 0x477FE000, 0x38800000, 0x33800000, 0x00800001, 0x3F7FFFFF, 0x4EFFFFFF]

def rint(r):
    c = r.random()
    if c < 0.45: return r.choice(INT_POOL)
    if c < 0.6: return r.randrange(0, 64)
    return r.getrandbits(32)

def rfp(r):
    c = r.random()
    if c < 0.4: return r.choice(FP_POOL)
    if c < 0.55: return r.getrandbits(32)
    # moderate floats
    v = r.uniform(-1e4, 1e4) * (2.0 ** r.randrange(-140, 120)) if r.random() < 0.3 else r.uniform(-1000, 1000)
    try: return struct.unpack("<I", struct.pack("<f", v))[0]
    except OverflowError: return 0x7F800000

def modimm(r):
    b = r.randrange(256)
    k = r.randrange(5)
    if k == 0: return b
    if k == 1: return b | (b << 16)
    if k == 2: return (b << 8) | (b << 24)
    if k == 3: return b * 0x01010101
    rot = r.randrange(8, 32)
    v = (0x80 | (b & 0x7F))
    return ((v >> rot) | (v << (32 - rot))) & 0xFFFFFFFF

def d(r): return r.choice(DST)
def s(r): return r.choice(SRC)
def lo(r): return r.choice(LOW)
def shift(r):
    t = r.choice(["lsl", "lsr", "asr", "ror", "rrx", ""])
    if t == "": return ""
    if t == "rrx": return ", rrx"
    return f", {t} #{r.randrange(1, 32)}"
def sreg(r): return f"s{r.randrange(32)}"

def gen_int(r):
    k = r.randrange(40)
    op3 = ["add", "adc", "sub", "sbc", "rsb", "and", "orr", "eor", "bic", "orn"]
    if k < 6:
        o = r.choice(op3) + r.choice(["", "s"])
        if o.startswith("rsb") or o.startswith("orn"):
            return f"{o} {d(r)}, {s(r)}, {s(r)}{shift(r) if r.random()<0.5 else ''}" if r.random() < 0.6 else f"{o} {d(r)}, {s(r)}, #{modimm(r)}"
        return f"{o} {d(r)}, {s(r)}, {s(r)}{shift(r)}" if r.random() < 0.6 else f"{o} {d(r)}, {s(r)}, #{modimm(r)}"
    if k < 8:  # narrow forms
        return r.choice([f"adds {lo(r)}, {lo(r)}, #{r.randrange(8)}", f"subs {lo(r)}, {lo(r)}, {lo(r)}",
                         f"movs {lo(r)}, #{r.randrange(256)}", f"lsls {lo(r)}, {lo(r)}, #{r.randrange(32)}",
                         f"lsrs {lo(r)}, {lo(r)}, #{r.randrange(1,33)}", f"asrs {lo(r)}, {lo(r)}, #{r.randrange(1,33)}",
                         f"muls {lo(r)}, {lo(r)}", f"adcs {lo(r)}, {lo(r)}", f"sbcs {lo(r)}, {lo(r)}",
                         f"rors {lo(r)}, {lo(r)}", f"negs {lo(r)}, {lo(r)}", f"mvns {lo(r)}, {lo(r)}",
                         f"cmp {lo(r)}, #{r.randrange(256)}", f"cmn {lo(r)}, {lo(r)}", f"tst {lo(r)}, {lo(r)}",
                         f"adds {lo(r)}, #{r.randrange(256)}", f"subs {lo(r)}, #{r.randrange(256)}",
                         f"add {d(r)}, {s(r)}", f"mov {d(r)}, {s(r)}", f"cmp {s(r)}, {s(r)}"])
    if k < 10:
        o = r.choice(["cmp", "cmn", "tst", "teq"])
        return f"{o} {s(r)}, {s(r)}{shift(r)}" if r.random() < 0.6 else f"{o} {s(r)}, #{modimm(r)}"
    if k < 12:
        o = r.choice(["lsl", "lsr", "asr", "ror"]) + r.choice(["", "s"])
        return f"{o} {d(r)}, {s(r)}, {s(r)}" if r.random() < 0.5 else f"{o} {d(r)}, {s(r)}, #{r.randrange(1, 32)}"
    if k == 12: return f"rrx{r.choice(['','s'])} {d(r)}, {s(r)}"
    if k == 13: return r.choice([f"mov{r.choice(['','s'])} {d(r)}, #{modimm(r)}", f"mvn{r.choice(['','s'])} {d(r)}, #{modimm(r)}",
                                 f"movw {d(r)}, #{r.randrange(65536)}", f"movt {d(r)}, #{r.randrange(65536)}",
                                 f"mvn{r.choice(['','s'])} {d(r)}, {s(r)}{shift(r)}",
                                 f"addw {d(r)}, {s(r)}, #{r.randrange(4096)}", f"subw {d(r)}, {s(r)}, #{r.randrange(4096)}"])
    if k < 16:
        a, b, c = d(r), d(r), d(r)
        while b == a: b = d(r)
        return r.choice([f"mul {a}, {s(r)}, {s(r)}", f"mla {a}, {s(r)}, {s(r)}, {s(r)}", f"mls {a}, {s(r)}, {s(r)}, {s(r)}",
                         f"umull {a}, {b}, {s(r)}, {s(r)}", f"smull {a}, {b}, {s(r)}, {s(r)}",
                         f"umlal {a}, {b}, {s(r)}, {s(r)}", f"smlal {a}, {b}, {s(r)}, {s(r)}", f"umaal {a}, {b}, {s(r)}, {s(r)}",
                         f"sdiv {a}, {s(r)}, {s(r)}", f"udiv {a}, {s(r)}, {s(r)}",
                         f"smlal{r.choice(['bb','bt','tb','tt'])} {a}, {b}, {s(r)}, {s(r)}",
                         f"smlald{r.choice(['','x'])} {a}, {b}, {s(r)}, {s(r)}", f"smlsld{r.choice(['','x'])} {a}, {b}, {s(r)}, {s(r)}"])
    if k < 19:
        xy = r.choice(["bb", "bt", "tb", "tt"])
        return r.choice([f"smul{xy} {d(r)}, {s(r)}, {s(r)}", f"smla{xy} {d(r)}, {s(r)}, {s(r)}, {s(r)}",
                         f"smuad{r.choice(['','x'])} {d(r)}, {s(r)}, {s(r)}", f"smusd{r.choice(['','x'])} {d(r)}, {s(r)}, {s(r)}",
                         f"smlad{r.choice(['','x'])} {d(r)}, {s(r)}, {s(r)}, {s(r)}", f"smlsd{r.choice(['','x'])} {d(r)}, {s(r)}, {s(r)}, {s(r)}",
                         f"smulw{r.choice('bt')} {d(r)}, {s(r)}, {s(r)}", f"smlaw{r.choice('bt')} {d(r)}, {s(r)}, {s(r)}, {s(r)}",
                         f"smmul{r.choice(['','r'])} {d(r)}, {s(r)}, {s(r)}", f"smmla{r.choice(['','r'])} {d(r)}, {s(r)}, {s(r)}, {s(r)}",
                         f"smmls{r.choice(['','r'])} {d(r)}, {s(r)}, {s(r)}, {s(r)}",
                         f"usad8 {d(r)}, {s(r)}, {s(r)}", f"usada8 {d(r)}, {s(r)}, {s(r)}, {s(r)}"])
    if k < 22:
        pre = r.choice(["s", "q", "sh", "u", "uq", "uh"])
        op = r.choice(["add16", "asx", "sax", "sub16", "add8", "sub8"])
        return f"{pre}{op} {d(r)}, {s(r)}, {s(r)}"
    if k < 24:
        return r.choice([f"qadd {d(r)}, {s(r)}, {s(r)}", f"qsub {d(r)}, {s(r)}, {s(r)}", f"qdadd {d(r)}, {s(r)}, {s(r)}",
                         f"qdsub {d(r)}, {s(r)}, {s(r)}", f"sel {d(r)}, {s(r)}, {s(r)}", f"clz {d(r)}, {s(r)}",
                         f"rbit {d(r)}, {s(r)}", f"rev {d(r)}, {s(r)}", f"rev16 {d(r)}, {s(r)}", f"revsh {d(r)}, {s(r)}",
                         f"rev {lo(r)}, {lo(r)}", f"revsh {lo(r)}, {lo(r)}"])
    if k < 26:
        rot = r.choice(["", ", ror #8", ", ror #16", ", ror #24"])
        return r.choice([f"{o} {d(r)}, {s(r)}{rot}" for o in ["sxtb", "sxth", "uxtb", "uxth", "sxtb16", "uxtb16"]] +
                        [f"{o} {d(r)}, {s(r)}, {s(r)}{rot}" for o in ["sxtab", "sxtah", "uxtab", "uxtah", "sxtab16", "uxtab16"]])
    if k < 28:
        lsb = r.randrange(32); w = r.randrange(1, 33 - lsb)
        return r.choice([f"ssat {d(r)}, #{r.randrange(1,33)}, {s(r)}" + r.choice(["", f", lsl #{r.randrange(32)}", f", asr #{r.randrange(1,32)}"]),
                         f"usat {d(r)}, #{r.randrange(0,32)}, {s(r)}" + r.choice(["", f", lsl #{r.randrange(32)}", f", asr #{r.randrange(1,32)}"]),
                         f"ssat16 {d(r)}, #{r.randrange(1,17)}, {s(r)}", f"usat16 {d(r)}, #{r.randrange(0,16)}, {s(r)}",
                         f"sbfx {d(r)}, {s(r)}, #{lsb}, #{w}", f"ubfx {d(r)}, {s(r)}, #{lsb}, #{w}",
                         f"bfi {d(r)}, {s(r)}, #{lsb}, #{w}", f"bfc {d(r)}, #{lsb}, #{w}",
                         f"pkhbt {d(r)}, {s(r)}, {s(r)}" + r.choice(["", f", lsl #{r.randrange(1,32)}"]),
                         f"pkhtb {d(r)}, {s(r)}, {s(r)}, asr #{r.randrange(1,33)}"])
    if k < 32:  # loads/stores via r11 (scratch+128) and r12 (small index)
        sz = r.choice(["", "b", "h", "sb", "sh"])
        al = {"": 4, "b": 1, "h": 2, "sb": 1, "sh": 2}[sz]
        off = r.randrange(-128 // al, 124 // al) * al
        if r.random() < 0.15: off = r.randrange(-120, 120)   # unaligned (allowed for ldr/ldrh/str/strh)
        if r.random() < 0.25:
            return f"ldr{sz} {d(r)}, [r11, r12" + r.choice(["", ", lsl #1"]) + "]"
        if sz in ("sb", "sh") or r.random() < 0.5:
            return f"ldr{sz} {d(r)}, [r11, #{off}]"
        return f"str{sz[-1:] if sz else ''} {s(r)}, [r11, #{off}]"
    if k == 32:
        a, b = d(r), d(r)
        while b == a: b = d(r)
        off = r.randrange(-32, 30) * 4
        return r.choice([f"ldrd {a}, {b}, [r11, #{off}]", f"strd {s(r)}, {s(r)}, [r11, #{off}]"])
    if k == 33:
        regs = sorted(r.sample(range(11), r.randrange(1, 6)))
        lst = ", ".join(f"r{i}" for i in regs)
        return r.choice([f"ldmia r11, {{{lst}}}", f"stmia r11, {{{lst}}}", f"ldmdb r11, {{{lst}}}", f"stmdb r11, {{{lst}}}"])
    if k < 37:  # IT blocks
        n = r.randrange(1, 5)
        mask = "".join(r.choice("te") for _ in range(n - 1))
        c = r.choice(CONDS)
        inv = {"eq":"ne","ne":"eq","cs":"cc","cc":"cs","mi":"pl","pl":"mi","vs":"vc","vc":"vs","hi":"ls","ls":"hi","ge":"lt","lt":"ge","gt":"le","le":"gt"}
        lines = [f"it{mask} {c}"]
        for i in range(n):
            cc = c if i == 0 or mask[i - 1] == "t" else inv[c]
            body = r.choice([f"add{cc} {d(r)}, {s(r)}, {s(r)}", f"adds{cc} {d(r)}, {s(r)}, #{r.randrange(4096) & 0xFF}",
                             f"mov{cc} {d(r)}, #{r.randrange(256)}", f"sub{cc} {d(r)}, {s(r)}, {s(r)}",
                             f"cmp{cc} {s(r)}, {s(r)}", f"orr{cc} {d(r)}, {s(r)}, #{modimm(r)}",
                             f"mul{cc} {d(r)}, {s(r)}, {s(r)}", f"lsl{cc} {d(r)}, {s(r)}, #{r.randrange(1,32)}",
                             f"ldr{cc} {d(r)}, [r11, #{r.randrange(-32, 31) * 4}]", f"qadd{cc} {d(r)}, {s(r)}, {s(r)}"])
            lines.append(body)
        return "\n    ".join(lines)
    if k == 37:
        return r.choice([f"msr APSR_nzcvq, {s(r)}", f"msr APSR_g, {s(r)}", f"msr APSR_nzcvqg, {s(r)}", f"mrs {d(r)}, APSR"])
    # FP data movement mixed into the integer stream
    return gen_fp(r)

def gen_fp(r):
    k = r.randrange(30)
    a, b, c = sreg(r), sreg(r), sreg(r)
    if k < 10:
        o = r.choice(["vadd", "vsub", "vmul", "vnmul", "vdiv", "vmla", "vmls", "vnmla", "vnmls", "vfma", "vfms", "vfnma", "vfnms"])
        return f"{o}.f32 {a}, {b}, {c}"
    if k < 13:
        o = r.choice(["vabs", "vneg", "vsqrt", "vmov"])
        return f"{o}.f32 {a}, {b}"
    if k == 13:
        imm = r.choice(["1.0", "-1.0", "0.5", "2.0", "31.0", "-0.125", "1.5", "0.1875"])
        return f"vmov.f32 {a}, #{imm}"
    if k < 16:
        e = r.choice(["", "e"])
        return (f"vcmp{e}.f32 {a}, {b}" if r.random() < 0.7 else f"vcmp{e}.f32 {a}, #0") + "\n    vmrs APSR_nzcv, fpscr"
    if k < 19:
        return r.choice([f"vcvt.s32.f32 {a}, {b}", f"vcvt.u32.f32 {a}, {b}", f"vcvtr.s32.f32 {a}, {b}", f"vcvtr.u32.f32 {a}, {b}",
                         f"vcvt.f32.s32 {a}, {b}", f"vcvt.f32.u32 {a}, {b}"])
    if k == 19:
        t = r.choice(["s16", "u16", "s32", "u32"])
        bits = r.randrange(1, int(t[1:]) + 1)
        return r.choice([f"vcvt.{t}.f32 {a}, {a}, #{bits}", f"vcvt.f32.{t} {a}, {a}, #{bits}"])
    if k < 22:
        return r.choice([f"vcvtb.f32.f16 {a}, {b}", f"vcvtt.f32.f16 {a}, {b}", f"vcvtb.f16.f32 {a}, {b}", f"vcvtt.f16.f32 {a}, {b}"])
    if k < 24:
        return r.choice([f"vmov {a}, {s(r)}", f"vmov {d(r)}, {a}"])
    if k < 26:
        i = r.randrange(31)
        x, y = d(r), d(r)
        while y == x: y = d(r)
        return r.choice([f"vmov {x}, {y}, s{i}, s{i+1}", f"vmov s{i}, s{i+1}, {s(r)}, {s(r)}",
                         f"vmov {x}, {y}, d{r.randrange(16)}", f"vmov d{r.randrange(16)}, {s(r)}, {s(r)}"])
    if k < 28:
        off = r.randrange(-32, 31) * 4
        return r.choice([f"vldr {a}, [r11, #{off}]", f"vstr {a}, [r11, #{off}]", f"vldr d{r.randrange(16)}, [r11, #{off}]",
                         f"vstr d{r.randrange(16)}, [r11, #{off}]"])
    if k == 28:
        n = r.randrange(1, 8); f0 = r.randrange(0, 32 - n)
        return r.choice([f"vldmia r11, {{s{f0}-s{f0+n-1}}}", f"vstmia r11, {{s{f0}-s{f0+n-1}}}",
                         f"vldmdb r11!, {{s{f0}-s{f0+n-1}}}\n    add r11, r11, #{4*n}"])
    return f"vmrs {d(r)}, fpscr" if r.random() < 0.5 else f"vmsr fpscr, {s(r)}"

CM = False   # --cm (set in main)

def gen_int_only(r):
    while True:
        x = gen_int(r)
        if not x.lstrip().startswith("v"):
            return x

def make_test(seed, length, fp_bias, body_override=None):
    r = random.Random(seed)
    regs = [rint(r) for _ in range(13)]
    regs[11] = 0  # replaced at run time by scratch+128
    regs[12] = r.randrange(0, 31) * 4
    apsr = r.getrandbits(5) << 27 | r.getrandbits(4) << 16
    sregs = [rfp(r) for _ in range(32)]
    fpscr = (r.randrange(4) << 22) | (r.choice([0, 0, 1]) << 24) | (r.choice([0, 0, 1]) << 25) | (r.choice([0, 0, 1]) << 26)
    mem = [rint(r) for _ in range(64)]
    body = list(body_override) if body_override else []
    for _ in range(0 if body_override else length):
        if CM: body.append(gen_int_only(r))
        else: body.append(gen_fp(r) if r.random() < fp_bias else gen_int(r))
    words = regs + [apsr] + sregs + [fpscr] + mem
    data = "\n".join(f"    .word 0x{w:08x}" for w in words)
    insns = "\n    ".join(body)
    fp_in = "" if CM else """    ldr r1, [r0, #184]
    vmsr fpscr, r1
    add r1, r0, #56
    vldm r1, {s0-s31}
"""
    fp_out = "" if CM else """    vmrs r1, fpscr
    str r1, [r0, #184]
    add r1, r0, #56
    vstm r1, {s0-s31}
"""
    src = f"""    .syntax unified
    .thumb
    .data
    .align 2
    .global init
init:
{data}
    .text
    .global test_block
    .thumb_func
test_block:
    push {{r4-r11, lr}}
    ldr r0, =init
{fp_in}    ldr r1, [r0, #52]
    msr APSR_nzcvqg, r1
    ldr r12, [r0, #48]
    ldr r10, [r0, #40]
    ldr r9, [r0, #36]
    ldr r8, [r0, #32]
    ldr r7, [r0, #28]
    ldr r6, [r0, #24]
    ldr r5, [r0, #20]
    ldr r4, [r0, #16]
    ldr r3, [r0, #12]
    ldr r2, [r0, #8]
    ldr r1, [r0, #4]
    ldr r11, =scratch+128
    ldr r0, [r0, #0]
    {insns}
    push {{r0-r12}}
    mrs r1, APSR
    ldr r0, =out
    str r1, [r0, #52]
{fp_out}    movs r2, #0
1:  ldr r1, [sp, r2]
    str r1, [r0, r2]
    adds r2, r2, #4
    cmp r2, #52
    bne 1b
    add sp, sp, #52
    pop {{r4-r11, pc}}
    .ltorg
"""
    return src

def build(src, workdir, name):
    s = os.path.join(workdir, name + ".S"); e = os.path.join(workdir, name + ".elf")
    open(s, "w").write(src)
    fpflags = ["-mfloat-abi=soft"] if CM else ["-mfloat-abi=hard", "-mfpu=fpv4-sp-d16"]
    cmd = ["arm-none-eabi-gcc", "-mcpu=cortex-m4", "-mthumb"] + fpflags + ["-O1",
           "-nostdlib", "-ffreestanding", "-T", os.path.join(HERE, "link.ld"), os.path.join(HERE, "harness.c"), s, "-o", e]
    p = subprocess.run(cmd, capture_output=True, text=True)
    if p.returncode: return None, p.stderr
    return e, ""

def run_qemu(elf):
    p = subprocess.run(["qemu-system-arm", "-M", "mps2-an386", "-cpu", "cortex-m4", "-nographic", "-monitor", "none",
                        "-serial", "none", "-semihosting-config", "enable=on,target=native,userspace=on", "-kernel", elf],
                       capture_output=True, text=True, timeout=30)
    return p.stdout + p.stderr     # QEMU writes semihosting console output to stderr

def run_ours(runner, elf):
    extra = ["--no-fpu", "--num-irq", "64"] if CM else []
    p = subprocess.run([runner, "--max-cycles", "10000000"] + extra + [elf], capture_output=True, text=True, timeout=30)
    return p.stdout + (p.stderr if p.returncode not in (0,) else "")

NAMES = [f"r{i}" for i in range(13)] + ["APSR"] + [f"s{i}" for i in range(32)] + ["FPSCR"] + [f"mem[{i}]" for i in range(64)]

def one(args, i, workdir):
    for attempt in range(20):
        seed = args.seed * 100000 + i * 37 + attempt * 7919
        src = make_test(seed, args.len, args.fp)
        elf, err = build(src, workdir, f"t{i}")
        if elf: break
    else:
        return i, "BUILD", err
    q = run_qemu(elf).split()
    o = run_ours(args.runner, elf).split()
    if q == o: return i, "OK", ""
    diffs = []
    for k in range(max(len(q), len(o))):
        a = q[k] if k < len(q) else "-"; b = o[k] if k < len(o) else "-"
        if a != b: diffs.append(f"{NAMES[k] if k < len(NAMES) else k}: qemu={a} ours={b}")
    return i, "DIFF", f"seed={seed} file={os.path.join(workdir, f't{i}.S')}\n  " + "\n  ".join(diffs[:12])

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--runner", required=True)
    ap.add_argument("--count", type=int, default=100)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--len", type=int, default=40)
    ap.add_argument("--fp", type=float, default=0.25, help="fraction of FP instructions")
    ap.add_argument("--jobs", type=int, default=os.cpu_count() or 2)
    ap.add_argument("--keep", default=None)
    ap.add_argument("--body", default=None, help="run one test with these instructions (';'-separated)")
    ap.add_argument("--cm", action="store_true", help="F28388D CM: no FPU, 64 interrupts, integer/DSP only")
    args = ap.parse_args()
    global CM
    CM = args.cm
    if args.body:
        workdir = args.keep or tempfile.mkdtemp(prefix="m4f_diff_")
        os.makedirs(workdir, exist_ok=True)
        elf, err = build(make_test(args.seed, 0, 0, [x.strip() for x in args.body.split(";")]), workdir, "body")
        if not elf: print(err); sys.exit(2)
        q = run_qemu(elf).split(); o = run_ours(args.runner, elf).split()
        for k in range(max(len(q), len(o))):
            a = q[k] if k < len(q) else "-"; b = o[k] if k < len(o) else "-"
            if a != b or k in (13, 46): print(f"{NAMES[k] if k < len(NAMES) else k}: qemu={a} ours={b}{'' if a == b else '   <--'}")
        sys.exit(0 if q == o else 1)
    workdir = args.keep or tempfile.mkdtemp(prefix="m4f_diff_")
    os.makedirs(workdir, exist_ok=True)
    bad = 0
    with cf.ThreadPoolExecutor(args.jobs) as ex:
        for i, st, msg in ex.map(lambda i: one(args, i, workdir), range(args.count)):
            if st != "OK":
                bad += 1
                print(f"[{st}] test {i}: {msg}")
    print(f"{args.count - bad}/{args.count} identical (workdir {workdir})")
    sys.exit(1 if bad else 0)

if __name__ == "__main__":
    main()
