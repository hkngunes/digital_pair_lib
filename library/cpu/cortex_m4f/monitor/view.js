// SPDX-License-Identifier: Apache-2.0
// CPU monitor tool of cortex_m4f: the register panel of the processor window.
// Loaded by library/monitor/gui/web/cpu.html for a board whose cpu_view.cpu has type cortex_m4f.
// Knows the values of monitor.yaml next to it (r0..r12, sp, lr, pc, xpsr, nvic words, scb, fpu).
// Another processor (c28x ...) supplies its own view.js with the same mount()/update() interface.
"use strict";
(function () {
  const EXC = { 1: "Reset", 2: "NMI", 3: "HardFault", 4: "MemManage", 5: "BusFault", 6: "UsageFault", 11: "SVCall",
                12: "DebugMon", 14: "PendSV", 15: "SysTick" };
  let root = null, comp = null, lastInsn = null, lastWall = null, mips = null, prevVals = {};
  const g = (n) => DT.get(comp, n);
  function excName(n) {
    if (n === 0) return "Thread modu";
    if (n < 16) return EXC[n] || "istisna " + n;
    const irq = n - 16, src = DT.sources(`${comp}.irq[${irq}]`);
    return `IRQ ${irq}` + (src.length ? " (" + src.join(", ") + ")" : "");
  }
  function bitsList(name) {
    const out = [];
    for (let w = 0; w < 8; w++) { const v = g(`${name}[${w}]`); if (!v) continue; for (let b = 0; b < 32; b++) if ((v >>> b) & 1) out.push(w * 32 + b); }
    return out;
  }
  function row(label, name, extra) {
    const v = g(name), ch = DT.chan[comp + "." + name] || {};
    const ch2 = prevVals[name] !== undefined && prevVals[name] !== v ? " flash" : "";
    return `<tr><td>${label}</td><td class="v${ch2}">${DT.fmt(ch, v)}</td><td>${extra || DT.fields(ch, v)}</td></tr>`;
  }
  function render() {
    if (!root) return;
    const st = g("state"), stNames = ["çalışıyor", "uyuyor (WFI/WFE)", "KİLİTLENDİ (lockup)", "durdu"];
    const insn = g("instructions"), now = performance.now();
    if (lastInsn !== null && now - lastWall > 400) { mips = (insn - lastInsn) / ((now - lastWall) / 1000) / 1e6; lastInsn = insn; lastWall = now; }
    if (lastInsn === null) { lastInsn = insn; lastWall = now; }
    const exc = g("exception");
    const act = bitsList("active"), pend = bitsList("pending"), en = bitsList("enabled");
    const cls = st === 2 ? "bad" : st === 1 ? "warn" : "ok";
    let h = `<h3>CPU monitör aracı · ${comp} (cortex_m4f)</h3>
      <div style="display:flex;gap:8px;flex-wrap:wrap;margin-bottom:8px">
        <span class="badge ${cls}">${stNames[st] || "—"}</span>
        <span class="badge">${excName(exc)}</span>
        <span class="badge mono">${DT.si(g("cpu_hz"), "Hz")}</span>
        <span class="badge mono">${mips !== null ? mips.toFixed(2) + " M komut/s (duvar)" : ""}</span>
        <span class="badge mono">çevrim ${g("cycles")} · komut ${insn}</span>
      </div>
      <div style="display:flex;gap:12px;flex-wrap:wrap">
      <div style="flex:1;min-width:300px"><table>`;
    for (let i = 0; i < 13; i++) h += row("R" + i, "r" + i, `<span class="muted">${DT.sym(g("r" + i))}</span>`);
    h += row("SP (R13)", "sp", "") + row("LR (R14)", "lr", `<span class="muted">${DT.sym((g("lr") || 0) & ~1)}</span>`) +
         row("PC (R15)", "pc", `<b>${DT.sym(g("pc"))}</b>`) + row("xPSR", "xpsr") + "</table></div>";
    h += `<div style="flex:1;min-width:300px"><table>` + row("MSP", "msp", "") + row("PSP", "psp", "") + row("CONTROL", "control") +
         row("PRIMASK", "primask", "") + row("BASEPRI", "basepri", "") + row("FAULTMASK", "faultmask", "") +
         row("VTOR", "vtor", "") + row("ICSR", "icsr") + "</table>";
    const cfsr = g("cfsr"), hfsr = g("hfsr");
    h += `<h3 style="margin-top:10px">Hatalar</h3><table>` + row("CFSR", "cfsr") + row("HFSR", "hfsr") +
         (cfsr & 0x8000 ? row("BFAR", "bfar", "") : "") + (cfsr & 0x80 ? row("MMFAR", "mmfar", "") : "") + "</table>";
    if (!cfsr && !hfsr) h += `<div class="muted">Hata yok</div>`;
    h += `<h3 style="margin-top:10px">SysTick</h3><table>` + row("CTRL", "systick_ctrl") + row("LOAD", "systick_load", "") + row("VAL", "systick_val", "") + "</table></div></div>";
    h += `<h3 style="margin-top:10px">NVIC</h3><table>
      <tr><td>Aktif</td><td>${act.map((e) => `<span class="chip set">${excName(e)}</span>`).join("") || "<span class='muted'>—</span>"}</td></tr>
      <tr><td>Bekleyen</td><td>${pend.map((e) => `<span class="chip">${excName(e)}</span>`).join("") || "<span class='muted'>—</span>"}</td></tr>
      <tr><td>Etkin IRQ</td><td>${en.map((i) => `<span class="chip" title="${DT.esc(DT.sources(comp + ".irq[" + i + "]").join(", "))}">${i}</span>`).join("") || "<span class='muted'>—</span>"}</td></tr></table>`;
    h += `<h3 style="margin-top:10px">FPU</h3><div class="mono" style="display:grid;grid-template-columns:repeat(4,1fr);gap:2px 10px">`;
    for (let i = 0; i < 32; i++) h += `<span><span class="muted">S${i}</span> ${DT.f32(g(`s[${i}]`) || 0).toPrecision(6)}</span>`;
    h += `</div><table>${row("FPSCR", "fpscr")}</table>`;
    root.innerHTML = h;
    prevVals = {};
    for (const k of ["r0","r1","r2","r3","r4","r5","r6","r7","r8","r9","r10","r11","r12","sp","lr","pc","xpsr","msp","psp","control","primask","basepri","faultmask","icsr","cfsr","hfsr"]) prevVals[k] = g(k);
  }
  let pending = false;
  window.DT_PLUGINS = window.DT_PLUGINS || {};
  window.DT_PLUGINS.cortex_m4f = {
    mount(el, c) { root = el; comp = c; render(); },
    update() { if (pending) return; pending = true; requestAnimationFrame(() => { pending = false; render(); }); },
  };
})();
