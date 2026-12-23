// SPDX-License-Identifier: Apache-2.0
// CPU monitor tool of ti_f28388d: the registers of CPU1, CPU2 and the CM side by side in the
// processor window (library/monitor/gui/web/cpu.html). Draws the values of monitor.yaml next to it
// by their group (cpu1, cpu2, cm), so a new value there appears here by itself.
"use strict";
(function () {
  const TITLE = { cpu1: "CPU1 · C28x", cpu2: "CPU2 · C28x", cm: "CM · Cortex-M4F" };
  const SKIP = /_(halted|stop|state|running|cycles|instructions|exception)$/;   // shown as badges
  let root = null, comp = null, prev = {};
  const g = (n) => DT.get(comp, n);
  function state(c) {
    if (g(c + "_dbg_halted")) return ["debug: durdu", "warn"];
    if (c === "cm") return [["resette", "boot bekliyor", g("cm_dbg_idle") ? "uyuyor (WFI)" : "çalışıyor", "durdu"][g("cm_state")] || "—", g("cm_state") === 2 ? "ok" : ""];
    if (c === "cpu2" && !g("cpu2_running")) return ["resette", ""];
    return [["çalışıyor", "IDLE", "ESTOP", "VERİ YOLU HATASI", "ESTOP"][g(c + "_stop")] || "—", g(c + "_stop") > 1 ? "bad" : "ok"];
  }
  function column(c) {
    const [st, cls] = state(c);
    let h = `<div style="flex:1;min-width:270px"><h3>${TITLE[c]}</h3>
      <div style="display:flex;gap:6px;flex-wrap:wrap;margin-bottom:6px"><span class="badge ${cls}">${st}</span>
      <span class="badge mono">komut ${g(c + "_instructions")}</span></div><table>`;
    const arr = {};
    for (const ch of DT.layout.channels) {
      if (ch.c !== comp || ch.g !== c || SKIP.test(ch.n)) continue;
      const a = /^(.*)\[(\d+)\]$/.exec(ch.n), v = g(ch.n);
      const flash = prev[ch.n] !== undefined && prev[ch.n] !== v ? " flash" : "";
      prev[ch.n] = v;
      if (a) { (arr[a[1]] = arr[a[1]] || []).push([a[2], DT.fmt(ch, v), flash]); continue; }
      h += `<tr title="${DT.esc(ch.d || "")}"><td>${ch.n.slice(c.length + 1).toUpperCase()}</td><td class="v${flash}">${DT.fmt(ch, v)}</td><td>${DT.fields(ch, v)}</td></tr>`;
    }
    h += "</table>";
    const label = { xar: "XAR", rh: "R", rl: "R", r: "R", s: "S" }, tail = { rh: "H", rl: "L" };
    for (const [n, l] of Object.entries(arr)) {
      const k = n.slice(c.length + 1);
      h += `<div class="mono" style="display:grid;grid-template-columns:repeat(2,1fr);gap:1px 10px;margin-top:6px;font-size:12px">` +
        l.map(([i, t, f]) => `<span class="${f.trim()}"><span class="muted">${label[k] || k}${i}${tail[k] || ""}</span> ${t}</span>`).join("") + "</div>";
    }
    return h + "</div>";
  }
  function render() {
    if (!root || !DT.layout) return;
    root.innerHTML = `<h3>CPU monitör aracı · ${comp} (TMS320F28388D)</h3>
      <div style="display:flex;gap:8px;flex-wrap:wrap;margin-bottom:8px"><span class="badge mono">SYSCLK ${DT.si(g("sysclk_hz"), "Hz")}</span>
      <span class="badge mono">CMCLK ${DT.si(g("cmclk_hz"), "Hz")}</span>${g("in_reset") ? '<span class="badge bad">XRSn: resette</span>' : ""}</div>
      <div style="display:flex;gap:14px;flex-wrap:wrap">${["cpu1", "cpu2", "cm"].map(column).join("")}</div>`;
  }
  let pending = false;
  window.DT_PLUGINS = window.DT_PLUGINS || {};
  window.DT_PLUGINS.ti_f28388d = {
    mount(el, c) { root = el; comp = c; prev = {}; render(); },
    update() { if (pending) return; pending = true; requestAnimationFrame(() => { pending = false; render(); }); },
  };
})();
