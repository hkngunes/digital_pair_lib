// Shared code of the monitor windows: data stream, formatting, commands, top bar.
"use strict";
const DT = {
  layout: null, v: {}, h: {}, rings: {}, ringIdx: {}, symbols: [], chan: {}, status: "waiting", sim: null,
  _full: [], _upd: [], prev: {}, prevT: 0,
};
window.DT = DT;   // a top-level const is not a window property; embedded panes reach it as parent.DT

// Embedded pane (iframe of the single page, URL ?embed): no own top bar and no own data stream;
// the page that holds the panes runs one stream and passes every message on (DT.subscribe).
DT.embedded = window.parent !== window && new URLSearchParams(location.search).has("embed");
if (DT.embedded) document.documentElement.classList.add("embed");

DT.connect = function (onFull, onUpdate) {
  if (onFull) DT._full.push(onFull);
  if (onUpdate) DT._upd.push(onUpdate);
  if (DT._started) return;
  DT._started = true;
  const host = DT._host();
  if (host) {                               // share the holding page's stream
    const f = (m) => DT._onmsg(m);
    host.subscribe(f);
    addEventListener("pagehide", () => host.unsubscribe(f));
    return;
  }
  const es = new EventSource("/api/stream");
  DT._es = es;
  es.onmessage = (e) => DT._onmsg(JSON.parse(e.data));
  es.onerror = () => DT._onmsg({ type: "error" });
};
DT._host = function () {
  if (!DT.embedded) return null;
  try { const p = window.parent.DT; return p && p.subscribe ? p : null; } catch (e) { return null; }
};
DT._subs = [];
DT.subscribe = function (f) {             // f gets every message; a late subscriber first gets the current state
  DT._subs.push(f);
  if (DT._gotFull) f({ type: "full", layout: DT.layout, v: Object.assign({}, DT.v), h: DT.h, status: DT.status, sim: DT.sim,
                        symbols: DT.symbols, rings: Object.assign({}, DT.rings) });
  if (!DT._started) DT.connect();
};
DT.unsubscribe = (f) => { DT._subs = DT._subs.filter((x) => x !== f); };
DT._onmsg = function (m) {
  if (m.type === "full") {
    DT._gotFull = true;
    DT.layout = m.layout; DT.v = Object.assign({}, m.v || {}); DT.h = m.h || {}; DT.status = m.status; DT.sim = m.sim;
    DT.symbols = m.symbols || []; DT.chan = {}; DT.ringIdx = {}; DT.rings = {};
    if (DT.layout) {
      for (const c of DT.layout.channels) DT.chan[c.c + "." + c.n] = c;
      DT.layout.rings.forEach((r, i) => { DT.ringIdx[(r.c ? r.c + "." : "") + r.n] = i; });
      for (const [k, t] of Object.entries(m.rings || {})) DT.rings[k] = t;
      DT.comps = {}; for (const c of DT.layout.components) DT.comps[c.id] = c;
    }
    DT._full.forEach((f) => f());
  } else if (m.type === "update") {
    DT.prev = Object.assign({}, DT.v); DT.prevH = DT.h;
    Object.assign(DT.v, m.v); DT.h = m.h; DT.status = m.h.status;
    DT.newText = {};
    for (const [k, t] of Object.entries(m.r || {})) { DT.rings[k] = ((DT.rings[k] || "") + t).slice(-65536); DT.newText[k] = t; }
    DT._upd.forEach((f) => f(m));
  } else if (m.type === "error") {
    DT.status = "bağlantı yok";
  }
  DT._bar();
  for (const f of DT._subs.slice()) {
    try { f(m); } catch (e) { DT.unsubscribe(f); }   // pane closed or reloaded
  }
};

DT.get = (comp, name) => DT.v[comp + "." + name];
DT.ring = (name) => { const i = DT.ringIdx[name]; return i === undefined ? null : String(i); };
DT.cmd = (s) => fetch("/api/cmd", { method: "POST", body: JSON.stringify({ cmd: s }) });
DT.power = (a) => fetch("/api/power", { method: "POST", body: JSON.stringify({ action: a }) });
DT.view = () => (DT.layout && DT.layout.view) || {};

DT.hex = (v, w) => (v === null || v === undefined) ? "—" : "0x" + Number(v).toString(16).toUpperCase().padStart(w || 8, "0");
DT.f32 = (bits) => { const b = new DataView(new ArrayBuffer(4)); b.setUint32(0, bits >>> 0); return b.getFloat32(0); };
DT.si = (v, unit) => {
  if (v === null || v === undefined) return "—";
  const a = Math.abs(v);
  if (unit === "Hz" || unit === "baud") {
    if (a >= 1e6) return (v / 1e6).toFixed(a % 1e6 ? 3 : 0) + " M" + unit;
    if (a >= 1e3) return (v / 1e3).toFixed(a % 1e3 ? 3 : 0) + " k" + unit;
    return v + " " + unit;
  }
  if (unit === "s") return v.toFixed(4) + " s";
  return (Number.isInteger(v) ? v : v.toPrecision(6)) + (unit ? " " + unit : "");
};
DT.fmt = function (ch, v) {
  if (v === null || v === undefined) return "—";
  if (ch.e) return ch.e[v] !== undefined ? ch.e[v] : String(v);
  switch (ch.f) {
    case "bool": return v ? "1" : "0";
    case "dec": return String(v);
    case "bin8": return Number(v).toString(2).padStart(8, "0");
    case "f32": return DT.f32(v).toPrecision(7);
    case "hex": return ch.t === "u64" ? "0x" + BigInt(v).toString(16).toUpperCase() : DT.hex(v);
  }
  if (ch.t === "f64") return DT.si(v, ch.u);
  return String(v);
};
DT.fields = function (ch, v) {
  if (!ch.fl || v === null || v === undefined) return "";
  return ch.fl.map((f) => {
    const x = Math.floor(v / 2 ** f.l) % 2 ** f.w;
    return `<span class="chip ${x ? "set" : ""}" title="${(f.d || "").replace(/"/g, "&quot;")}">${f.n}=${f.w > 4 ? "0x" + x.toString(16) : x}</span>`;
  }).join("");
};
DT.sym = function (addr) {
  const s = DT.symbols; if (!s.length || addr === null || addr === undefined) return "";
  let lo = 0, hi = s.length - 1, best = -1;
  while (lo <= hi) { const m = (lo + hi) >> 1; if (s[m][0] <= addr) { best = m; lo = m + 1; } else hi = m - 1; }
  if (best < 0) return "";
  const [a, size, name] = s[best];
  if (addr !== a && (!size || addr >= a + size || addr < 0x400)) return "";   // not inside a symbol (or in the vector table)
  return addr === a ? name : name + "+0x" + (addr - a).toString(16);
};
DT.esc = (s) => String(s).replace(/[&<>"]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" }[c]));

// Who drives an IRQ line / what is wired to an endpoint, from the board file's connections.
DT.sources = function (endpoint) {
  const out = [];
  for (const c of (DT.layout ? DT.layout.connections : [])) {
    const to = Array.isArray(c.to) ? c.to : [c.to];
    if (to.includes(endpoint)) (Array.isArray(c.from) ? c.from : [c.from]).forEach((f) => out.push(f));
  }
  return out;
};
DT.partners = function (endpoint) {   // everything sharing a connection with endpoint (+ pmc)
  const out = [];
  for (const c of (DT.layout ? DT.layout.connections : [])) {
    const fr = Array.isArray(c.from) ? c.from : [c.from], to = Array.isArray(c.to) ? c.to : [c.to];
    if (fr.includes(endpoint)) to.forEach((x) => out.push({ ep: x, pmc: c.pmc, dir: "to" }));
    if (to.includes(endpoint)) fr.forEach((x) => out.push({ ep: x, pmc: c.pmc, dir: "from" }));
  }
  return out;
};

// ---- top bar -----------------------------------------------------------------------------
DT.bar = function (title) {
  if (DT.embedded) return;
  const b = document.createElement("div");
  b.id = "bar";
  b.innerHTML = `<span class="title">${title}</span>
    <span class="nav"><a href="/" title="Üç görünüm tek sayfada">Tek sayfa</a><a href="/board" target="dt_board">Kart</a><a href="/cpu" target="dt_cpu">İşlemci</a><a href="/units" target="dt_units">Birimler</a><a href="/debug" target="dt_debug">Debug</a></span>
    <span id="b-st" class="st">bekleniyor</span>
    <span class="mono" id="b-t"></span><span class="muted mono" id="b-rt"></span>
    <span class="grow"></span>
    <span class="muted">Hız</span>
    <button data-s="0.1">×0.1</button><button data-s="1">×1</button><button data-s="10">×10</button><button data-s="0">en hızlı</button>
    <button id="b-pause">Duraklat</button>
    <button id="b-dbg" title="Debug: durdur, adım adım ilerle, kesme noktası koy (tek sayfada sol üstte açılır)">Debug</button>
    <button id="b-power" title="Simülatörü kapatıp yeniden başlatır (güç ver/kes)">Güç: yeniden başlat</button>`;
  document.body.prepend(b);
  b.querySelectorAll("button[data-s]").forEach((x) => x.onclick = () => DT.cmd("sim speed " + x.dataset.s));
  b.querySelector("#b-pause").onclick = () => DT.cmd(DT.status === "paused" ? "sim resume" : "sim pause");
  b.querySelector("#b-power").onclick = () => DT.power("restart");
  b.querySelector("#b-dbg").onclick = () => (DT.toggleDebug ? DT.toggleDebug() : window.open("/debug", "dt_debug", "width=1300,height=900"));
};
// Debugger keys (F5 devam, F6 durdur, F7 komut, F10/F11 satır, Shift+F11 çık) reach the debug pane
// from every pane of the single page; the single page (all.html) sets DT.dbgKey.
if (DT.embedded && !/\/debug/.test(location.pathname)) {
  addEventListener("keydown", (e) => {
    if (!/^F(5|6|7|10|11)$/.test(e.key)) return;
    try { if (window.parent.DT.dbgKey && window.parent.DT.dbgKey(e)) e.preventDefault(); } catch (x) { /* not ours */ }
  });
}
DT._bar = function () {
  const st = document.getElementById("b-st"); if (!st) return;
  const names = { running: "çalışıyor", paused: "duraklatıldı", halted: "debug: durdu", finished: "bitti", stopped: "durdu",
                  waiting: "simülatör bekleniyor" };
  st.textContent = names[DT.status] || DT.status; st.className = "st " + DT.status;
  const h = DT.h || {};
  document.getElementById("b-t").textContent = h.sim_time_s !== undefined ? "t = " + h.sim_time_s.toFixed(3) + " s" : "";
  document.getElementById("b-rt").textContent = h.rt_factor !== undefined ?
    `gerçek zamanın ×${h.rt_factor.toFixed(2)}` + (h.speed ? ` (hedef ×${h.speed})` : " (sınırsız)") : "";
  document.querySelectorAll("#bar button[data-s]").forEach((x) => x.classList.toggle("on", Number(x.dataset.s) === h.speed));
  const p = document.getElementById("b-pause"); if (p) p.textContent = DT.status === "paused" ? "Devam" : "Duraklat";
  const d = document.getElementById("b-dbg"); if (d) d.classList.toggle("on", !!DT.debugShown || DT.status === "halted");
};

// ---- tooltip -----------------------------------------------------------------------------
DT.tip = (function () {
  let el = null;
  return {
    show(html, ev) {
      if (!el) { el = document.createElement("div"); el.className = "tip"; document.body.appendChild(el); }
      el.innerHTML = html; el.style.display = "block";
      el.style.left = Math.min(ev.clientX + 14, innerWidth - 370) + "px"; el.style.top = (ev.clientY + 14) + "px";
    },
    hide() { if (el) el.style.display = "none"; },
  };
})();

// ---- pins (shared by the board and the processor windows) ---------------------------------
DT.pin = function (name) {   // "PF1" -> live state of that pad
  const m = /^P([A-F])([0-7])$/.exec(name || ""); if (!m) return null;
  const cv = DT.view().cpu_view || {}; const comp = (cv.gpio || {})[m[1]]; if (!comp) return null;
  const bit = Number(m[2]);
  const g = (n) => DT.get(comp, n + "[" + bit + "]");
  const r = { name, comp, bit, pad: g("pad"), drive: g("drive"), mode: g("mode"), pmc: g("pmc") };
  const pk = DT.layout && DT.layout.package ? DT.layout.package.pins.find((p) => p.name === name) : null;
  r.pkg = pk;
  const wired = DT.partners(`${comp}.alt[${bit}]`).filter((p) => p.dir === "from");
  const ins = DT.partners(`${comp}.din[${bit}]`).filter((p) => p.dir === "to");
  const net = DT.partners(`${comp}.pad[${bit}]`).map((p) => p.ep);
  r.net = net;
  const modes = ["kapalı", "giriş", "çıkış", "alt", "analog"];
  let fn = modes[r.mode] || "—";
  if (r.mode === 3) {
    const w = wired.find((p) => p.pmc === r.pmc);
    const pkn = pk && pk.af ? pk.af[r.pmc] : null;
    fn = (pkn || ("PCTL " + r.pmc)) + (w || ins.length ? "" : " *");
    r.unwired = !w && !ins.length;
    r.wiredTo = w ? w.ep : (ins.length ? ins.map((x) => x.ep).join(", ") : null);
  } else if (r.mode === 4 && pk && pk.analog) fn = pk.analog;
  r.func = fn;
  return r;
};
DT.padColor = (p) => !p ? "#555" : p.pad === 1 ? "#ffcc33" : p.pad === 0 ? "#3d6ea8" : p.pad === 3 ? "#ff5a5a" : "#4a525c";
DT.pinTip = function (p) {
  if (!p) return "";
  const st = ["düşük (0)", "yüksek (1)", "boşta", "ÇAKIŞMA"][p.pad] || "—";
  const dr = ["sürmüyor", "pull-down", "pull-up", "0 sürüyor", "1 sürüyor"][p.drive] || "—";
  let s = `<b>${p.name}</b>${p.pkg ? " · bacak " + p.pkg.n : ""}<br>Seviye: ${st}<br>MCU: ${dr}<br>Fonksiyon: ${DT.esc(p.func)}`;
  if (p.wiredTo) s += `<br>İkizde: ${DT.esc(p.wiredTo)}`;
  if (p.unwired) s += `<br><span class="muted">* Kart dosyasında bu fonksiyon pine bağlı değil: pin sürülmez, birim karşı uca doğrudan (çerçeve seviyesinde) bağlı olabilir (ör. UART0 - ICDI).</span>`;
  if (p.net.length) s += `<br>Telde: ${DT.esc(p.net.join(", "))}`;
  if (p.pkg && p.pkg.af) s += `<br><span class="muted">PCTL: ${Object.entries(p.pkg.af).map(([k, v]) => k + "=" + v).join(" ")}</span>`;
  return s;
};
