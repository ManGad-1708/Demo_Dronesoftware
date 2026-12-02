/* SAR Autonomy showcase: charts, governor calculator, flight replay. No dependencies. */
"use strict";

const $ = (s, el = document) => el.querySelector(s);
const css = (name) => getComputedStyle(document.documentElement).getPropertyValue(name).trim();
const fmt = (v, d = 2) => (Number.isFinite(v) ? v.toFixed(d) : "∞");
const SVG = "http://www.w3.org/2000/svg";
const G = 9.81;

function el(tag, attrs = {}, parent) {
  const e = document.createElementNS(SVG, tag);
  for (const [k, v] of Object.entries(attrs)) e.setAttribute(k, v);
  if (parent) parent.appendChild(e);
  return e;
}
function h(tag, attrs = {}, html = "") {
  const e = document.createElement(tag);
  for (const [k, v] of Object.entries(attrs)) e.setAttribute(k, v);
  if (html) e.innerHTML = html;
  return e;
}

/* ───────────── tooltip ───────────── */
const tip = $("#tip");
function showTip(html, x, y) {
  tip.innerHTML = html;
  tip.hidden = false;
  const r = tip.getBoundingClientRect();
  let left = x + 14, top = y + 14;
  if (left + r.width > innerWidth - 8) left = x - r.width - 14;
  if (top + r.height > innerHeight - 8) top = y - r.height - 14;
  tip.style.left = left + "px";
  tip.style.top = top + "px";
}
const hideTip = () => { tip.hidden = true; };

/* ───────────── scales ───────────── */
function niceTicks(lo, hi, n = 5) {
  const span = hi - lo || 1;
  const step0 = span / n;
  const mag = 10 ** Math.floor(Math.log10(step0));
  const step = [1, 2, 2.5, 5, 10].map((m) => m * mag).find((s) => s >= step0);
  const out = [];
  for (let v = Math.ceil(lo / step) * step; v <= hi + 1e-9; v += step) out.push(+v.toFixed(10));
  return out;
}
const lin = (d0, d1, r0, r1) => (v) => r0 + ((v - d0) / (d1 - d0)) * (r1 - r0);

/** Axes frame shared by every chart. Returns {svg, x, y, W, H, m}. */
function frame(host, { xmin, xmax, ymin, ymax, xlabel, ylabel, xticks, yticks }) {
  host.innerHTML = "";
  const W = host.clientWidth, H = host.clientHeight;
  const m = { l: 46, r: 16, t: 10, b: 36 };
  const svg = el("svg", { viewBox: `0 0 ${W} ${H}`, role: "img" }, host);
  const x = lin(xmin, xmax, m.l, W - m.r), y = lin(ymin, ymax, H - m.b, m.t);
  const g = el("g", { class: "grid" }, svg);
  for (const t of yticks || niceTicks(ymin, ymax)) {
    el("line", { x1: m.l, x2: W - m.r, y1: y(t), y2: y(t) }, g);
    el("text", { x: m.l - 8, y: y(t) + 4, "text-anchor": "end" }, svg).textContent = t;
  }
  for (const t of xticks || niceTicks(xmin, xmax, 6)) {
    el("text", { x: x(t), y: H - m.b + 16, "text-anchor": "middle" }, svg).textContent = t;
  }
  el("line", { x1: m.l, x2: W - m.r, y1: y(ymin), y2: y(ymin), class: "axis", stroke: css("--axis") }, svg);
  if (xlabel) el("text", { x: (m.l + W - m.r) / 2, y: H - 4, "text-anchor": "middle" }, svg).textContent = xlabel;
  if (ylabel) el("text", { x: 12, y: (m.t + H - m.b) / 2, transform: `rotate(-90 12 ${(m.t + H - m.b) / 2})`, "text-anchor": "middle" }, svg).textContent = ylabel;
  return { svg, x, y, W, H, m };
}
const pathD = (pts) => pts.map((p, i) => (i ? "L" : "M") + p[0].toFixed(1) + "," + p[1].toFixed(1)).join("");

/* ───────────── component cards ───────────── */
const CARDS = [
  ["Discovery and mission gating", "discovery.py",
   "Probes the flight controller and sensors, writes the Capability Manifest, picks the estimator, and allows or blocks indoor, outdoor, high-speed and night missions.",
   "<b>Correct manifest</b> for both drones with no manual edits"],
  ["Onboarding (system identification)", "onboarding.py · vehicle_model.py",
   "An automatic ~90 s flight that measures hover thrust, latency, rate-loop lag and drag, then derives tilt and acceleration limits into the Vehicle Model.",
   "Hover thrust <b>within 0.1 %</b>, latency within 8 ms, drag within 6 %"],
  ["Position controller + L1 adaptive", "control.py · pilot.py · trajectory.py",
   "Commands collective thrust and body rates. Every gain comes from the Vehicle Model; an L1 term estimates and cancels wind and payload forces.",
   "Wind RMS error <b>0.40 m with L1</b> vs 0.51 m without"],
  ["Runtime assurance (Simplex)", "assurance.py",
   "Watches tracking error, tilt, NaNs and estimator health, and switches to a conservative hold-position controller when any bound is crossed.",
   "Estimator fault injected → <b>hold, land, report</b>"],
  ["Speed governor", "governor.py",
   "Caps speed so the drone can always stop within what it currently sees, using live sensing range, latency and braking from the model.",
   "v_max <b>5.8 → 2.8 → 1.5 m/s</b> in clear, 8 m and 5 m fog"],
  ["Perception and mapping", "perception.py · mapping.py · sensors.py",
   "Fuses depth or LiDAR frames (each with its capture-time pose) into an occupancy grid and distance field, and estimates the live sensing range from fog.",
   "Maps <b>99 %+</b> of each test building"],
  ["Planning and navigation", "planning.py · navigation.py",
   "A* with clearance-preserving shortcuts, continuous re-checks and replanning, a tight-passage mode for doorways, and frontier exploration.",
   "<b>20 / 20</b> unknown obstacle courses, zero collisions"],
  ["Indoor/outdoor estimation", "estimation.py",
   "Anchors drifting odometry to GNSS when it is good, freezes the correction indoors, and re-acquires with a slew limit so the estimate never jumps.",
   "Largest estimate jump at the doorway: <b>6 cm</b>"],
  ["Victim detection and tracking", "perception_sar.py",
   "Classical thermal person detector, depth or ground-plane geolocation, and a tracker that confirms a victim only from several viewpoints.",
   "Thermal <b>P 0.91 / R 0.99</b>, position error 0.17 m"],
  ["Mission behaviour tree + monitors", "bt.py · sar_mission.py",
   "Pre-flight fingerprint, transit, search, re-observe, confirm, report. Monitors for battery, datalink, faults, operator and time budget interrupt it.",
   "<b>39 / 40</b> victims; all 4 injected events handled"],
  ["Ground station", "gcs.py",
   "Operator commands (pause, resume, go-to, return, land) over a link that can drop, a detections feed, and a self-contained HTML replay.",
   "Pause / resume / go-to / RTL <b>all pass</b>"],
  ["Flight backends", "sim/ · flight_interface*.py · px4_bridge.py · ros2_ws/",
   "Two independent simulators (NumPy, MuJoCo with ray-cast sensors) behind one FlightInterface; a PX4 bridge with NED/FRD conversions.",
   "Same code on both sims; <b>PX4 SITL hover passes</b>"],
];
$("#cards").append(...CARDS.map(([t, f, p, r]) => h("div", { class: "card" }, `<h4>${t}</h4><div class="file">${f}</div><p>${p}</p><div class="res">${r}</div>`)));

/* ───────────── latency scatter ───────────── */
const LAT = {
  numpy: [["rand00 octo 0.90 kg",66,62],["rand01 hex 6.90 kg",44,42],["rand02 octo 0.98 kg",24,19],["rand03 octo 0.81 kg",29,25],["rand04 octo 1.85 kg",31,26],["rand05 octo 4.50 kg",21,18],["rand06 hex 1.12 kg",41,36],["rand07 octo 5.88 kg",74,68],["rand08 octo 7.70 kg",41,39],["rand09 hex 0.94 kg",79,75],["rand10 octo 0.75 kg",73,70],["rand11 quad 1.78 kg",28,23],["rand12 hex 6.82 kg",24,22],["rand13 octo 5.19 kg",18,15],["rand14 quad 1.18 kg",66,62],["rand15 octo 4.61 kg",40,37],["rand16 hex 1.45 kg",76,71],["rand17 octo 0.65 kg",59,55],["rand18 octo 3.43 kg",55,52],["rand19 hex 6.41 kg",54,50]],
  mujoco: [["rand00 octo 0.90 kg",70,62],["rand01 hex 6.90 kg",46,42],["rand02 octo 0.98 kg",26,19],["rand03 octo 0.81 kg",31,25],["rand04 octo 1.85 kg",32,26],["rand05 octo 4.50 kg",21,18],["rand06 hex 1.12 kg",42,36],["rand07 octo 5.88 kg",74,68]],
};
const LAT_SERIES = [["numpy", "NumPy simulator (20)", "--s1"], ["mujoco", "MuJoCo (8)", "--s2"]];
function drawLatency() {
  const host = $("#lat-chart");
  const f = frame(host, { xmin: 10, xmax: 80, ymin: 10, ymax: 80, xlabel: "true latency (ms)", ylabel: "identified (ms)" });
  el("line", { x1: f.x(10), y1: f.y(10), x2: f.x(80), y2: f.y(80), stroke: css("--axis"), "stroke-width": 1 }, f.svg);
  el("text", { x: f.x(79), y: f.y(72) + 4, "text-anchor": "end" }, f.svg).textContent = "identified = true";
  const surf = css("--surface");
  for (const [key, name, col] of LAT_SERIES) {
    for (const [n, id, tr] of LAT[key]) {
      const c = el("circle", { cx: f.x(tr), cy: f.y(id), r: 5, fill: css(col), stroke: surf, "stroke-width": 2 }, f.svg);
      const hit = el("circle", { cx: f.x(tr), cy: f.y(id), r: 11, fill: "transparent" }, f.svg);
      hit.addEventListener("mousemove", (e) => { c.setAttribute("r", 7); showTip(`<b>${n}</b><br>${name}<div class="row"><span>identified</span><b>${id} ms</b></div><div class="row"><span>true</span><b>${tr} ms</b></div><div class="row"><span>error</span><b>+${id - tr} ms</b></div>`, e.clientX, e.clientY); });
      hit.addEventListener("mouseleave", () => { c.setAttribute("r", 5); hideTip(); });
    }
  }
}
$("#lat-legend").innerHTML = LAT_SERIES.map(([, n, c]) => `<span><i class="dot" style="background:var(${c})"></i>${n}</span>`).join("");
$("#lat-table").innerHTML = "<thead><tr><th>Airframe</th><th>NumPy id / true (ms)</th><th>MuJoCo id / true (ms)</th></tr></thead><tbody>" +
  LAT.numpy.map(([n, a, b], i) => `<tr><td>${n}</td><td>${a} / ${b}</td><td>${LAT.mujoco[i] ? LAT.mujoco[i][1] + " / " + LAT.mujoco[i][2] : "–"}</td></tr>`).join("") + "</tbody>";

/* ───────────── L1 bars ───────────── */
(function l1Bars() {
  const rows = [["L1 on", 0.40, "max 0.80 m, no trips"], ["L1 off", 0.51, "max 1.13 m, tripped"]];
  $("#l1-bars").innerHTML = rows.map(([n, v, s]) =>
    `<div class="bar-row"><span>${n}</span><div class="bar-track" title="${s}"><div class="bar-fill" style="width:${(v / 0.6) * 100}%"></div></div><span class="v">${v.toFixed(2)} m</span></div>`).join("") +
    `<div class="cap">RMS tracking error on the common course</div>`;
})();

/* ───────────── speed governor ───────────── */
const PRESETS = {
  A: { d: 5, lat: 35, plat: 50, tau: 37.3, tw: 4.08, tilt: 45, drag: 0.0121, hs: true },
  B: { d: 20, lat: 63.8, plat: 100, tau: 97.8, tw: 1.89, tilt: 30, drag: 0.0135, hs: false },
  D: { d: 5, lat: 100, plat: 50, tau: 100, tw: 2.0, tilt: 20, drag: 0.05, hs: false },
};
const SLIDERS = [
  ["d", "Sensing range d_sense", 1.5, 30, 0.5, "m"],
  ["lat", "Command latency", 10, 150, 1, "ms"],
  ["plat", "Perception latency", 0, 200, 5, "ms"],
  ["tau", "Rate-loop lag τ", 20, 150, 1, "ms"],
  ["tw", "Thrust-to-weight", 1.5, 5, 0.01, ""],
  ["tilt", "Tilt limit (descriptor)", 15, 60, 1, "°"],
];
let gov = { ...PRESETS.A };
function governor(p, d = p.d) {
  const uh = 1 / p.tw;
  const tilt = Math.min((p.tilt * Math.PI) / 180, Math.acos(Math.min(1, uh / 0.85)));
  const aBrake = 0.7 * G * Math.tan(tilt);
  const kAtt = Math.min(12, Math.max(2, 1 / (2.5 * (p.tau + p.lat) / 1000)));
  const tReact = p.lat / 1000 + p.plat / 1000 + 1 / kAtt;
  const avail = d - 1.0;
  const vStop = avail <= 0 ? 0 : aBrake * (-tReact + Math.sqrt(tReact * tReact + (2 * avail) / aBrake));
  const vDrag = 0.8 * Math.sqrt((G * Math.tan(tilt)) / p.drag);
  const hs = p.hs && p.tw >= 2;
  const vMode = hs ? Infinity : 5;
  const terms = { "stopping distance": vStop, drag: vDrag, "mode cap": vMode };
  const bind = Object.keys(terms).reduce((a, b) => (terms[a] <= terms[b] ? a : b));
  return { v: terms[bind], bind, terms, tReact, aBrake, tilt: (tilt * 180) / Math.PI, hs };
}
function buildSliders() {
  const host = $("#sliders");
  host.innerHTML = "";
  for (const [k, label, lo, hi, st, unit] of SLIDERS) {
    const w = h("div", { class: "slider" }, `<label for="s-${k}"><span>${label}</span><span id="v-${k}"></span></label><input type="range" id="s-${k}" min="${lo}" max="${hi}" step="${st}">`);
    host.append(w);
    const inp = $("input", w);
    inp.value = gov[k];
    inp.addEventListener("input", () => { gov[k] = +inp.value; updateGov(); });
    w.dataset.unit = unit;
  }
}
function updateGov() {
  for (const [k, , , , st, unit] of SLIDERS) $(`#v-${k}`).textContent = (+gov[k]).toFixed(st < 0.1 ? 2 : st < 1 ? 1 : 0) + (unit ? " " + unit : "");
  const hsBox = $("#g-hs");
  hsBox.disabled = gov.tw < 2;
  hsBox.checked = gov.hs && gov.tw >= 2;
  const r = governor(gov);
  $("#g-v").textContent = r.v.toFixed(2) + " m/s";
  const t = r.terms;
  const row = (name, v) => `<span class="${r.bind === name ? "bind" : ""}">${name}${r.bind === name ? " ◂ binding" : ""}</span><b>${fmt(v)} m/s</b>`;
  $("#g-terms").innerHTML = row("stopping distance", t["stopping distance"]) + row("drag", t.drag) + row("mode cap", t["mode cap"]) +
    `<span>reaction time</span><b>${(r.tReact * 1000).toFixed(0)} ms</b><span>braking accel</span><b>${r.aBrake.toFixed(2)} m/s²</b><span>max tilt used</span><b>${r.tilt.toFixed(1)}°</b>`;
  drawGovChart();
}
function drawGovChart() {
  const host = $("#gov-chart");
  const pts = [];
  for (let d = 1; d <= 30.001; d += 0.25) pts.push([d, governor(gov, d).v]);
  const ymax = Math.max(6, Math.ceil(Math.max(...pts.map((p) => p[1])) + 1));
  const f = frame(host, { xmin: 0, xmax: 30, ymin: 0, ymax, xlabel: "sensing range d_sense (m)", ylabel: "v_max (m/s)" });
  el("path", { d: pathD(pts.map(([a, b]) => [f.x(a), f.y(b)])), fill: "none", stroke: css("--s1"), "stroke-width": 2, "stroke-linejoin": "round", "stroke-linecap": "round" }, f.svg);
  const cur = governor(gov);
  el("circle", { cx: f.x(gov.d), cy: f.y(cur.v), r: 5, fill: css("--s1"), stroke: css("--surface"), "stroke-width": 2 }, f.svg);
  el("text", { x: f.x(gov.d) + (gov.d > 22 ? -10 : 10), y: f.y(cur.v) + 18, class: "lbl", "text-anchor": gov.d > 22 ? "end" : "start" }, f.svg).textContent = `${cur.v.toFixed(2)} m/s at ${gov.d} m`;
  const hit = el("rect", { x: f.m.l, y: f.m.t, width: f.W - f.m.l - f.m.r, height: f.H - f.m.t - f.m.b, fill: "transparent" }, f.svg);
  const cross = el("line", { y1: f.m.t, y2: f.H - f.m.b, stroke: css("--axis"), visibility: "hidden" }, f.svg);
  hit.addEventListener("mousemove", (e) => {
    const r = host.getBoundingClientRect();
    const d = Math.max(1, Math.min(30, ((e.clientX - r.left - f.m.l) / (f.W - f.m.l - f.m.r)) * 30));
    const g = governor(gov, d);
    cross.setAttribute("x1", f.x(d)); cross.setAttribute("x2", f.x(d)); cross.setAttribute("visibility", "visible");
    showTip(`<b>d_sense ${d.toFixed(1)} m</b><div class="row"><span>v_max</span><b>${g.v.toFixed(2)} m/s</b></div><div class="row"><span>binding</span><b>${g.bind}</b></div>`, e.clientX, e.clientY);
  });
  hit.addEventListener("mouseleave", () => { cross.setAttribute("visibility", "hidden"); hideTip(); });
}
document.querySelectorAll("[data-preset]").forEach((b) => b.addEventListener("click", () => {
  document.querySelectorAll("[data-preset]").forEach((x) => x.classList.toggle("on", x === b));
  gov = { ...PRESETS[b.dataset.preset] };
  buildSliders(); updateGov();
}));
$("#g-hs").addEventListener("change", (e) => { gov.hs = e.target.checked; updateGov(); });
buildSliders();

/* ───────────── obstacle-course flight ───────────── */
const F = window.FLIGHTS;
let run = 0, cursor = null, playing = null;
const RUN_NAMES = ["Clear air", "Fog: 8 m visibility", "Fog: 5 m visibility"];
$("#fog-tabs").innerHTML = RUN_NAMES.map((n, i) => `<button class="chip${i ? "" : " on"}" data-run="${i}">${n}</button>`).join("");
document.querySelectorAll("[data-run]").forEach((b) => b.addEventListener("click", () => {
  document.querySelectorAll("[data-run]").forEach((x) => x.classList.toggle("on", x === b));
  run = +b.dataset.run; cursor = null; stopPlay(); drawFlight();
}));
const median = (a) => { const s = [...a].sort((x, y) => x - y); return s[Math.floor(s.length / 2)]; };
function limitAt(R, t) {
  let lo = 0, hi = R.vlim.length - 1;
  while (lo < hi) { const m = (lo + hi + 1) >> 1; if (R.vlim[m][0] <= t) lo = m; else hi = m - 1; }
  return R.vlim[lo];
}
function drawMap() {
  const R = F.runs[run], g = R.grid;
  const cv = $("#map"), ctx = cv.getContext("2d");
  // view: the course itself (obstacles + path) with a small margin, not the padded map grid
  const pts = R.obstacles.flat().concat(R.path);
  const pad = 1.5;
  const vx0 = Math.min(...pts.map((p) => p[0])) - pad, vx1 = Math.max(...pts.map((p) => p[0])) + pad;
  const vy0 = Math.min(...pts.map((p) => p[1])) - pad, vy1 = Math.max(...pts.map((p) => p[1])) + pad;
  const W = cv.clientWidth, H = Math.round(W * (vy1 - vy0) / (vx1 - vx0)), dpr = devicePixelRatio || 1;
  cv.style.height = H + "px";
  cv.width = W * dpr; cv.height = H * dpr; ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  const s = W / (vx1 - vx0);
  const X = (x) => (x - vx0) * s, Y = (y) => H - (y - vy0) * s;
  ctx.fillStyle = css("--map-unknown"); ctx.fillRect(0, 0, W, H);
  const free = css("--map-free"), occ = css("--map-occ"), cw = g.res * s + 0.6;
  for (let i = 0; i < g.nx; i++) for (let j = 0; j < g.ny; j++) {
    const c = g.cells.charCodeAt(i * g.ny + j) - 48;
    if (!c) continue;
    ctx.fillStyle = c === 2 ? occ : free;
    ctx.fillRect(X(g.x0 + i * g.res), Y(g.y0 + (j + 1) * g.res), cw, cw);
  }
  ctx.strokeStyle = css("--map-true"); ctx.lineWidth = 1.5;
  for (const poly of R.obstacles) {
    ctx.beginPath(); poly.forEach(([x, y], k) => (k ? ctx.lineTo(X(x), Y(y)) : ctx.moveTo(X(x), Y(y)))); ctx.closePath(); ctx.stroke();
  }
  const n = cursor == null ? R.path.length - 1 : cursor;
  const s1 = css("--s1");
  ctx.lineCap = ctx.lineJoin = "round";
  ctx.strokeStyle = s1; ctx.globalAlpha = 0.25; ctx.lineWidth = 2;
  ctx.beginPath(); R.path.forEach(([x, y], k) => (k ? ctx.lineTo(X(x), Y(y)) : ctx.moveTo(X(x), Y(y)))); ctx.stroke();
  ctx.globalAlpha = 1; ctx.lineWidth = 2.5;
  ctx.beginPath(); R.path.slice(0, n + 1).forEach(([x, y], k) => (k ? ctx.lineTo(X(x), Y(y)) : ctx.moveTo(X(x), Y(y)))); ctx.stroke();
  const ink = css("--ink"), surf = css("--surface");
  for (const [p, label] of [[R.start, "start"], [R.goal, "goal"]]) {
    ctx.fillStyle = ink; ctx.beginPath(); ctx.arc(X(p[0]), Y(p[1]), 5, 0, 7); ctx.fill();
    ctx.font = "12px system-ui"; ctx.fillText(label, X(p[0]) - 12, Y(p[1]) - 10);
  }
  const [dx, dy] = R.path[n];
  ctx.fillStyle = s1; ctx.strokeStyle = surf; ctx.lineWidth = 2;
  ctx.beginPath(); ctx.arc(X(dx), Y(dy), 6, 0, 7); ctx.fill(); ctx.stroke();
}
function drawSpeed() {
  const R = F.runs[run], host = $("#speed-chart");
  const tmax = R.t[R.t.length - 1];
  const xmax = Math.ceil(tmax / 5) * 5;
  const f = frame(host, { xmin: 0, xmax, ymin: 0, ymax: 7, xlabel: "time (s)", ylabel: "m/s" });
  const lim = R.vlim.map(([t, v]) => [f.x(t), f.y(v)]);
  const sp = R.t.map((t, i) => [f.x(t), f.y(R.speed[i])]);
  const line = (pts, col) => el("path", { d: pathD(pts), fill: "none", stroke: col, "stroke-width": 2, "stroke-linejoin": "round", "stroke-linecap": "round" }, f.svg);
  line(lim, css("--s2")); line(sp, css("--s1"));
  const last = R.vlim[R.vlim.length - 1];
  el("text", { x: f.x(last[0]) - 4, y: f.y(last[1]) - 8, class: "lbl", "text-anchor": "end" }, f.svg).textContent = `limit ${last[1].toFixed(1)}`;
  const cross = el("line", { y1: f.m.t, y2: f.H - f.m.b, stroke: css("--axis"), visibility: "hidden" }, f.svg);
  const dot = el("circle", { r: 5, fill: css("--s1"), stroke: css("--surface"), "stroke-width": 2, visibility: "hidden" }, f.svg);
  const place = (i) => {
    cross.setAttribute("x1", f.x(R.t[i])); cross.setAttribute("x2", f.x(R.t[i])); cross.setAttribute("visibility", "visible");
    dot.setAttribute("cx", f.x(R.t[i])); dot.setAttribute("cy", f.y(R.speed[i])); dot.setAttribute("visibility", "visible");
  };
  if (cursor != null) place(cursor);
  const hit = el("rect", { x: f.m.l, y: f.m.t, width: f.W - f.m.l - f.m.r, height: f.H - f.m.t - f.m.b, fill: "transparent" }, f.svg);
  hit.addEventListener("mousemove", (e) => {
    const r = host.getBoundingClientRect();
    const t = ((e.clientX - r.left - f.m.l) / (f.W - f.m.l - f.m.r)) * xmax;
    const i = Math.max(0, Math.min(R.t.length - 1, Math.round(t / 0.1)));
    place(i);
    const L = limitAt(R, R.t[i]);
    showTip(`<b>t = ${R.t[i].toFixed(1)} s</b><div class="row"><span><i class="ln" style="background:var(--s1)"></i>ground speed</span><b>${R.speed[i].toFixed(2)} m/s</b></div><div class="row"><span><i class="ln" style="background:var(--s2)"></i>limit</span><b>${L[1].toFixed(2)} m/s</b></div><div class="row"><span>sensing range</span><b>${L[2] == null ? "–" : L[2].toFixed(2) + " m"}</b></div>`, e.clientX, e.clientY);
  });
  hit.addEventListener("mouseleave", () => { hideTip(); if (cursor == null) { cross.setAttribute("visibility", "hidden"); dot.setAttribute("visibility", "hidden"); } else place(cursor); });
}
function drawFlight() {
  const R = F.runs[run];
  const vl = R.vlim.filter((v) => v[0] > 3).map((v) => v[1]);
  const ds = R.vlim.filter((v) => v[0] > 3 && v[2] != null).map((v) => v[2]);
  $("#fog-stats").innerHTML = [
    ["Result", R.result === "arrived" ? "arrived" : R.result, `${R.collisions} collisions`],
    ["Flight time", R.t[R.t.length - 1].toFixed(1) + " s", `${R.replans} replans`],
    ["Peak speed", Math.max(...R.speed).toFixed(2) + " m/s", "truth"],
    ["Median limit", median(vl).toFixed(2) + " m/s", `sensing ${median(ds).toFixed(1)} m`],
  ].map(([l, v, s]) => `<div><div class="tile-l">${l}</div><div class="tile-v">${v}</div><div class="tile-s">${s}</div></div>`).join("");
  const sc = $("#scrub");
  sc.max = R.path.length - 1;
  sc.value = cursor == null ? sc.max : cursor;
  $("#scrub-t").textContent = `${R.t[+sc.value].toFixed(1)} s`;
  drawMap(); drawSpeed();
}
$("#scrub").addEventListener("input", (e) => { stopPlay(); cursor = +e.target.value; drawFlight(); });
function stopPlay() { if (playing) { cancelAnimationFrame(playing); playing = null; } $("#play").textContent = "▶ Play"; }
$("#play").addEventListener("click", () => {
  if (playing) return stopPlay();
  const R = F.runs[run];
  if (cursor == null || cursor >= R.path.length - 1) cursor = 0;
  $("#play").textContent = "❚❚ Pause";
  let last = performance.now();
  const step = (now) => {
    const adv = ((now - last) / 1000) * 4 / 0.1;           // 4x real time, 10 Hz samples
    if (adv >= 1) { cursor = Math.min(R.path.length - 1, cursor + Math.floor(adv)); last = now; drawFlight(); }
    if (cursor >= R.path.length - 1) return stopPlay();
    playing = requestAnimationFrame(step);
  };
  playing = requestAnimationFrame(step);
});

/* ───────────── clearance columns ───────────── */
const CLR = [0.42,0.48,0.46,0.33,0.53,0.56,0.57,0.21,0.22,0.48,0.21,0.41,0.36,0.41,0.29,0.36,0.42,0.43,0.34,0.53];
function drawClearance() {
  const host = $("#clr-chart");
  const f = frame(host, { xmin: -0.5, xmax: 19.5, ymin: 0, ymax: 0.6, xlabel: "course", ylabel: "clearance (m)", xticks: [0, 5, 10, 15, 19], yticks: [0, 0.2, 0.4, 0.6] });
  const bw = Math.min(24, (f.x(1) - f.x(0)) - 4);
  CLR.forEach((v, i) => {
    const x0 = f.x(i) - bw / 2, y0 = f.y(v), y1 = f.y(0), r = Math.min(4, bw / 2);
    const d = `M${x0},${y1} V${y0 + r} Q${x0},${y0} ${x0 + r},${y0} H${x0 + bw - r} Q${x0 + bw},${y0} ${x0 + bw},${y0 + r} V${y1} Z`;
    const p = el("path", { d, fill: css("--s1") }, f.svg);
    const hit = el("rect", { x: f.x(i) - (f.x(1) - f.x(0)) / 2, y: f.m.t, width: f.x(1) - f.x(0), height: f.H - f.m.t - f.m.b, fill: "transparent" }, f.svg);
    hit.addEventListener("mousemove", (e) => { p.setAttribute("opacity", 0.75); showTip(`<b>Course ${i}</b><div class="row"><span>closest approach</span><b>${v.toFixed(2)} m</b></div><div class="row"><span>margin beyond radius</span><b>${((v - 0.19) * 100).toFixed(0)} cm</b></div>`, e.clientX, e.clientY); });
    hit.addEventListener("mouseleave", () => { p.setAttribute("opacity", 1); hideTip(); });
  });
  el("line", { x1: f.m.l, x2: f.W - f.m.r, y1: f.y(0.19), y2: f.y(0.19), stroke: css("--ink"), "stroke-width": 1.2 }, f.svg);
}

/* ───────────── SAR tables, injections ───────────── */
const SAR = [
  ["Building 0", "A", "4/4", 0, 0.17, 567], ["Building 1", "A", "4/4", 0, 0.22, 478], ["Building 2", "A", "4/4", 0, 0.17, 514],
  ["Building 3", "A", "4/4", 0, 0.11, 624], ["Building 4", "A", "3/4", 0, 0.34, 500],
  ["Open field 0", "B", "5/5", 0, 0.06, 253], ["Open field 1", "B", "5/5", 0, 0.41, 253], ["Open field 2", "B", "5/5", 1, 0.03, 267], ["Open field 3", "B", "5/5", 0, 0.05, 253],
];
$("#sar-table").innerHTML = "<thead><tr><th>Scenario</th><th>Drone</th><th>Found</th><th>False pos.</th><th>Error (m)</th><th>Time (s)</th></tr></thead><tbody>" +
  SAR.map((r) => `<tr><td>${r[0]}</td><td>${r[1]}</td><td>${r[2]}</td><td>${r[3]}</td><td>${r[4].toFixed(2)}</td><td>${r[5]}</td></tr>`).join("") + "</tbody>";

const INJ = {
  "Low battery": [[0, "Fingerprint: u_hover 0.530 vs stored 0.528 (0.3 %), ok"], [12.24, "Takeoff (outdoor search)"], [60.07, "Victim 0 at (51.2, 10.2), conf 0.84"], [106.27, "Victim 1 at (24.4, 24.5), conf 0.85"], [134.46, "Battery 34 %: returning home (needs 19.0 Wh + reserve)"], [136.03, "Victim 2 at (74.4, 45.5), conf 0.81 (seen on the way)"], [217.42, "Landed 0.1 m from home, 27 % left"]],
  "Datalink loss": [[12.22, "Takeoff (outdoor search)"], [50.0, "Datalink lost: continuing autonomously, storing detections"], [69.41, "Victim 1 at (95.9, 10.4), conf 0.88"], [89.7, "Candidate 2 not seen again: rejected"], [108.05, "Victim 0 at (90.2, 7.1), conf 0.74"], [110.01, "No datalink for 60 s: returning to regain it"], [138.0, "Home reached without datalink: loitering"], [150.01, "Datalink restored"], [150.5, "Resuming search"], [324.88, "Coverage complete: 5/5 found, returning home"], [402.52, "Landed 0.3 m from home"]],
  "Estimator fault": [[12.21, "Takeoff (outdoor search)"], [59.44, "Victim 0 at (48.1, 5.9), conf 0.84"], [70.01, "Runtime assurance: estimator unhealthy"], [70.01, "Holding, then landing; last state reported (90.7, 0.0, 30.0)"]],
  "Operator": [[12.3, "Takeoff (outdoor search)"], [45.0, "Operator: pause"], [45.71, "Paused: holding position"], [55.0, "Operator: resume"], [70.0, "Operator: go to (60, 30)"], [81.97, "Victim 0 at (64.2, 27.1), conf 0.80"], [85.64, "Go-to (60, 30): arrived"], [120.01, "Operator: return to launch"], [201.98, "Landed 0.5 m from home"]],
};
const kindOf = (t) => /^Victim/.test(t) ? "victim" : /^Operator/.test(t) ? "op" : /lost|fault|unhealthy|Battery 3|No datalink|rejected/i.test(t) ? "alert" : "";
$("#inj-tabs").innerHTML = Object.keys(INJ).map((k, i) => `<button class="chip${i ? "" : " on"}" data-inj="${k}">${k} · PASS</button>`).join("");
function showInj(k) {
  $("#inj-log").innerHTML = INJ[k].map(([t, x]) => `<li><span class="t">${t.toFixed(1)} s</span><i class="k ${kindOf(x)}"></i><span>${x}</span></li>`).join("");
}
document.querySelectorAll("[data-inj]").forEach((b) => b.addEventListener("click", () => {
  document.querySelectorAll("[data-inj]").forEach((x) => x.classList.toggle("on", x === b)); showInj(b.dataset.inj);
}));
showInj("Low battery");

document.querySelectorAll("#replay-tabs [data-src]").forEach((b) => b.addEventListener("click", () => {
  document.querySelectorAll("#replay-tabs [data-src]").forEach((x) => x.classList.toggle("on", x === b));
  $("#replay").src = b.dataset.src; $("#replay-open").href = b.dataset.src;
}));

/* ───────────── gallery ───────────── */
const GAL = [
  ["mission_mujoco_0_0.png", "Drone A · common course", "Drone A on the common 20 × 8 m rectangle: peak 5.61 m/s against a 5.81 m/s limit, max tracking error 0.20 m."],
  ["mission_mujoco_0_1.png", "Drone A · corridor sweep", "Drone A sweeping indoor corridors (half-width 1.0 m): largest deviation from the corridor centre 0.12 m."],
  ["mission_mujoco_1_0.png", "Drone B · common course", "Drone B on the same rectangle: capped at 5.0 m/s because high-speed mode is gated off (thrust-to-weight 1.89 < 2)."],
  ["mission_mujoco_1_1.png", "Drone B · lawnmower in wind", "Drone B flying a 120 × 60 m lawnmower at 30 m in 4 m/s wind with gusts; track spacing 22.4 m from the thermal camera's swath."],
];
$("#gal-tabs").innerHTML = GAL.map(([, n], i) => `<button class="chip${i ? "" : " on"}" data-gal="${i}">${n}</button>`).join("");
function showGal(i) { const [f, n, c] = GAL[i]; $("#gal-img").src = "assets/" + f; $("#gal-img").alt = n + ": path, speed against limit, tracking error"; $("#gal-cap").textContent = c; }
document.querySelectorAll("[data-gal]").forEach((b) => b.addEventListener("click", () => {
  document.querySelectorAll("[data-gal]").forEach((x) => x.classList.toggle("on", x === b)); showGal(+b.dataset.gal);
}));
showGal(0);

/* ───────────── videos ───────────── */
const VIDS = {
  building: "Drone A searches building 0 room by room with its depth and RGB cameras, confirms all 4 people, each seen from more than one viewpoint, then retraces its way out and lands at home. 580 s of flight at 8×.",
  field: "Drone B flies a lawnmower pattern at 30 m in 3 m/s wind with gusts, confirms all 5 people with its thermal camera, ignores the hot vehicle decoys (red), and returns home. 265 s at 8×.",
  course: "Drone A crosses an unknown obstacle course with only its forward depth camera: it maps as it flies, replans around new obstacles, and stays within the speed it can stop in. Real time.",
};
function showVid(k) {
  const v = $("#vid");
  v.pause();
  v.poster = `videos/${k}.jpg`;
  $("#vid-src").src = `videos/${k}.mp4`;
  v.load();
  $("#vid-cap").textContent = VIDS[k];
}
document.querySelectorAll("[data-vid]").forEach((b) => b.addEventListener("click", () => {
  document.querySelectorAll("[data-vid]").forEach((x) => x.classList.toggle("on", x === b)); showVid(b.dataset.vid);
}));
$("#vid-cap").textContent = VIDS.building;

/* ───────────── task status ───────────── */
const ST = { done: ["b-done", "Done"], sub: ["b-sub", "Done with a substitute"], written: ["b-written", "Written, not run"], not: ["b-not", "Not done"] };
const TASKS = [
  ["Phase 1: adaptation core (NumPy simulator)"],
  ["1.1", "Vehicle Model dataclass, defaults, YAML", "done", "round-trip test"],
  ["1.2", "Speed governor", "done", "reference values within 0.1 m/s"],
  ["1.3", "Controller + L1 + attitude mode", "done", "hover test passes (vertical gain changed, see §3.4)"],
  ["1.4", "Runtime assurance", "done", "NaN / large-error trips, fallback holds"],
  ["1.5", "Onboarding system ID + fingerprint", "done", "second-order fit instead of first-order (less latency bias)"],
  ["1.6", "Trapezoidal trajectories", "done", "never exceeds limits"],
  ["1.7", "Mission runner + generators", "done", "both drones"],
  ["1.8", "Two-drone trial (Phase-1 gate)", "done", "all 5 criteria pass"],
  ["1.9", "Random airframes", "done", "20/20 (target ≥ 90 %)"],
  ["1.10", "Test suite", "done", "74 tests pass"],
  ["Phase 2: second simulator, ROS 2 + PX4"],
  ["2.1", "Dev setup script (ROS 2 Jazzy, PX4, Gazebo)", "done", "run in WSL 2 Ubuntu 24.04; PX4 v1.17.0 (v1.15 lacks 24.04 support)"],
  ["2.2", "sar_interfaces messages", "done", "built with colcon"],
  ["2.3", "PX4 flight interface (px4_msgs)", "done", "PX4 SITL x500: arm, climb 2 m, hover within 4 cm, land, disarm"],
  ["2.4", "ENU/FLU ↔ NED/FRD frames", "done", "round-trip tests"],
  ["2.5", "ROS 2 node + launch file", "written", "built; not yet run on PX4"],
  ["2.6", "Two airframes in a second simulator", "sub", "MuJoCo instead of Gazebo"],
  ["2.7", "Two-drone trial in the second simulator", "sub", "MuJoCo: all 5 criteria pass"],
  ["2.8", "Random airframes in the second simulator", "sub", "MuJoCo: 8/8"],
  ["2.9", "ArduPilot backend (optional)", "not", "optional"],
  ["Phase 3: perception, estimation, mapping, planning"],
  ["3.1", "Sensor models", "sub", "ray-cast depth / LiDAR / thermal / GNSS in MuJoCo"],
  ["3.2", "VIO / LIO estimation", "sub", "simulated drifting odometry instead of OpenVINS / FAST-LIO2"],
  ["3.3", "Indoor/outdoor GNSS handover", "done", "6 cm largest jump"],
  ["3.4", "Local map + coverage grid", "sub", "2-D occupancy + ESDF on CPU (nvblox needs an NVIDIA GPU)"],
  ["3.5", "Live d_sense + online governor", "done", "v_max drops in fog"],
  ["3.6", "Local planner, 20 courses, zero collisions", "sub", "A* + shortcuts + replanning instead of an EGO-Planner port"],
  ["3.7", "Frontier exploration", "done", "99 %+ of each building"],
  ["Phase 4: search-and-rescue mission layer"],
  ["4.1", "Trained YOLO detector", "sub", "no GPU / dataset: classical thermal detector + RGB emulator"],
  ["4.2", "Tracking + geolocation", "done", "mean error 0.17 m"],
  ["4.3", "Mission behaviour tree", "done", "Python behaviour tree"],
  ["4.4", "Battery / link / fault / operator monitors", "done", "all 4 injections pass"],
  ["4.5", "Ground station", "done", "Python API + HTML replay"],
  ["4.6", "Mock SAR scenarios", "sub", "MuJoCo instead of Gazebo: 39/40 found, 0 collisions"],
  ["Phases 5–6"],
  ["5", "Learned adaptation (optional)", "not", "needs GPU training"],
  ["6", "Real hardware", "not", "needs airframes, Pixhawk, Jetson, safety pilot"],
];
$("#status-legend").innerHTML = Object.values(ST).map(([c, n]) => `<span class="badge ${c}"><i></i>${n}</span>`).join("");
$("#status-table").innerHTML = "<thead><tr><th>Task</th><th>What</th><th>Status</th><th>Evidence / note</th></tr></thead><tbody>" +
  TASKS.map((r) => r.length === 1 ? `<tr class="phase-row"><td colspan="4">${r[0]}</td></tr>` :
    `<tr><td>${r[0]}</td><td>${r[1]}</td><td><span class="badge ${ST[r[2]][0]}"><i></i>${ST[r[2]][1]}</span></td><td>${r[3]}</td></tr>`).join("") + "</tbody>";

/* ───────────── theme + redraw ───────────── */
function drawAll() { drawLatency(); updateGov(); drawFlight(); drawClearance(); }
$("#theme").addEventListener("click", () => {
  const dark = matchMedia("(prefers-color-scheme: dark)").matches;
  const cur = document.documentElement.dataset.theme || (dark ? "dark" : "light");
  const next = cur === "dark" ? "light" : "dark";
  document.documentElement.dataset.theme = next;
  try { localStorage.setItem("theme", next); } catch (e) {}
  drawAll();
});
matchMedia("(prefers-color-scheme: dark)").addEventListener("change", drawAll);
let rt; addEventListener("resize", () => { clearTimeout(rt); rt = setTimeout(drawAll, 120); });
drawAll();
