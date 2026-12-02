/* SAR Autonomy showcase. No dependencies. */
"use strict";

const $ = (s, el = document) => el.querySelector(s);
const $$ = (s, el = document) => [...el.querySelectorAll(s)];
const css = (name) => getComputedStyle(document.documentElement).getPropertyValue(name).trim();
const fmt = (v, d = 2) => (Number.isFinite(v) ? v.toFixed(d) : "∞");
const SVG = "http://www.w3.org/2000/svg";
const G = 9.81;
const REDUCED = matchMedia("(prefers-reduced-motion: reduce)").matches;

function el(tag, attrs = {}, parent) {
  const e = document.createElementNS(SVG, tag);
  for (const [k, v] of Object.entries(attrs)) e.setAttribute(k, v);
  if (parent) parent.appendChild(e);
  return e;
}
/** Segmented control: buttons with data-key; calls fn(key) on click. */
function segment(host, items, fn, active = 0) {
  host.innerHTML = items.map(([k, label], i) => `<button data-key="${k}" class="${i === active ? "on" : ""}">${label}</button>`).join("");
  $$("button", host).forEach((b) => b.addEventListener("click", () => {
    $$("button", host).forEach((x) => x.classList.toggle("on", x === b));
    fn(b.dataset.key);
  }));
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
const row = (k, v) => `<div class="row"><span>${k}</span><b>${v}</b></div>`;

/* ───────────── scales + frame ───────────── */
function niceTicks(lo, hi, n = 5) {
  const span = hi - lo || 1, step0 = span / n, mag = 10 ** Math.floor(Math.log10(step0));
  const step = [1, 2, 2.5, 5, 10].map((m) => m * mag).find((s) => s >= step0);
  const out = [];
  for (let v = Math.ceil(lo / step) * step; v <= hi + 1e-9; v += step) out.push(+v.toFixed(10));
  return out;
}
const lin = (d0, d1, r0, r1) => (v) => r0 + ((v - d0) / (d1 - d0)) * (r1 - r0);
function frame(host, { xmin, xmax, ymin, ymax, xlabel, ylabel, xticks, yticks, m: mm }) {
  host.innerHTML = "";
  const W = host.clientWidth, H = host.clientHeight;
  const m = { l: 40, r: 10, t: 8, b: xlabel ? 32 : 20, ...mm };
  const svg = el("svg", { viewBox: `0 0 ${W} ${H}`, role: "img" }, host);
  const x = lin(xmin, xmax, m.l, W - m.r), y = lin(ymin, ymax, H - m.b, m.t);
  const g = el("g", { class: "grid" }, svg);
  for (const t of yticks || niceTicks(ymin, ymax, 4)) {
    el("line", { x1: m.l, x2: W - m.r, y1: y(t), y2: y(t) }, g);
    el("text", { x: m.l - 7, y: y(t) + 4, "text-anchor": "end" }, svg).textContent = t;
  }
  for (const t of xticks || niceTicks(xmin, xmax, 5)) el("text", { x: x(t), y: H - m.b + 15, "text-anchor": "middle" }, svg).textContent = t;
  if (xlabel) el("text", { x: (m.l + W - m.r) / 2, y: H - 3, "text-anchor": "middle" }, svg).textContent = xlabel;
  if (ylabel) el("text", { x: 10, y: (m.t + H - m.b) / 2, transform: `rotate(-90 10 ${(m.t + H - m.b) / 2})`, "text-anchor": "middle" }, svg).textContent = ylabel;
  return { svg, x, y, W, H, m };
}
const pathD = (pts) => pts.map((p, i) => (i ? "L" : "M") + p[0].toFixed(1) + "," + p[1].toFixed(1)).join("");
const line = (svg, pts, col, extra = {}) => el("path", { d: pathD(pts), fill: "none", stroke: col, "stroke-width": 2, "stroke-linejoin": "round", "stroke-linecap": "round", ...extra }, svg);
function hitArea(f, host, onMove, onLeave) {
  const r = el("rect", { x: f.m.l, y: f.m.t, width: f.W - f.m.l - f.m.r, height: f.H - f.m.t - f.m.b, fill: "transparent" }, f.svg);
  r.addEventListener("mousemove", (e) => { const b = host.getBoundingClientRect(); onMove((e.clientX - b.left - f.m.l) / (f.W - f.m.l - f.m.r), e); });
  r.addEventListener("mouseleave", onLeave);
  return r;
}

/* ───────────── hero count-up + reveal + nav highlight ───────────── */
function countUp(e) {
  const to = +e.dataset.count, dec = +(e.dataset.dec || 0), pre = e.dataset.prefix || "", suf = e.dataset.suffix || "";
  const show = (v) => { e.textContent = pre + v.toFixed(dec) + suf; };
  if (REDUCED || to === 0) return show(to);
  const t0 = performance.now(), dur = 1100;
  const step = (now) => { const k = Math.min(1, (now - t0) / dur); show(to * (1 - (1 - k) ** 3)); if (k < 1) requestAnimationFrame(step); };
  requestAnimationFrame(step);
}
const io = new IntersectionObserver((ents) => ents.forEach((en) => {
  if (!en.isIntersecting) return;
  en.target.classList.add("in");
  if (en.target.dataset.count != null) countUp(en.target);
  io.unobserve(en.target);
}), { threshold: 0.15 });
$$("[data-count]").forEach((e) => io.observe(e));
$$("section:not(.hero) .head, section:not(.hero) .card, .mini-stats.wide, .steps").forEach((e) => { e.classList.add("reveal"); io.observe(e); });
const navIO = new IntersectionObserver((ents) => ents.forEach((en) => {
  if (en.isIntersecting) $$(".top nav a").forEach((a) => a.classList.toggle("on", a.getAttribute("href") === "#" + en.target.id));
}), { rootMargin: "-45% 0px -50% 0px" });
$$("main section[id]").forEach((s) => navIO.observe(s));

/* ───────────── videos ───────────── */
const VIDS = {
  building: "Drone A searches a building room by room with depth + RGB, confirms all 4 people from more than one viewpoint, then flies home. 580 s at 8×.",
  field: "Drone B sweeps a field at 30 m in gusty wind, confirms all 5 people on thermal, ignores hot vehicle decoys, returns home. 265 s at 8×.",
  course: "Drone A crosses an unknown obstacle course with only a forward depth camera, mapping and replanning as it goes. Real time.",
};
$$("#vid-tabs button").forEach((b) => b.addEventListener("click", () => {
  $$("#vid-tabs button").forEach((x) => x.classList.toggle("on", x === b));
  const v = $("#vid"), k = b.dataset.vid;
  v.pause(); v.poster = `videos/${k}.jpg`; $("#vid-src").src = `videos/${k}.mp4`; v.load();
  $("#vid-cap").textContent = VIDS[k];
}));
$("#vid-cap").textContent = VIDS.building;

/* ───────────── pipeline stepper ───────────── */
const T = window.TRIALS || {};
const l1Gain = (eng) => { const l = T[eng] && T[eng].l1; return l ? Math.round((1 - l.l1_on.rms / l.l1_off.rms) * 100) : null; };
const STEPS = [
  ["Discover", "what's on board", "discovery.py",
   "Probes the flight controller and the companion computer's buses, matches devices against a driver registry, and writes a Capability Manifest: estimator, obstacle sensor, cameras, and which missions this hardware may fly.",
   "2 / 2", "correct manifests on every simulator, no manual edits"],
  ["Onboard", "2-minute ID flight", "onboarding.py",
   "An automatic flight: lift-off ramp, hover, roll and pitch doublets, a climb pulse, a level dash, then an envelope ramp at 30 / 60 / 80 % of the speed limit. Each fit runs while the drone keeps holding position.",
   "≤ 0.1 %", "hover-thrust error against ground truth, both drones, PX4 included"],
  ["Model", "gains from physics", "vehicle_model.py · control.py · assurance.py",
   "Every controller gain, tilt and acceleration limit is derived from the measured model. An L1 adaptive term cancels wind and payload forces, and a Simplex runtime monitor falls back to a safe hold if tracking breaks down.",
   (l1Gain("mujoco") != null ? "−" + l1Gain("mujoco") + " %" : "L1"), "tracking error in 4 m/s gusty wind with L1 on, and no safety trip (MuJoCo)"],
  ["Govern", "speed it can stop from", "governor.py",
   "Caps speed so the drone can always stop inside what it currently sees, using live sensing range, measured latency and braking acceleration. Fog shortens the range; the limit follows.",
   "5.8 → 1.5", "m/s speed limit from clear air to 5 m visibility"],
  ["Navigate", "map, plan, explore", "mapping.py · planning.py · navigation.py",
   "Fuses depth or LiDAR into an occupancy grid and distance field, plans with A* plus clearance-keeping shortcuts, replans continuously, and explores frontiers indoors.",
   "20 / 20", "unknown obstacle courses crossed, zero collisions"],
  ["Search", "find, confirm, return", "perception_sar.py · sar_mission.py",
   "Thermal and RGB detection with geolocation, multi-view confirmation, and a behaviour tree with battery, datalink, fault and operator monitors that bring the drone home.",
   "39 / 40", "victims found across 9 mock scenarios"],
];
let stepI = 0;
$("#steps").innerHTML = STEPS.map(([t, s], i) => `<li><button data-i="${i}" class="${i ? "" : "on"}"><span class="n">0${i + 1}</span><span class="t">${t}</span><span class="s">${s}</span></button></li>`).join("");
function showStep(i) {
  stepI = i;
  $$("#steps button").forEach((b) => b.classList.toggle("on", +b.dataset.i === i));
  const [t, , file, text, v, l] = STEPS[i];
  const d = $("#step-detail");
  d.innerHTML = `<div><h3>${t}</h3><div class="file">${file}</div><p>${text}</p></div><div class="metric"><div class="v">${v}</div><div class="l">${l}</div></div>`;
  d.classList.remove("fade-in"); void d.offsetWidth; d.classList.add("fade-in");
}
$$("#steps button").forEach((b) => b.addEventListener("click", () => showStep(+b.dataset.i)));
$("#steps").addEventListener("keydown", (e) => {
  if (e.key === "ArrowRight" || e.key === "ArrowLeft") {
    const n = (stepI + (e.key === "ArrowRight" ? 1 : STEPS.length - 1)) % STEPS.length;
    showStep(n); $$("#steps button")[n].focus();
  }
});
showStep(0);

/* ───────────── two-drone trial explorer ───────────── */
const ENGINES = [["numpy", "NumPy sim"], ["mujoco", "MuJoCo"], ["px4", "PX4 SITL + Gazebo"]].filter(([k]) => T[k]);
const DRONE_DESC = {
  numpy: ["Small quad · 0.65 kg · depth camera", "Heavy hex · 4.2 kg · LiDAR + thermal"],
  mujoco: ["Small quad · 0.65 kg · depth camera", "Heavy hex · 4.2 kg · LiDAR + thermal"],
  px4: ["PX4 x500 · 2.06 kg · no GNSS, vision odometry", "Generated hexacopter · 4.2 kg · GNSS"],
};
const ENG_NOTE = {
  numpy: "Python rigid-body simulator, the Phase-1 reference.",
  mujoco: "An independent physics engine: contacts, motor lag, a different integrator.",
  px4: "The real PX4 v1.17 autopilot in the loop over ROS 2 / uXRCE-DDS, Gazebo Harmonic physics, a fresh simulator for every flight. The two misses are narrow: drone B's 60 % envelope step tracked 0.59 m against a 0.5 m limit, so it capped itself at 1.5 m/s, then peaked 2 % above that cap.",
};
let eng = ENGINES.length ? ENGINES[ENGINES.length - 1][0] : null, drone = 0, mission = 0, tCur = null, tPlay = null;
const pct = (a, b) => ((a / b - 1) * 100);
function renderTrial() {
  const E = T[eng], D = E.drones[drone];
  const [uId, uTr] = D.u_hover, [wId, wTr] = D.tw;
  $("#ident").innerHTML = `<div class="name">Drone ${"AB"[drone]}</div><div class="desc">${DRONE_DESC[eng][drone]}</div>` +
    `<div class="row"><span class="k">Hover thrust, identified</span><span class="v">${uId.toFixed(4)}<small>truth ${uTr.toFixed(4)} · ${pct(uId, uTr) >= 0 ? "+" : ""}${pct(uId, uTr).toFixed(2)} %</small></span></div>` +
    `<div class="row"><span class="k">Thrust-to-weight</span><span class="v">${wId.toFixed(2)}<small>truth ${wTr.toFixed(2)}</small></span></div>` +
    `<div class="row"><span class="k">Speed limit it gave itself</span><span class="v">${D.v_max.toFixed(1)} m/s<small>${D.accepted ? "onboarding accepted" : "envelope capped"}</small></span></div>`;
  $("#gates").innerHTML = (E.gates || []).map(([g, ok]) => `<li><span class="ic ${ok ? "" : "x"}">${ok ? "✓" : "✕"}</span><span>${g}</span></li>`).join("");
  $("#eng-note").textContent = ENG_NOTE[eng];
  segment($("#mission-tabs"), D.missions.map((m, i) => [i, m.name.replace(" (wind)", " · wind")]), (k) => { mission = +k; tCur = null; stopT(); drawTrialFlight(); }, mission);
  drawTrialFlight();
  drawRobust();
}
function drawTrialFlight() {
  const M = T[eng].drones[drone].missions[mission];
  const n = M.t.length;
  const i = tCur == null ? n - 1 : tCur;
  // path (equal aspect)
  const host = $("#path-chart");
  const xs = M.x.concat(M.xr), ys = M.y.concat(M.yr);
  let x0 = Math.min(...xs), x1 = Math.max(...xs), y0 = Math.min(...ys), y1 = Math.max(...ys);
  const W = host.clientWidth, H = host.clientHeight, pad = 18;
  const s = Math.min((W - 2 * pad) / (x1 - x0 || 1), (H - 2 * pad) / (y1 - y0 || 1));
  const ox = (W - s * (x1 - x0)) / 2, oy = (H - s * (y1 - y0)) / 2;
  const X = (v) => ox + (v - x0) * s, Y = (v) => H - oy - (v - y0) * s;
  host.innerHTML = "";
  const svg = el("svg", { viewBox: `0 0 ${W} ${H}`, role: "img", "aria-label": `${M.name}: top view of reference and flown path` }, host);
  line(svg, M.xr.map((v, k) => [X(v), Y(M.yr[k])]), css("--axis"), { "stroke-dasharray": "5 4", "stroke-width": 1.5 });
  line(svg, M.x.map((v, k) => [X(v), Y(M.y[k])]), css("--s1"), { opacity: 0.22 });
  line(svg, M.x.slice(0, i + 1).map((v, k) => [X(v), Y(M.y[k])]), css("--s1"));
  el("circle", { cx: X(M.x[i]), cy: Y(M.y[i]), r: 6, fill: css("--black"), stroke: "#fff", "stroke-width": 2 }, svg);
  const sc = 10 ** Math.floor(Math.log10((x1 - x0) / 3)); const bar = [1, 2, 5, 10].map((k) => k * sc).filter((v) => v * s < W / 3).pop() || sc;
  el("line", { x1: 10, x2: 10 + bar * s, y1: H - 8, y2: H - 8, stroke: css("--ink-3"), "stroke-width": 2 }, svg);
  el("text", { x: 10, y: H - 13 }, svg).textContent = `${bar} m`;
  // speed + error
  const tmax = M.t[n - 1];
  const ymax = Math.max(M.v_max, ...M.speed) * 1.15;
  const f = frame($("#tspeed-chart"), { xmin: 0, xmax: tmax, ymin: 0, ymax, ylabel: "m/s" });
  el("line", { x1: f.m.l, x2: f.W - f.m.r, y1: f.y(M.v_max), y2: f.y(M.v_max), stroke: css("--s2"), "stroke-width": 1.5, "stroke-dasharray": "6 4" }, f.svg);
  el("text", { x: f.W - f.m.r, y: f.y(M.v_max) - 6, "text-anchor": "end", class: "lbl" }, f.svg).textContent = `limit ${M.v_max.toFixed(2)}`;
  line(f.svg, M.t.map((t, k) => [f.x(t), f.y(M.speed[k])]), css("--s1"));
  const emax = Math.max(0.5, ...M.err) * 1.1;
  const fe = frame($("#terr-chart"), { xmin: 0, xmax: tmax, ymin: 0, ymax: emax, xlabel: "time (s)", ylabel: "error m", yticks: niceTicks(0, emax, 2) });
  line(fe.svg, M.t.map((t, k) => [fe.x(t), fe.y(M.err[k])]), css("--s1"), { "stroke-width": 1.5 });
  for (const ff of [f, fe]) {
    el("line", { x1: ff.x(M.t[i]), x2: ff.x(M.t[i]), y1: ff.m.t, y2: ff.H - ff.m.b, stroke: css("--ink"), "stroke-width": 1, opacity: tCur == null ? 0 : 0.5 }, ff.svg);
    hitArea(ff, ff.svg.parentNode, (q, e) => {
      const k = Math.max(0, Math.min(n - 1, Math.round(q * (n - 1))));
      tCur = k; stopT(); drawTrialFlight();
      showTip(`<b>t = ${M.t[k].toFixed(1)} s</b>${row("ground speed", M.speed[k].toFixed(2) + " m/s")}${row("limit", M.v_max.toFixed(2) + " m/s")}${row("tracking error", M.err[k].toFixed(2) + " m")}`, e.clientX, e.clientY);
    }, hideTip);
  }
  const sl = $("#t-scrub"); sl.max = n - 1; sl.value = i;
  $("#t-time").textContent = `${M.t[i].toFixed(1)} s`;
}
$("#t-scrub").addEventListener("input", (e) => { stopT(); tCur = +e.target.value; drawTrialFlight(); });
function stopT() { if (tPlay) { cancelAnimationFrame(tPlay); tPlay = null; } $("#t-play").textContent = "▶"; }
$("#t-play").addEventListener("click", () => {
  if (tPlay) return stopT();
  const M = T[eng].drones[drone].missions[mission];
  if (tCur == null || tCur >= M.t.length - 1) tCur = 0;
  $("#t-play").textContent = "❚❚";
  let last = performance.now();
  const speed = Math.max(4, M.t[M.t.length - 1] / 20);       // whole flight in ~20 s
  const step = (now) => {
    const adv = ((now - last) / 1000) * speed / 0.1;
    if (adv >= 1) { tCur = Math.min(M.t.length - 1, tCur + Math.floor(adv)); last = now; drawTrialFlight(); }
    if (tCur >= M.t.length - 1) return stopT();
    tPlay = requestAnimationFrame(step);
  };
  tPlay = requestAnimationFrame(step);
});
function drawRobust() {
  const E = T[eng], fp = E.fingerprint, uStored = E.drones[1].u_hover[0];
  $("#fp").innerHTML = `<div class="box"><span>stored</span><b>${uStored.toFixed(3)}</b></div><div class="arr">→</div>` +
    `<div class="box hot"><span>measured</span><b>+${(fp.payload * 100).toFixed(1)}%</b></div><div class="arr">→</div>` +
    `<div class="box"><span>updated</span><b>${fp.reid.toFixed(3)}</b></div>` +
    `<p class="cap" style="grid-column:1/-1;margin:8px 0 0">Truth with the payload: ${fp.true.toFixed(3)}. Without it, the same check differs by ${(fp.same * 100).toFixed(1)} %.</p>`;
  const on = E.l1.l1_on, off = E.l1.l1_off, mx = Math.max(on.rms, off.rms) * 1.15;
  $("#l1-bars").innerHTML = [["L1 on", on, ""], ["L1 off", off, "k"]].map(([n, m, c]) =>
    `<div class="bar-row"><span>${n}</span><div class="bar-track"><div class="bar-fill ${c}" style="width:0%" data-w="${(m.rms / mx) * 100}"></div></div><span class="v">${m.rms.toFixed(2)} m</span></div>`).join("") +
    `<div class="bar-note">${Math.round((1 - on.rms / off.rms) * 100)} % lower with L1 · max error ${on.max_err.toFixed(2)} vs ${off.max_err.toFixed(2)} m${off.trips ? " · without L1 the safety monitor tripped" : ""}</div>`;
  requestAnimationFrame(() => $$("#l1-bars .bar-fill").forEach((b) => { b.style.width = b.dataset.w + "%"; }));
}
if (eng) {
  segment($("#eng-tabs"), ENGINES, (k) => { eng = k; tCur = null; stopT(); renderTrial(); }, ENGINES.length - 1);
  segment($("#drone-tabs"), [[0, "Drone A"], [1, "Drone B"]], (k) => { drone = +k; mission = 0; tCur = null; stopT(); renderTrial(); });
  renderTrial();
}

/* ───────────── latency scatter ───────────── */
const LAT = {
  numpy: [["rand00 octo 0.90 kg",66,62],["rand01 hex 6.90 kg",44,42],["rand02 octo 0.98 kg",24,19],["rand03 octo 0.81 kg",29,25],["rand04 octo 1.85 kg",31,26],["rand05 octo 4.50 kg",21,18],["rand06 hex 1.12 kg",41,36],["rand07 octo 5.88 kg",74,68],["rand08 octo 7.70 kg",41,39],["rand09 hex 0.94 kg",79,75],["rand10 octo 0.75 kg",73,70],["rand11 quad 1.78 kg",28,23],["rand12 hex 6.82 kg",24,22],["rand13 octo 5.19 kg",18,15],["rand14 quad 1.18 kg",66,62],["rand15 octo 4.61 kg",40,37],["rand16 hex 1.45 kg",76,71],["rand17 octo 0.65 kg",59,55],["rand18 octo 3.43 kg",55,52],["rand19 hex 6.41 kg",54,50]],
  mujoco: [["rand00 octo 0.90 kg",70,62],["rand01 hex 6.90 kg",46,42],["rand02 octo 0.98 kg",26,19],["rand03 octo 0.81 kg",31,25],["rand04 octo 1.85 kg",32,26],["rand05 octo 4.50 kg",21,18],["rand06 hex 1.12 kg",42,36],["rand07 octo 5.88 kg",74,68]],
};
$("#lat-legend").innerHTML = `<span><i class="dot g"></i>NumPy (20)</span><span><i class="dot k"></i>MuJoCo (8)</span>`;
function drawLatency() {
  const host = $("#lat-chart");
  const f = frame(host, { xmin: 10, xmax: 80, ymin: 10, ymax: 80, xlabel: "true latency (ms)", yticks: [20, 40, 60, 80], xticks: [20, 40, 60, 80] });
  el("line", { x1: f.x(10), y1: f.y(10), x2: f.x(80), y2: f.y(80), stroke: css("--axis"), "stroke-dasharray": "4 4" }, f.svg);
  for (const key of ["numpy", "mujoco"]) {
    for (const [n, id, tr] of LAT[key]) {
      const style = key === "numpy" ? { fill: css("--s1"), stroke: "#fff", "stroke-width": 1.5 } : { fill: "#fff", stroke: css("--s2"), "stroke-width": 2 };
      const c = el("circle", { cx: f.x(tr), cy: f.y(id), r: 4.5, ...style }, f.svg);
      const hit = el("circle", { cx: f.x(tr), cy: f.y(id), r: 10, fill: "transparent" }, f.svg);
      hit.addEventListener("mousemove", (e) => { c.setAttribute("r", 6.5); showTip(`<b>${n}</b>${row(key === "numpy" ? "NumPy" : "MuJoCo", "")}${row("identified", id + " ms")}${row("true", tr + " ms")}`, e.clientX, e.clientY); });
      hit.addEventListener("mouseleave", () => { c.setAttribute("r", 4.5); hideTip(); });
    }
  }
}

/* ───────────── speed governor ───────────── */
const PRESETS = {
  A: { d: 5, lat: 35, plat: 50, tau: 37.3, tw: 4.08, tilt: 45, drag: 0.0121, hs: true },
  B: { d: 20, lat: 63.8, plat: 100, tau: 97.8, tw: 1.89, tilt: 30, drag: 0.0135, hs: false },
  D: { d: 5, lat: 100, plat: 50, tau: 100, tw: 2.0, tilt: 20, drag: 0.05, hs: false },
};
const SLIDERS = [
  ["d", "Sensing range", 1.5, 30, 0.5, "m"],
  ["lat", "Command latency", 10, 150, 1, "ms"],
  ["tau", "Rate-loop lag", 20, 150, 1, "ms"],
  ["tw", "Thrust-to-weight", 1.5, 5, 0.01, ""],
  ["tilt", "Tilt limit", 15, 60, 1, "°"],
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
  const vMode = p.hs && p.tw >= 2 ? Infinity : 5;
  const terms = { "stopping distance": vStop, drag: vDrag, "mode cap": vMode };
  const bind = Object.keys(terms).reduce((a, b) => (terms[a] <= terms[b] ? a : b));
  return { v: terms[bind], bind, terms, tReact, aBrake };
}
function buildSliders() {
  const host = $("#sliders");
  host.innerHTML = "";
  for (const [k, label, lo, hi, st] of SLIDERS) {
    const w = document.createElement("div");
    w.className = "slider";
    w.innerHTML = `<label for="s-${k}"><span>${label}</span><span id="v-${k}"></span></label><input type="range" id="s-${k}" min="${lo}" max="${hi}" step="${st}">`;
    host.append(w);
    const inp = $("input", w);
    inp.value = gov[k];
    inp.addEventListener("input", () => { gov[k] = +inp.value; updateGov(); });
  }
}
function updateGov() {
  for (const [k, , , , st, unit] of SLIDERS) $(`#v-${k}`).textContent = (+gov[k]).toFixed(st < 0.1 ? 2 : st < 1 ? 1 : 0) + (unit ? " " + unit : "");
  const hs = $("#g-hs"); hs.disabled = gov.tw < 2; hs.checked = gov.hs && gov.tw >= 2;
  const r = governor(gov);
  $("#g-v").textContent = r.v.toFixed(2) + " m/s";
  const t = r.terms;
  const rw = (name, v) => `<span class="${r.bind === name ? "bind" : ""}">${name}${r.bind === name ? " ◂" : ""}</span><b>${fmt(v)} m/s</b>`;
  $("#g-terms").innerHTML = rw("stopping distance", t["stopping distance"]) + rw("drag", t.drag) + rw("mode cap", t["mode cap"]) +
    `<span>reaction time</span><b>${(r.tReact * 1000).toFixed(0)} ms</b><span>braking</span><b>${r.aBrake.toFixed(1)} m/s²</b>`;
  drawGovChart();
}
function drawGovChart() {
  const host = $("#gov-chart");
  const pts = [];
  for (let d = 1; d <= 30.001; d += 0.25) pts.push([d, governor(gov, d).v]);
  const ymax = Math.max(6, Math.ceil(Math.max(...pts.map((p) => p[1])) + 1));
  const f = frame(host, { xmin: 0, xmax: 30, ymin: 0, ymax, xlabel: "sensing range (m)", ylabel: "m/s" });
  const g300 = css("--g300");
  el("path", { d: pathD([[f.x(1), f.y(0)], ...pts.map(([a, b]) => [f.x(a), f.y(b)]), [f.x(30), f.y(0)]]) + "Z", fill: g300, opacity: 0.12 }, f.svg);
  line(f.svg, pts.map(([a, b]) => [f.x(a), f.y(b)]), g300);
  const cur = governor(gov);
  el("circle", { cx: f.x(gov.d), cy: f.y(cur.v), r: 6, fill: "#fff", stroke: g300, "stroke-width": 3 }, f.svg);
  const cross = el("line", { y1: f.m.t, y2: f.H - f.m.b, stroke: "rgba(255,255,255,.35)", visibility: "hidden" }, f.svg);
  hitArea(f, host, (q, e) => {
    const d = Math.max(1, Math.min(30, q * 30)), g = governor(gov, d);
    cross.setAttribute("x1", f.x(d)); cross.setAttribute("x2", f.x(d)); cross.setAttribute("visibility", "visible");
    showTip(`<b>sensing ${d.toFixed(1)} m</b>${row("speed limit", g.v.toFixed(2) + " m/s")}${row("binding", g.bind)}`, e.clientX, e.clientY);
  }, () => { cross.setAttribute("visibility", "hidden"); hideTip(); });
}
$$("#presets button").forEach((b) => b.addEventListener("click", () => {
  $$("#presets button").forEach((x) => x.classList.toggle("on", x === b));
  gov = { ...PRESETS[b.dataset.preset] }; buildSliders(); updateGov();
}));
$("#g-hs").addEventListener("change", (e) => { gov.hs = e.target.checked; updateGov(); });
buildSliders();

/* ───────────── obstacle course in fog ───────────── */
const F = window.FLIGHTS;
let run = 0, cursor = null, playing = null;
segment($("#fog-tabs"), [[0, "Clear air"], [1, "Fog · 8 m"], [2, "Fog · 5 m"]], (k) => { run = +k; cursor = null; stopPlay(); drawFlight(); });
const median = (a) => { const s = [...a].sort((x, y) => x - y); return s[Math.floor(s.length / 2)]; };
function limitAt(R, t) {
  let lo = 0, hi = R.vlim.length - 1;
  while (lo < hi) { const m = (lo + hi + 1) >> 1; if (R.vlim[m][0] <= t) lo = m; else hi = m - 1; }
  return R.vlim[lo];
}
function drawMap() {
  const R = F.runs[run], g = R.grid, cv = $("#map"), ctx = cv.getContext("2d");
  const pts = R.obstacles.flat().concat(R.path), pad = 1.5;
  const vx0 = Math.min(...pts.map((p) => p[0])) - pad, vx1 = Math.max(...pts.map((p) => p[0])) + pad;
  const vy0 = Math.min(...pts.map((p) => p[1])) - pad, vy1 = Math.max(...pts.map((p) => p[1])) + pad;
  const W = cv.clientWidth, H = Math.round(W * (vy1 - vy0) / (vx1 - vx0)), dpr = devicePixelRatio || 1;
  cv.style.height = H + "px"; cv.width = W * dpr; cv.height = H * dpr; ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  const s = W / (vx1 - vx0), X = (x) => (x - vx0) * s, Y = (y) => H - (y - vy0) * s;
  ctx.fillStyle = css("--map-unknown"); ctx.fillRect(0, 0, W, H);
  const free = css("--map-free"), occ = css("--map-occ"), cw = g.res * s + 0.6;
  for (let i = 0; i < g.nx; i++) for (let j = 0; j < g.ny; j++) {
    const c = g.cells.charCodeAt(i * g.ny + j) - 48;
    if (!c) continue;
    ctx.fillStyle = c === 2 ? occ : free;
    ctx.fillRect(X(g.x0 + i * g.res), Y(g.y0 + (j + 1) * g.res), cw, cw);
  }
  ctx.strokeStyle = css("--black"); ctx.lineWidth = 1.4;
  for (const poly of R.obstacles) { ctx.beginPath(); poly.forEach(([x, y], k) => (k ? ctx.lineTo(X(x), Y(y)) : ctx.moveTo(X(x), Y(y)))); ctx.closePath(); ctx.stroke(); }
  const n = cursor == null ? R.path.length - 1 : cursor, s1 = css("--s1");
  ctx.lineCap = ctx.lineJoin = "round"; ctx.strokeStyle = s1;
  ctx.globalAlpha = 0.25; ctx.lineWidth = 2.5; ctx.beginPath(); R.path.forEach(([x, y], k) => (k ? ctx.lineTo(X(x), Y(y)) : ctx.moveTo(X(x), Y(y)))); ctx.stroke();
  ctx.globalAlpha = 1; ctx.lineWidth = 3; ctx.beginPath(); R.path.slice(0, n + 1).forEach(([x, y], k) => (k ? ctx.lineTo(X(x), Y(y)) : ctx.moveTo(X(x), Y(y)))); ctx.stroke();
  ctx.font = "600 12px system-ui";
  for (const [p, label] of [[R.start, "start"], [R.goal, "goal"]]) {
    ctx.fillStyle = css("--black"); ctx.beginPath(); ctx.arc(X(p[0]), Y(p[1]), 5, 0, 7); ctx.fill(); ctx.fillText(label, X(p[0]) - 14, Y(p[1]) - 10);
  }
  const [dx, dy] = R.path[n];
  ctx.fillStyle = css("--black"); ctx.strokeStyle = "#fff"; ctx.lineWidth = 2.5;
  ctx.beginPath(); ctx.arc(X(dx), Y(dy), 7, 0, 7); ctx.fill(); ctx.stroke();
}
function drawSpeed() {
  const R = F.runs[run], host = $("#speed-chart");
  const xmax = Math.ceil(R.t[R.t.length - 1] / 5) * 5;
  const f = frame(host, { xmin: 0, xmax, ymin: 0, ymax: 7, xlabel: "time (s)", ylabel: "m/s" });
  line(f.svg, R.vlim.map(([t, v]) => [f.x(t), f.y(v)]), css("--s2"), { "stroke-dasharray": "6 4", "stroke-width": 1.6 });
  line(f.svg, R.t.map((t, i) => [f.x(t), f.y(R.speed[i])]), css("--s1"));
  const cross = el("line", { y1: f.m.t, y2: f.H - f.m.b, stroke: css("--ink"), opacity: 0.5, visibility: "hidden" }, f.svg);
  const dot = el("circle", { r: 5, fill: css("--black"), stroke: "#fff", "stroke-width": 2, visibility: "hidden" }, f.svg);
  const place = (i) => {
    cross.setAttribute("x1", f.x(R.t[i])); cross.setAttribute("x2", f.x(R.t[i])); cross.setAttribute("visibility", "visible");
    dot.setAttribute("cx", f.x(R.t[i])); dot.setAttribute("cy", f.y(R.speed[i])); dot.setAttribute("visibility", "visible");
  };
  if (cursor != null) place(cursor);
  hitArea(f, host, (q, e) => {
    const i = Math.max(0, Math.min(R.t.length - 1, Math.round((q * xmax) / 0.1)));
    place(i);
    const L = limitAt(R, R.t[i]);
    showTip(`<b>t = ${R.t[i].toFixed(1)} s</b>${row("ground speed", R.speed[i].toFixed(2) + " m/s")}${row("limit", L[1].toFixed(2) + " m/s")}${row("sensing range", L[2] == null ? "–" : L[2].toFixed(1) + " m")}`, e.clientX, e.clientY);
  }, () => { hideTip(); if (cursor == null) { cross.setAttribute("visibility", "hidden"); dot.setAttribute("visibility", "hidden"); } else place(cursor); });
}
function drawFlight() {
  const R = F.runs[run];
  const vl = R.vlim.filter((v) => v[0] > 3).map((v) => v[1]);
  const ds = R.vlim.filter((v) => v[0] > 3 && v[2] != null).map((v) => v[2]);
  $("#fog-stats").innerHTML = [
    [R.result === "arrived" ? "Arrived" : R.result, `${R.collisions} collisions`],
    [R.t[R.t.length - 1].toFixed(0) + " s", `${R.replans} replans`],
    [median(ds).toFixed(1) + " m", "median sensing range"],
    [median(vl).toFixed(1) + " m/s", "median speed limit"],
  ].map(([v, l]) => `<div><div class="stat-v">${v}</div><div class="stat-l">${l}</div></div>`).join("");
  const sc = $("#scrub"); sc.max = R.path.length - 1; sc.value = cursor == null ? sc.max : cursor;
  $("#scrub-t").textContent = `${R.t[+sc.value].toFixed(1)} s`;
  drawMap(); drawSpeed();
}
$("#scrub").addEventListener("input", (e) => { stopPlay(); cursor = +e.target.value; drawFlight(); });
function stopPlay() { if (playing) { cancelAnimationFrame(playing); playing = null; } $("#play").textContent = "▶"; }
$("#play").addEventListener("click", () => {
  if (playing) return stopPlay();
  const R = F.runs[run];
  if (cursor == null || cursor >= R.path.length - 1) cursor = 0;
  $("#play").textContent = "❚❚";
  let last = performance.now();
  const step = (now) => {
    const adv = ((now - last) / 1000) * 4 / 0.1;
    if (adv >= 1) { cursor = Math.min(R.path.length - 1, cursor + Math.floor(adv)); last = now; drawFlight(); }
    if (cursor >= R.path.length - 1) return stopPlay();
    playing = requestAnimationFrame(step);
  };
  playing = requestAnimationFrame(step);
});

/* ───────────── SAR: replay + injected events ───────────── */
$$("#replay-tabs button").forEach((b) => b.addEventListener("click", () => {
  $$("#replay-tabs button").forEach((x) => x.classList.toggle("on", x === b));
  $("#replay").src = b.dataset.src; $("#replay-open").href = b.dataset.src;
}));
const INJ = {
  "Low battery": [[12.24, "Takeoff (outdoor search)"], [60.07, "Victim 0 confirmed at (51.2, 10.2)"], [106.27, "Victim 1 confirmed at (24.4, 24.5)"], [134.46, "Battery 34 %: returning home (needs 19.0 Wh + reserve)"], [136.03, "Victim 2 confirmed on the way home"], [217.42, "Landed 0.1 m from home, 27 % left"]],
  "Link loss": [[12.22, "Takeoff (outdoor search)"], [50.0, "Datalink lost: continuing autonomously, storing detections"], [69.41, "Victim 1 confirmed at (95.9, 10.4)"], [89.7, "Candidate 2 not seen again: rejected"], [110.01, "No datalink for 60 s: returning to regain it"], [150.01, "Datalink restored, resuming search"], [324.88, "Coverage complete: 5 / 5 found"], [402.52, "Landed 0.3 m from home"]],
  "Estimator fault": [[12.21, "Takeoff (outdoor search)"], [59.44, "Victim 0 confirmed at (48.1, 5.9)"], [70.01, "Runtime assurance: estimator unhealthy"], [70.01, "Holding, then landing; last state reported"]],
  "Operator": [[12.3, "Takeoff (outdoor search)"], [45.0, "Operator: pause → holding position"], [55.0, "Operator: resume"], [70.0, "Operator: go to (60, 30)"], [81.97, "Victim 0 confirmed at (64.2, 27.1)"], [120.01, "Operator: return to launch"], [201.98, "Landed 0.5 m from home"]],
};
const kindOf = (t) => /^Victim/.test(t) ? "victim" : /^Operator/.test(t) ? "op" : /lost|fault|unhealthy|Battery|No datalink|rejected/i.test(t) ? "alert" : "";
segment($("#inj-tabs"), Object.keys(INJ).map((k) => [k, k]), (k) => showInj(k));
function showInj(k) {
  $("#inj-log").innerHTML = INJ[k].map(([t, x], i) => `<li style="animation-delay:${REDUCED ? 0 : i * 70}ms"><span class="t">${t.toFixed(0)} s</span><i class="k ${kindOf(x)}"></i><span>${x}</span></li>`).join("");
}
showInj("Low battery");

/* ───────────── redraw on resize ───────────── */
function drawAll() { drawLatency(); updateGov(); drawFlight(); if (eng) drawTrialFlight(); }
let rt; addEventListener("resize", () => { clearTimeout(rt); rt = setTimeout(drawAll, 120); });
drawAll();
