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
const ICO = [
  '<circle cx="12" cy="12" r="2"/><path d="M12 4a8 8 0 0 1 8 8M12 7.5a4.5 4.5 0 0 1 4.5 4.5M4 12a8 8 0 0 0 8 8"/>',
  '<path d="M2 14c2.5 0 2.5-6 5-6s2.5 8 5 8 2.5-8 5-8 2.5 6 5 6"/>',
  '<path d="M4 6h10M18 6h2M4 12h4M12 12h8M4 18h12"/><circle cx="16" cy="6" r="2"/><circle cx="10" cy="12" r="2"/><circle cx="18" cy="18" r="2"/>',
  '<path d="M4 17a8 8 0 1 1 16 0"/><path d="M12 17l4-5"/><circle cx="12" cy="17" r="1.2"/>',
  '<circle cx="5" cy="18" r="2"/><circle cx="19" cy="6" r="2"/><path d="M7 18h6a3 3 0 0 0 0-6h-2a3 3 0 0 1 0-6h6"/>',
  '<circle cx="12" cy="9" r="2.5"/><path d="M7.5 18c.8-3 2.4-4.5 4.5-4.5s3.7 1.5 4.5 4.5M3 7V3h4M17 3h4v4M21 17v4h-4M7 21H3v-4"/>',
];
const icon = (i) => `<svg class="ico" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.8" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true">${ICO[i]}</svg>`;
$("#steps").innerHTML = STEPS.map(([t, s], i) => `<li><button data-i="${i}" class="${i ? "" : "on"}">${icon(i)}<span class="n">0${i + 1}</span><span class="t">${t}</span><span class="s">${s}</span></button></li>`).join("");
function placeStepDrone() {
  const li = $$("#steps li")[stepI], dr = $("#step-drone");
  if (li && dr) dr.style.left = li.offsetLeft + li.offsetWidth / 2 + "px";
}
addEventListener("resize", placeStepDrone);
function showStep(i) {
  stepI = i;
  $$("#steps button").forEach((b) => b.classList.toggle("on", +b.dataset.i === i));
  const [t, , file, text, v, l] = STEPS[i];
  const d = $("#step-detail");
  d.innerHTML = `<div><h3>${t}</h3><div class="file">${file}</div><p>${text}</p></div><div class="metric"><div class="v">${v}</div><div class="l">${l}</div></div>`;
  d.classList.remove("fade-in"); void d.offsetWidth; d.classList.add("fade-in");
  placeStepDrone();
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
  px4: "The real PX4 v1.17 autopilot in the loop over ROS 2 / uXRCE-DDS, Gazebo Harmonic physics, a fresh simulator for every flight. The hexacopter needed two PX4 settings: no GNSS delay (Gazebo has none) and rate gains sized for its inertia.",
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
/* side view: fly at the limit toward a wall at the sensing range, react, brake, stop before the margin */
const stopViz = (() => {
  const svg = $("#stop-svg");
  let st = null, t0 = 0, on = true;
  new IntersectionObserver((e) => { on = e[0].isIntersecting; }).observe(svg);
  function layout() {
    const W = svg.clientWidth || 400, H = 124, d = gov.d, xmax = Math.max(d + 1.5, 6);
    const x0 = 64, k = (W - x0 - 18) / xmax, gy = 96, dy = 48;
    return { W, H, d, x0, k, gy, dy, X: (m) => x0 + m * k };
  }
  function draw(pos, pitch) {
    if (!st) return;
    const L = layout(), { v, tReact, aBrake } = st, dReact = v * tReact, dBrake = v > 0 ? (v * v) / (2 * aBrake) : 0;
    svg.setAttribute("viewBox", `0 0 ${L.W} ${L.H}`);
    const nose = L.X(pos);
    svg.innerHTML = `<defs><pattern id="hatch" width="6" height="6" patternUnits="userSpaceOnUse" patternTransform="rotate(45)"><rect width="2" height="6" fill="#8fa59a"/></pattern>
      <linearGradient id="beam" x1="0" x2="1"><stop offset="0" stop-color="#8cc7a5" stop-opacity=".35"/><stop offset="1" stop-color="#8cc7a5" stop-opacity=".04"/></linearGradient></defs>
      <line x1="0" x2="${L.W}" y1="${L.gy + 8}" y2="${L.gy + 8}" stroke="rgba(255,255,255,.15)" stroke-dasharray="4 5"/>
      <polygon points="${nose},${L.dy} ${L.X(L.d)},${L.dy - 26} ${L.X(L.d)},${L.dy + 26}" fill="url(#beam)"/>
      <line x1="${nose}" x2="${L.X(L.d)}" y1="${L.dy}" y2="${L.dy}" stroke="#8cc7a5" stroke-width="2" stroke-dasharray="2 4"/>
      <rect x="${L.X(L.d)}" y="10" width="12" height="${L.gy - 2}" fill="url(#hatch)" stroke="#8fa59a"/>
      <text x="${L.X(L.d) - 6}" y="20" text-anchor="end" fill="#cfe0d6" font-size="11.5" font-weight="600">obstacle at ${L.d.toFixed(1)} m</text>
      <rect x="${L.X(0)}" y="${L.gy}" width="${Math.max(0, dReact * L.k)}" height="7" fill="#e8f2ec" rx="1.5"/>
      <rect x="${L.X(dReact)}" y="${L.gy}" width="${Math.max(0, dBrake * L.k)}" height="7" fill="#2a8a57" rx="1.5"/>
      <rect x="${L.X(L.d - 1)}" y="${L.gy}" width="${L.k}" height="7" fill="url(#hatch)"/>
      <g transform="translate(${nose - 60} ${L.dy - 25}) rotate(${pitch} 60 25)" color="#ffffff"><use href="#side" width="60" height="25"/></g>`;
  }
  function frame(now) {
    if (st && on && !REDUCED) {
      const { v, tReact, aBrake } = st, tStop = tReact + (v > 0 ? v / aBrake : 0);
      const slow = Math.max(1, tStop / 2.2), cyc = tStop * slow + 1.4;
      const tt = (((now - t0) / 1000) % cyc) / slow;
      let pos, pitch;
      if (tt < tReact) { pos = v * tt; pitch = 8; }
      else if (tt < tStop) { const b = tt - tReact; pos = v * tReact + v * b - 0.5 * aBrake * b * b; pitch = -Math.min(25, gov.tilt * 0.7); }
      else { pos = v * tReact + (v > 0 ? (v * v) / (2 * aBrake) : 0); pitch = 0; }
      draw(pos, pitch);
    }
    requestAnimationFrame(frame);
  }
  requestAnimationFrame(frame);
  return { set(r) { st = r; t0 = performance.now(); if (REDUCED) draw(r.v * r.tReact + (r.v > 0 ? (r.v * r.v) / (2 * r.aBrake) : 0), 0); } };
})();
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
  stopViz.set(r);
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

/* ───────────── scroll progress: a drone flies along the header ───────────── */
(() => {
  const bar = $("#prog-bar"), dr = $("#prog-drone");
  let queued = false;
  const upd = () => {
    queued = false;
    const p = Math.min(1, Math.max(0, scrollY / Math.max(1, document.documentElement.scrollHeight - innerHeight)));
    bar.style.width = p * 100 + "%";
    dr.style.left = `calc(${p * 100}% ${p < 0.02 ? "+ 12px" : p > 0.98 ? "- 12px" : ""})`;
  };
  addEventListener("scroll", () => { if (!queued) { queued = true; requestAnimationFrame(upd); } }, { passive: true });
  upd();
})();
placeStepDrone();

/* ───────────── hero: an illustrative thermal search (not flight data) ───────────── */
(() => {
  const cv = $("#hero-sim");
  if (!cv) return;
  const ctx = cv.getContext("2d"), terr = document.createElement("canvas"), cov = document.createElement("canvas");
  const MAP_M = 400;                                   // the map is drawn as 400 m wide
  let W = 0, H = 0, dpr = 1, pts = [], lens = [], total = 0, s = 0, mode = "TAKEOFF", victims = [], home = [0, 0];
  let pos = [0, 0], prev = null, hdg = -Math.PI / 2, bat = 100, tMode = 0, found = 0, visible = true, last = 0, flash = 0, hudT = 0;
  const R = () => Math.random();

  function field() {
    const k = Array.from({ length: 7 }, () => [R() * 6.28, 0.6 + R() * 2.2, 0.6 + R() * 2.2, R() * 6.28, 0.4 + R() * 0.8]);
    return (x, y) => k.reduce((a, [p, fx, fy, q, w]) => a + w * Math.sin(x * fx * 6.28 + p) * Math.cos(y * fy * 6.28 + q), 0);
  }
  function drawTerrain() {
    terr.width = W * dpr; terr.height = H * dpr;
    const c = terr.getContext("2d");
    c.setTransform(dpr, 0, 0, dpr, 0, 0);
    const g = c.createRadialGradient(W * 0.65, H * 0.35, 10, W * 0.55, H * 0.5, Math.max(W, H));
    g.addColorStop(0, "#0e2e1d"); g.addColorStop(1, "#05120b");
    c.fillStyle = g; c.fillRect(0, 0, W, H);
    const f = field(), N = 6, cols = Math.ceil(W / N) + 1, rows = Math.ceil(H / N) + 1, v = new Float32Array(cols * rows);
    for (let j = 0; j < rows; j++) for (let i = 0; i < cols; i++) v[j * cols + i] = f((i * N) / W, (j * N) / W);
    for (let j = 0; j < rows; j += 3) for (let i = 0; i < cols; i += 3) {      // canopy: darker where the field is high
      const z = v[j * cols + i];
      if (z > 0.9 && R() < 0.55) { c.fillStyle = "rgba(0,0,0,.28)"; c.beginPath(); c.arc(i * N + R() * 6, j * N + R() * 6, 2 + R() * 3.5, 0, 6.28); c.fill(); }
    }
    let li = 0;
    for (let l = -3; l <= 3; l += 0.32, li++) {
      c.strokeStyle = li % 4 === 0 ? "rgba(140,199,165,.26)" : "rgba(140,199,165,.11)";
      c.lineWidth = li % 4 === 0 ? 1.2 : 1;
      c.beginPath();
      for (let j = 0; j < rows - 1; j++) for (let i = 0; i < cols - 1; i++) {
        const a = v[j * cols + i], b = v[j * cols + i + 1], cc = v[(j + 1) * cols + i + 1], d = v[(j + 1) * cols + i];
        const idx = (a > l) * 8 + (b > l) * 4 + (cc > l) * 2 + (d > l);
        if (idx === 0 || idx === 15) continue;
        const x = i * N, y = j * N;
        const T = [x + N * (l - a) / (b - a), y], Rr = [x + N, y + N * (l - b) / (cc - b)], B = [x + N * (l - d) / (cc - d), y + N], Lf = [x, y + N * (l - a) / (d - a)];
        const segs = { 1: [[Lf, B]], 2: [[B, Rr]], 3: [[Lf, Rr]], 4: [[T, Rr]], 5: [[T, Rr], [Lf, B]], 6: [[T, B]], 7: [[T, Lf]], 8: [[T, Lf]], 9: [[T, B]], 10: [[T, Lf], [Rr, B]], 11: [[T, Rr]], 12: [[Lf, Rr]], 13: [[Rr, B]], 14: [[Lf, B]] }[idx];
        for (const [p, q] of segs) { c.moveTo(p[0], p[1]); c.lineTo(q[0], q[1]); }
      }
      c.stroke();
    }
    c.strokeStyle = "rgba(255,255,255,.035)"; c.lineWidth = 1;
    for (let x = 0; x < W; x += W / 8) { c.beginPath(); c.moveTo(x, 0); c.lineTo(x, H); c.stroke(); }
    for (let y = 0; y < H; y += W / 8) { c.beginPath(); c.moveTo(0, y); c.lineTo(W, y); c.stroke(); }
  }
  const sw = () => W / 8.5, rad = () => sw() * 0.58, speed = () => W * 0.085;
  function plan() {
    const m = W * 0.1, top = H * 0.17, bot = H * 0.8;
    home = [W * 0.05, H * 0.5];
    pts = [home.slice()];
    let up = true;
    for (let x = m; x <= W - m + 1; x += sw()) { pts.push([x, up ? bot : top], [x, up ? top : bot]); up = !up; }
    pts.push(home.slice());
    lens = [0];
    for (let i = 1; i < pts.length; i++) lens.push(lens[i - 1] + Math.hypot(pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1]));
    total = lens[lens.length - 1];
  }
  function at(d) {
    let i = 1;
    while (i < lens.length - 1 && lens[i] < d) i++;
    const k = (d - lens[i - 1]) / (lens[i] - lens[i - 1] || 1), a = pts[i - 1], b = pts[i];
    return [[a[0] + (b[0] - a[0]) * k, a[1] + (b[1] - a[1]) * k], Math.atan2(b[1] - a[1], b[0] - a[0]), i];
  }
  function placeVictims(keep = []) {
    victims = keep.filter((v) => !v.found).map((v) => ({ ...v }));
    let tries = 0;
    while (victims.length < 5 + keep.length && tries++ < 400) {
      const v = { x: W * (0.12 + R() * 0.76), y: H * (0.2 + R() * 0.58), found: false, conf: 0.86 + R() * 0.12 };
      if (victims.every((o) => Math.hypot(o.x - v.x, o.y - v.y) > W * 0.12)) victims.push(v);
    }
  }
  function reset(keep) {
    s = 0; mode = "TAKEOFF"; tMode = 0; bat = 100; found = 0; prev = null;
    const c = cov.getContext("2d"); c.setTransform(1, 0, 0, 1, 0, 0); c.clearRect(0, 0, cov.width, cov.height);
    placeVictims(keep);
    [pos, hdg] = at(0);
  }
  function resize() {
    const w = cv.clientWidth, h = cv.clientHeight;
    if (!w || (w === W && h === H)) return;
    W = w; H = h; dpr = Math.min(2, devicePixelRatio || 1);
    cv.width = W * dpr; cv.height = H * dpr; cov.width = W * dpr; cov.height = H * dpr;
    drawTerrain(); plan(); reset([]);
  }
  function step(dt) {
    tMode += dt;
    if (mode === "TAKEOFF") { if (tMode > 1.2) { mode = "SEARCH"; tMode = 0; } return; }
    if (mode === "LANDED") { if (tMode > 2.6) reset(victims.filter((v) => v.user)); return; }
    s = Math.min(total, s + speed() * dt);
    const [p, h, i] = at(s);
    prev = pos; pos = p;
    const dh = Math.atan2(Math.sin(h - hdg), Math.cos(h - hdg));
    hdg += dh * Math.min(1, dt * 7);
    bat = Math.max(20, 100 - 62 * (s / total));
    if (i === pts.length - 1 && mode === "SEARCH") mode = "RTH";
    const c = cov.getContext("2d");
    c.setTransform(dpr, 0, 0, dpr, 0, 0);
    const lane = i >= 2 && i <= pts.length - 2;
    if (mode === "SEARCH" && lane && prev) { c.strokeStyle = "#2a8a57"; c.lineWidth = rad() * 2; c.lineCap = "round"; c.beginPath(); c.moveTo(prev[0], prev[1]); c.lineTo(pos[0], pos[1]); c.stroke(); }
    if (mode === "SEARCH" && lane) for (const v of victims) if (!v.found && Math.hypot(v.x - pos[0], v.y - pos[1]) < rad()) { v.found = true; v.t = performance.now(); found++; flash = 1.3; }
    if (s >= total) { mode = "LANDED"; tMode = 0; }
  }
  function drone(x, y, a, size, alt) {
    ctx.save();
    ctx.translate(x + alt * 0.5, y + alt);                                 // shadow on the ground
    ctx.fillStyle = "rgba(0,0,0,.35)"; ctx.beginPath(); ctx.ellipse(0, 0, size * 0.9, size * 0.75, 0, 0, 6.28); ctx.fill();
    ctx.restore();
    ctx.save();
    ctx.translate(x, y); ctx.rotate(a + Math.PI / 2);
    const r = size * 0.58, t = performance.now() / 40;
    ctx.strokeStyle = "#e9f5ee"; ctx.lineWidth = size * 0.13; ctx.lineCap = "round";
    ctx.beginPath(); ctx.moveTo(-r, -r); ctx.lineTo(r, r); ctx.moveTo(r, -r); ctx.lineTo(-r, r); ctx.stroke();
    for (const [sx, sy, dir] of [[-1, -1, 1], [1, -1, -1], [-1, 1, -1], [1, 1, 1]]) {
      ctx.fillStyle = "rgba(233,245,238,.16)"; ctx.beginPath(); ctx.arc(sx * r, sy * r, size * 0.42, 0, 6.28); ctx.fill();
      ctx.save(); ctx.translate(sx * r, sy * r); ctx.rotate(dir * t);
      ctx.strokeStyle = "rgba(233,245,238,.85)"; ctx.lineWidth = size * 0.07;
      ctx.beginPath(); ctx.moveTo(-size * 0.36, 0); ctx.lineTo(size * 0.36, 0); ctx.stroke(); ctx.restore();
    }
    ctx.fillStyle = "#0a0d0b"; ctx.strokeStyle = "#e9f5ee"; ctx.lineWidth = 1.5;
    ctx.beginPath(); ctx.roundRect(-size * 0.28, -size * 0.36, size * 0.56, size * 0.72, size * 0.16); ctx.fill(); ctx.stroke();
    ctx.fillStyle = Math.floor(performance.now() / 500) % 2 ? "#5fd38f" : "#1d7346";
    ctx.beginPath(); ctx.arc(0, -size * 0.2, size * 0.09, 0, 6.28); ctx.fill();
    ctx.restore();
  }
  function render() {
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.drawImage(terr, 0, 0, W, H);
    ctx.globalAlpha = 0.2; ctx.drawImage(cov, 0, 0, W, H); ctx.globalAlpha = 1;
    // flight plan: flown solid, remaining dashed
    ctx.lineWidth = 1.4; ctx.strokeStyle = "rgba(233,245,238,.28)"; ctx.setLineDash([4, 6]);
    ctx.beginPath(); ctx.moveTo(pos[0], pos[1]);
    const [, , iNow] = at(s);
    for (let i = iNow; i < pts.length; i++) ctx.lineTo(pts[i][0], pts[i][1]);
    ctx.stroke(); ctx.setLineDash([]);
    ctx.strokeStyle = "rgba(95,211,143,.75)"; ctx.beginPath(); ctx.moveTo(pts[0][0], pts[0][1]);
    for (let i = 1; i < iNow; i++) ctx.lineTo(pts[i][0], pts[i][1]);
    ctx.lineTo(pos[0], pos[1]); ctx.stroke();
    // home pad
    ctx.strokeStyle = "#8cc7a5"; ctx.lineWidth = 1.5; ctx.beginPath(); ctx.arc(home[0], home[1], 12, 0, 6.28); ctx.stroke();
    ctx.fillStyle = "#8cc7a5"; ctx.font = "700 11px ui-monospace, Consolas, monospace"; ctx.textAlign = "center"; ctx.textBaseline = "middle"; ctx.fillText("H", home[0], home[1] + 0.5);
    // people
    const now = performance.now();
    for (const v of victims) {
      if (v.found) {
        const g = ctx.createRadialGradient(v.x, v.y, 0, v.x, v.y, 16);
        g.addColorStop(0, "rgba(255,255,255,.95)"); g.addColorStop(0.35, "rgba(186,240,207,.55)"); g.addColorStop(1, "rgba(95,211,143,0)");
        ctx.fillStyle = g; ctx.beginPath(); ctx.arc(v.x, v.y, 16, 0, 6.28); ctx.fill();
        const k = ((now - v.t) / 1400) % 1;
        ctx.strokeStyle = `rgba(95,211,143,${0.8 * (1 - k)})`; ctx.lineWidth = 1.5; ctx.beginPath(); ctx.arc(v.x, v.y, 8 + 20 * k, 0, 6.28); ctx.stroke();
        const label = `PERSON ${v.conf.toFixed(2)}`;
        ctx.font = "600 10.5px ui-monospace, Consolas, monospace"; ctx.textAlign = "left";
        const tw = ctx.measureText(label).width, lx = Math.min(v.x + 14, W - tw - 16), ly = v.y - 22;
        ctx.fillStyle = "rgba(4,14,9,.85)"; ctx.fillRect(lx - 5, ly - 9, tw + 10, 17);
        ctx.fillStyle = "#e9f5ee"; ctx.fillText(label, lx, ly);
        ctx.strokeStyle = "rgba(233,245,238,.5)"; ctx.lineWidth = 1; ctx.beginPath(); ctx.moveTo(v.x + 6, v.y - 6); ctx.lineTo(lx - 5, ly + 8); ctx.stroke();
      } else if (v.user) {
        ctx.strokeStyle = "rgba(233,245,238,.55)"; ctx.setLineDash([2, 3]); ctx.lineWidth = 1.2;
        ctx.beginPath(); ctx.arc(v.x, v.y, 9, 0, 6.28); ctx.stroke(); ctx.setLineDash([]);
        ctx.fillStyle = "rgba(233,245,238,.7)"; ctx.font = "700 10px ui-monospace, monospace"; ctx.textAlign = "center"; ctx.fillText("?", v.x, v.y + 0.5);
      }
    }
    // sensor footprint + scan line
    if (mode === "SEARCH") {
      ctx.save(); ctx.translate(pos[0], pos[1]); ctx.rotate(hdg);
      const r = rad();
      ctx.strokeStyle = "rgba(233,245,238,.35)"; ctx.setLineDash([3, 4]); ctx.lineWidth = 1; ctx.strokeRect(-r * 0.75, -r, r * 1.5, r * 2); ctx.setLineDash([]);
      const sy = -r + ((now / 600) % 1) * 2 * r;
      ctx.strokeStyle = "rgba(95,211,143,.55)"; ctx.beginPath(); ctx.moveTo(sy, -r); ctx.lineTo(sy, r); ctx.stroke();
      ctx.restore();
    }
    const alt = mode === "TAKEOFF" ? 3 + 9 * Math.min(1, tMode / 1.2) : mode === "LANDED" ? 3 : 12;
    drone(pos[0], pos[1], hdg, Math.max(16, W * 0.042), alt);
  }
  function hud() {
    const label = flash > 0 ? "CONFIRMED" : { TAKEOFF: "TAKEOFF", SEARCH: "SEARCH · LAWNMOWER", RTH: "RETURN HOME", LANDED: "LANDED" }[mode];
    $("#hud-mode").textContent = label;
    $("#hud-cov").textContent = `COV ${Math.round(100 * Math.min(1, s / (total * 0.93)))} %`;
    $("#hud-spd").textContent = mode === "SEARCH" || mode === "RTH" ? (4.8 + 0.25 * Math.sin(performance.now() / 700)).toFixed(1) : "0.0";
    $("#hud-bat").textContent = Math.round(bat);
    $("#hud-found").textContent = `${found} / ${victims.length}`;
  }
  function loop(now) {
    const dt = Math.min(0.05, (now - last) / 1000 || 0);
    last = now;
    if (visible) {
      resize(); step(dt); render();
      flash = Math.max(0, flash - dt);
      if ((hudT += dt) > 0.12) { hudT = 0; hud(); }
    }
    requestAnimationFrame(loop);
  }
  new IntersectionObserver((e) => { visible = e[0].isIntersecting; }).observe(cv);
  cv.addEventListener("click", (e) => {
    const b = cv.getBoundingClientRect(), x = e.clientX - b.left, y = e.clientY - b.top;
    if (victims.filter((v) => v.user && !v.found).length >= 6) return;
    victims.push({ x, y, found: false, user: true, conf: 0.86 + R() * 0.12 });
    if (REDUCED) render();
  });
  const xy = $("#hud-xy");
  cv.addEventListener("mousemove", (e) => {
    const b = cv.getBoundingClientRect(), x = e.clientX - b.left, y = e.clientY - b.top;
    xy.style.display = "block"; xy.style.transform = `translate(${Math.min(x + 12, b.width - 110)}px, ${y + 12}px)`;
    xy.textContent = `x ${(x / b.width * MAP_M).toFixed(0)} m · y ${((b.height - y) / b.width * MAP_M).toFixed(0)} m`;
  });
  cv.addEventListener("mouseleave", () => { xy.style.display = "none"; });
  if (REDUCED) {                                   // one still frame, part-way through the search
    resize(); mode = "SEARCH";
    for (let i = 0; i < 2000 && s < total * 0.55; i++) step(0.05);
    render(); hud();
    new ResizeObserver(() => { W = 0; resize(); mode = "SEARCH"; for (let i = 0; i < 2000 && s < total * 0.55; i++) step(0.05); render(); hud(); }).observe(cv);
  } else requestAnimationFrame(loop);
})();
