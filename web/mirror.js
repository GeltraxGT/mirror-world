"use strict";
/* Mirror World — in-browser simulation of the digital twin protocol.
   Mirrors the core rules in CONTRACT.md: same state variables and ranges
   (level litres 0..1000, temp degC 5..95, pressure kPa 80..220), controls
   pump/heater/valve in 0..1, noisy observations (0.4% multiplicative),
   complementary-filter twin sync (0.65 predicted + 0.35 observed),
   z-score residuals, smoothed divergence score, hysteresis alarm
   (on above 3.0 for 5 ticks, off below 1.5 for 5 ticks), seeded faults
   (leak, pump_degraded, heater_stuck, sensor_drift), and a what-if gate
   that never mutates the twin. The "real" plant is simulated too. */

var PUMP_MAX_LPS = 14.0;
var VALVE_MAX_LPS = 14.0;
var AMBIENT_C = 20.0;
var NOISE = 0.004;
var ALARM_THRESHOLD = 3.0;
var ALARM_WINDOW = 5;
var DT = 1.0;               // simulated seconds per tick
var TICK_MS = 200;          // wall-clock ms per tick while playing
var SAFE = { levelMin: 100, levelMax: 950, tempMax: 85, pressureMax: 200 };

function clamp(x, lo, hi) { return Math.min(hi, Math.max(lo, x)); }

/* Deterministic seeded RNG (mulberry32) + gaussian via Box-Muller. */
function makeRng(seed) {
  var a = seed >>> 0, spare = null;
  function next() {
    a = (a + 0x6d2b79f5) >>> 0;
    var t = a;
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  }
  function gauss() {
    if (spare !== null) { var s = spare; spare = null; return s; }
    var u = 0, v = 0;
    while (u === 0) u = next();
    v = next();
    var r = Math.sqrt(-2 * Math.log(u)), th = 2 * Math.PI * v;
    spare = r * Math.sin(th);
    return r * Math.cos(th);
  }
  return { next: next, gauss: gauss };
}

/* Nominal dynamics, shared by plant and twin model. `faults` is empty for
   the twin; for the plant it carries the injected fault effects. */
function dynamics(state, controls, dt, faults) {
  var pumpEff = controls.pump, heaterEff = controls.heater, leak = 0;
  if (faults) {
    if (faults.pump_degraded) pumpEff *= (1 - faults.pump_degraded);
    if (faults.heater_stuck !== null && faults.heater_stuck !== undefined) {
      heaterEff = faults.heater_stuck;
    }
    if (faults.leak) leak = faults.leak;
  }
  var pumpFlow = pumpEff * PUMP_MAX_LPS;
  var valveFlow = controls.valve * VALVE_MAX_LPS;
  var level = clamp(state.level + (pumpFlow - valveFlow - leak) * dt, 0, 1000);
  var equilibrium = AMBIENT_C + heaterEff * 90;
  var temp = state.temp + (equilibrium - state.temp) * 0.02 * dt
    - (pumpFlow / 1000) * (state.temp - 18) * dt;
  temp = clamp(temp, 5, 95);
  var pressureTarget = 90 + level * 0.08 + (temp - 20) * 0.9;
  var pressure = clamp(state.pressure + (pressureTarget - state.pressure) * 0.1 * dt, 80, 220);
  return { level: level, temp: temp, pressure: pressure };
}

/* Simple proportional controller, shared by all scenarios. It sees only the
   noisy observation, like a real plant controller would. */
function controller(observed) {
  return {
    pump: clamp(0.45 + (550 - observed.level) / 400, 0, 1),
    heater: clamp(0.47 + (55 - observed.temp) / 40, 0, 1),
    valve: 0.45
  };
}

var FAULT_DEFS = {
  leak:          { label: "leak of 4 litres per second", magnitude: 4.0 },
  pump_degraded: { label: "pump degraded by 75%", magnitude: 0.75 },
  heater_stuck:  { label: "heater stuck fully on", magnitude: 1.0 },
  sensor_drift:  { label: "level sensor drifting up 3 litres per second", magnitude: 3.0 }
};

function freshSim() {
  return {
    t: 0,
    rng: makeRng(42),
    real: { level: 550, temp: 55, pressure: 165 },
    twin: null,               // initialised from first observation
    controls: { pump: 0.45, heater: 0.47, valve: 0.45 },
    faults: {},               // kind -> magnitude (ground truth; twin never reads)
    driftOffset: 0,           // accumulated sensor_drift offset, litres
    score: 0,
    residuals: { level: 0, temp: 0, pressure: 0 },
    alarm: false,
    aboveTicks: 0,
    belowTicks: 0,
    history: []               // {t, realLevel, twinLevel}
  };
}

var sim = freshSim();
var playing = true;

function observe() {
  var obs = {};
  ["level", "temp", "pressure"].forEach(function (k) {
    obs[k] = sim.real[k] * (1 + sim.rng.gauss() * NOISE);
  });
  obs.level += sim.driftOffset;   // sensor_drift: true state unaffected
  obs.t = sim.t;
  return obs;
}

function faultEffects() {
  var f = {};
  if (sim.faults.leak) f.leak = sim.faults.leak;
  if (sim.faults.pump_degraded) f.pump_degraded = sim.faults.pump_degraded;
  if (sim.faults.heater_stuck !== undefined) f.heater_stuck = sim.faults.heater_stuck;
  return f;
}

function step() {
  var obsBefore = observe();
  sim.controls = controller(obsBefore);

  // Advance the real (simulated) plant, with small process noise.
  sim.real = dynamics(sim.real, sim.controls, DT, faultEffects());
  sim.real.level = clamp(sim.real.level + sim.rng.gauss() * 0.15, 0, 1000);
  sim.real.temp = clamp(sim.real.temp + sim.rng.gauss() * 0.02, 5, 95);
  sim.real.pressure = clamp(sim.real.pressure + sim.rng.gauss() * 0.05, 80, 220);
  if (sim.faults.sensor_drift) sim.driftOffset += sim.faults.sensor_drift * DT;
  sim.t += DT;

  // Twin sync: predict with the nominal model, compare with observation.
  var obs = observe();
  if (sim.twin === null) {
    sim.twin = { level: obs.level, temp: obs.temp, pressure: obs.pressure };
    sim.score = 0;
    sim.residuals = { level: 0, temp: 0, pressure: 0 };
  } else {
    var predicted = dynamics(sim.twin, sim.controls, DT, null);
    var maxZ = 0;
    ["level", "temp", "pressure"].forEach(function (k) {
      var sigma = Math.max(Math.abs(predicted[k]) * NOISE, 1e-9);
      var z = (obs[k] - predicted[k]) / sigma;
      sim.residuals[k] = z;
      if (Math.abs(z) > maxZ) maxZ = Math.abs(z);
    });
    sim.score = 0.6 * sim.score + 0.4 * maxZ;
    sim.twin = {
      level: clamp(0.65 * predicted.level + 0.35 * obs.level, 0, 1000),
      temp: clamp(0.65 * predicted.temp + 0.35 * obs.temp, 5, 95),
      pressure: clamp(0.65 * predicted.pressure + 0.35 * obs.pressure, 80, 220)
    };
    // Hysteresis alarm.
    if (!sim.alarm) {
      sim.aboveTicks = sim.score > ALARM_THRESHOLD ? sim.aboveTicks + 1 : 0;
      if (sim.aboveTicks >= ALARM_WINDOW) { sim.alarm = true; sim.belowTicks = 0; }
    } else {
      sim.belowTicks = sim.score < ALARM_THRESHOLD / 2 ? sim.belowTicks + 1 : 0;
      if (sim.belowTicks >= ALARM_WINDOW) { sim.alarm = false; sim.aboveTicks = 0; }
    }
  }
  sim.history.push({ t: sim.t, real: sim.real.level, twin: sim.twin.level });
  if (sim.history.length > 600) sim.history.shift();
  render();
}

/* What-if: simulate a control sequence on a copy of the twin.
   Never mutates twin or plant state — this is the before-touching-real gate. */
function whatIf(controls, seconds) {
  var state = { level: sim.twin.level, temp: sim.twin.temp, pressure: sim.twin.pressure };
  var minLevel = state.level, maxLevel = state.level;
  var maxTemp = state.temp, maxPressure = state.pressure;
  var violations = [];
  function check(s, at) {
    if (s.level < SAFE.levelMin) violations.push("level falls to " + s.level.toFixed(1) + " L (below safe minimum 100 L) at +" + at + " s");
    if (s.level > SAFE.levelMax) violations.push("level rises to " + s.level.toFixed(1) + " L (above safe maximum 950 L) at +" + at + " s");
    if (s.temp > SAFE.tempMax) violations.push("temperature reaches " + s.temp.toFixed(1) + " °C (above safe maximum 85 °C) at +" + at + " s");
    if (s.pressure > SAFE.pressureMax) violations.push("pressure reaches " + s.pressure.toFixed(1) + " kPa (above safe maximum 200 kPa) at +" + at + " s");
  }
  var seen = {};
  for (var i = 1; i <= seconds; i++) {
    state = dynamics(state, controls, 1.0, null);
    minLevel = Math.min(minLevel, state.level);
    maxLevel = Math.max(maxLevel, state.level);
    maxTemp = Math.max(maxTemp, state.temp);
    maxPressure = Math.max(maxPressure, state.pressure);
    var before = violations.length;
    check(state, i);
    // Keep only the first occurrence of each violation kind.
    violations = violations.filter(function (v, idx) {
      var kind = v.split(" ")[0] + v.split(" ")[1];
      if (idx < before) return true;
      if (seen[kind]) return false;
      seen[kind] = true;
      return true;
    });
  }
  return {
    end: state, minLevel: minLevel, maxLevel: maxLevel,
    maxTemp: maxTemp, maxPressure: maxPressure, violations: violations
  };
}

function injectFault(kind) {
  sim.faults[kind] = FAULT_DEFS[kind].magnitude;
  render();
}
function heal() {
  sim.faults = {};
  sim.driftOffset = 0;   // sensor recalibrated
  render();
}

/* ---------- rendering (status in words, not colour alone) ---------- */
function el(id) { return document.getElementById(id); }
function levelWord(v) {
  if (v < SAFE.levelMin) return "— below the safe minimum of 100 litres.";
  if (v > SAFE.levelMax) return "— above the safe maximum of 950 litres.";
  return "— within the safe range (100 to 950 litres).";
}
function tempWord(v) {
  return v > SAFE.tempMax ? "— above the safe maximum of 85 °C."
    : "— within the safe range (up to 85 °C).";
}
function pressureWord(v) {
  return v > SAFE.pressureMax ? "— above the safe maximum of 200 kPa."
    : "— within the safe range (up to 200 kPa).";
}
function setTank(prefix, state) {
  el(prefix + "-level").textContent = state.level.toFixed(0) + " litres";
  el(prefix + "-level-word").textContent = levelWord(state.level);
  el(prefix + "-temp").textContent = state.temp.toFixed(1) + " °C";
  el(prefix + "-temp-word").textContent = tempWord(state.temp);
  el(prefix + "-pressure").textContent = state.pressure.toFixed(0) + " kPa";
  el(prefix + "-pressure-word").textContent = pressureWord(state.pressure);
  var h = clamp(state.level / 1000, 0, 1) * 196;
  var liquid = el(prefix + "-liquid");
  liquid.setAttribute("y", String(216 - h));
  liquid.setAttribute("height", String(h));
}

function render() {
  if (!sim.twin) return;
  setTank("real", sim.real);
  setTank("twin", sim.twin);
  el("score").textContent = sim.score.toFixed(2);
  el("clock").textContent = "t = " + sim.t + " s";
  el("run-state").textContent = playing ? "running" : "paused";
  el("residuals").textContent = "Residual z-scores — level "
    + sim.residuals.level.toFixed(1) + ", temperature "
    + sim.residuals.temp.toFixed(1) + ", pressure "
    + sim.residuals.pressure.toFixed(1) + ".";
  el("controls-line").textContent = "Controls — pump "
    + Math.round(sim.controls.pump * 100) + "%, heater "
    + Math.round(sim.controls.heater * 100) + "%, valve "
    + Math.round(sim.controls.valve * 100) + "% open.";

  var kinds = Object.keys(sim.faults);
  el("fault-line").textContent = kinds.length
    ? "Active faults (ground truth, hidden from the twin): "
      + kinds.map(function (k) { return FAULT_DEFS[k].label; }).join("; ") + "."
    : "Active faults: none. The plant matches the twin’s model.";
  ["leak", "pump_degraded", "heater_stuck", "sensor_drift"].forEach(function (k) {
    var btn = document.querySelector('[data-fault="' + k + '"]');
    if (btn) btn.setAttribute("aria-pressed", sim.faults[k] !== undefined ? "true" : "false");
  });

  var banner = el("alarm-banner");
  if (sim.alarm) {
    banner.className = "banner alarm";
    el("alarm-title").textContent = "ALARM: the twin has diverged from the real tank.";
    el("alarm-detail").textContent = "Divergence score " + sim.score.toFixed(2)
      + " stayed above the threshold of 3.0 for 5 consecutive ticks. "
      + "Reality is departing from the model — a fault such as a leak, "
      + "degraded pump, stuck heater or drifting sensor is likely. "
      + "The alarm clears only after the score stays below 1.5 for 5 ticks.";
    el("twin-note").textContent = "Twin estimate is diverging from the plant — see the alarm above.";
  } else if (sim.score > ALARM_THRESHOLD) {
    banner.className = "banner alarm";
    el("alarm-title").textContent = "Warning: divergence is rising.";
    el("alarm-detail").textContent = "Score " + sim.score.toFixed(2)
      + " is above 3.0 but has not yet stayed there for 5 consecutive ticks, "
      + "so the alarm has not latched.";
    el("twin-note").textContent = "Twin estimate is starting to depart from the plant.";
  } else {
    banner.className = "banner ok";
    el("alarm-title").textContent = "Status: in sync.";
    el("alarm-detail").textContent = "Divergence score " + sim.score.toFixed(2)
      + " is below the alarm threshold of 3.0; the twin is tracking the plant.";
    el("twin-note").textContent = "Twin estimate is tracking the plant.";
  }
  drawHistory();
}

function drawHistory() {
  var canvas = el("history");
  if (!canvas || !canvas.getContext) return;
  var ctx = canvas.getContext("2d");
  var W = canvas.width, H = canvas.height, pad = 28;
  ctx.clearRect(0, 0, W, H);
  ctx.strokeStyle = "#c9c2b4"; ctx.lineWidth = 1;
  [100, 550, 950].forEach(function (v) {
    var y = H - pad - (v / 1000) * (H - 2 * pad);
    ctx.beginPath(); ctx.moveTo(pad, y); ctx.lineTo(W - 8, y); ctx.stroke();
    ctx.fillStyle = "#1c2430"; ctx.font = "11px sans-serif";
    ctx.fillText(String(v) + " L", 0, y + 3);
  });
  var hist = sim.history;
  if (hist.length < 2) return;
  function plot(key, style, dashed) {
    ctx.strokeStyle = style; ctx.lineWidth = 2;
    ctx.setLineDash(dashed ? [6, 4] : []);
    ctx.beginPath();
    hist.forEach(function (p, i) {
      var x = pad + (i / Math.max(119, hist.length - 1)) * (W - pad - 8);
      var y = H - pad - clamp(p[key] / 1000, 0, 1) * (H - 2 * pad);
      if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
    });
    ctx.stroke(); ctx.setLineDash([]);
  }
  plot("real", "#2e7f8f", false);
  plot("twin", "#c98a2d", true);
}

function runWhatIf(kind) {
  var controls = kind === "risky"
    ? { pump: sim.controls.pump, heater: 1, valve: 0 }
    : { pump: 0.45, heater: 0.47, valve: 0.45 };
  var r = whatIf(controls, 300);
  var box = el("whatif-result");
  var summary = "Predicted over 300 s on the twin copy: level between "
    + r.minLevel.toFixed(0) + " and " + r.maxLevel.toFixed(0)
    + " litres, temperature up to " + r.maxTemp.toFixed(1)
    + " °C, pressure up to " + r.maxPressure.toFixed(0)
    + " kPa; ending at " + r.end.level.toFixed(0) + " litres, "
    + r.end.temp.toFixed(1) + " °C, " + r.end.pressure.toFixed(0) + " kPa.";
  if (r.violations.length) {
    box.innerHTML = "";
    var div = document.createElement("div");
    div.className = "violations";
    var head = document.createElement("p");
    head.innerHTML = "<strong>What-if result: DO NOT APPLY.</strong> "
      + "Predicted safe-bound violations, found before touching the real tank:";
    var ul = document.createElement("ul");
    r.violations.forEach(function (v) {
      var li = document.createElement("li"); li.textContent = v; ul.appendChild(li);
    });
    var p = document.createElement("p"); p.textContent = summary
      + " Nothing was applied to the real tank.";
    div.appendChild(head); div.appendChild(ul); div.appendChild(p);
    box.appendChild(div);
  } else {
    box.innerHTML = "";
    var ok = document.createElement("div");
    ok.className = "clean";
    var p2 = document.createElement("p");
    p2.innerHTML = "<strong>What-if result: no violations predicted.</strong> ";
    p2.appendChild(document.createTextNode(summary
      + " Nothing was applied to the real tank; this only clears the gate."));
    ok.appendChild(p2);
    box.appendChild(ok);
  }
  return r;
}

/* ---------- wiring ---------- */
var timer = null;
function setPlaying(next) {
  playing = next;
  el("btn-play").textContent = playing ? "Pause" : "Play";
  if (playing && !timer) timer = setInterval(step, TICK_MS);
  if (!playing && timer) { clearInterval(timer); timer = null; }
  render();
}
function reset() {
  sim = freshSim();
  step();           // initial sync from first observation
  render();
}

function init() {
  el("btn-play").addEventListener("click", function () { setPlaying(!playing); });
  el("btn-step").addEventListener("click", function () { setPlaying(false); step(); });
  el("btn-reset").addEventListener("click", reset);
  ["leak", "pump_degraded", "heater_stuck", "sensor_drift"].forEach(function (k) {
    document.querySelector('[data-fault="' + k + '"]')
      .addEventListener("click", function () { injectFault(k); });
  });
  el("fault-heal").addEventListener("click", heal);
  el("whatif-risky").addEventListener("click", function () { runWhatIf("risky"); });
  el("whatif-safe").addEventListener("click", function () { runWhatIf("safe"); });

  document.addEventListener("keydown", function (ev) {
    if (ev.metaKey || ev.ctrlKey || ev.altKey) return;
    var tag = (ev.target && ev.target.tagName) || "";
    if (tag === "INPUT" || tag === "TEXTAREA" || tag === "SELECT") return;
    var key = ev.key.toLowerCase();
    if (key === "p") setPlaying(!playing);
    else if (key === "s") { setPlaying(false); step(); }
    else if (key === "r") reset();
    else if (key === "1") injectFault("leak");
    else if (key === "2") injectFault("pump_degraded");
    else if (key === "3") injectFault("heater_stuck");
    else if (key === "4") injectFault("sensor_drift");
    else if (key === "5") heal();
  });

  var reduced = window.matchMedia
    && window.matchMedia("(prefers-reduced-motion: reduce)").matches;
  step();  // first sync so readouts are real before revealing the app
  el("loading").hidden = true;
  el("app").hidden = false;
  if (reduced) {
    el("motion-note").textContent =
      "Reduced motion is preferred in your system settings, so the simulation "
      + "starts paused. Press Play or Step when you are ready.";
    setPlaying(false);
  } else {
    setPlaying(true);
  }
  render();
}

/* Hooks for automated verification of the demo. */
window.__mirror = {
  step: step,
  injectFault: injectFault,
  heal: heal,
  runWhatIf: runWhatIf,
  reset: reset,
  setPlaying: setPlaying,
  state: function () {
    return {
      t: sim.t, real: sim.real, twin: sim.twin, score: sim.score,
      alarm: sim.alarm, residuals: sim.residuals,
      faults: Object.keys(sim.faults), playing: playing
    };
  }
};

if (document.readyState === "loading") {
  document.addEventListener("DOMContentLoaded", init);
} else {
  init();
}
