# Mirror World — CONTRACT

Binding interface for parallel slices. Python 3.10+ stdlib only. No credentials,
no backdating. GeltraxGT only; never touch Geltrax69.

Owner confirmation (2026-12-12), relayed verbatim:
"I confirm you may go ahead in all ten crazy-slate-4 clones despite the
execution-risk check: write and run code, PRs, merge, benchmarks, deploy Pages"

## Idea
Digital twin protocol: a physical system (simulated: heated process tank with
pump, heater, outlet valve) is mirrored in software. The twin syncs from noisy
sensor observations, predicts ahead, raises divergence alarms when reality
departs from the model (seeded faults: leak, pump degradation, heater stuck,
sensor drift), and runs what-if simulations on the twin before anyone touches
the real system. Honest limit: the "physical" system is itself a simulation;
this proves the protocol shape, not plant performance.

## Package `mirrorworld/`

State variables (all floats):
- `level` — tank level, litres, nominal range 0..1000
- `temp` — temperature, °C, nominal range 5..95
- `pressure` — kPa, derived-ish state, nominal range 80..220

Controls (dict, floats): `pump` 0..1, `heater` 0..1, `valve` 0..1.

### `physical.py` (Slice A)
- `@dataclass Fault(kind: str, start: float, magnitude: float)`
  kind in {"leak", "pump_degraded", "heater_stuck", "sensor_drift"}.
  Active when sim time >= start. Effects:
  - leak: extra outflow `magnitude` L/s (level falls faster than model).
  - pump_degraded: effective pump flow multiplied by `(1 - magnitude)`,
    magnitude in 0..0.9.
  - heater_stuck: heater forced to `magnitude` (0..1) regardless of control.
  - sensor_drift: observed level offset grows `magnitude` L/s after start
    (true state unaffected — twin must alarm on divergence, and SPEC must note
    twin cannot distinguish sensor drift from a real leak by level alone).
- `class PhysicalSystem(seed=42, faults=())`
  - `.state -> dict` true state {level, temp, pressure}; `.t` sim seconds.
  - `.step(dt, controls) -> dict` advances true dynamics one step:
    level += (pump_flow - valve_flow - leak) * dt, clamped 0..1000;
    temp moves toward equilibrium set by heater + inflow mixing, clamped 5..95;
    pressure relaxes toward a level/temp-dependent target, clamped 80..220.
    Deterministic given seed (process noise via seeded rng, small).
    Nominal constants are module-level and shared with the twin's model:
    `PUMP_MAX_LPS`, `VALVE_MAX_LPS`, `AMBIENT_C`, etc. — twin imports them so
    nominal model matches nominal plant exactly; faults are the only mismatch.
  - `.observe(rng, noise=0.004) -> dict` noisy sensor reading of state
    (multiplicative gaussian noise, sensor_drift offset applied to level).
    Observation includes `t`.
  - `.active_faults() -> list[Fault]` faults active at current t (ground truth
    for benchmark scoring only; twin never reads this).

### `twin.py` (Slice A)
- `class DigitalTwin(noise=0.004, alarm_threshold=3.0, alarm_window=5)`
  Nominal model = same dynamics as PhysicalSystem with no faults.
  - `.sync(observation, controls, dt) -> dict` one protocol tick:
    predict state from previous twin state using controls over dt, compare with
    observation, compute per-variable residuals normalised by expected sensor
    noise sigma (z-scores), update twin state (complementary filter:
    `state = 0.65*predicted + 0.35*observed`, clamped to nominal ranges),
    update divergence score (max |z| smoothed), raise/clear alarm with
    hysteresis: alarm ON when smoothed score > alarm_threshold for
    alarm_window consecutive ticks; OFF when below threshold/2 for
    alarm_window ticks. Returns
    `{"t":…, "state":…, "residuals": {level,temp,pressure z}, "score":…,
      "alarm": bool, "alarm_changed": bool}`.
    First sync initialises state from observation, score 0, no alarm.
  - `.predict(horizon_s, controls, dt=1.0) -> list[dict]` roll nominal model
    forward from current twin state; list of {t_offset, level, temp, pressure}.
    Does not mutate twin state.
  - `.what_if(controls_seq, dt=1.0) -> dict` simulate a control sequence
    (list of control dicts, each held dt) on a copy of the twin; returns
    `{"trajectory": [...], "min_level":…, "max_level":…, "max_temp":…,
      "max_pressure":…, "violations": [str, ...]}` where violations name
    breached safe bounds (level<100 or >950, temp>85, pressure>200).
    Never mutates twin state; this is the "before touching real" gate.
  - `.state`, `.alarm` properties.
- Divergence must be honest: with no faults and matched noise, alarms should be
  rare (benchmark reports false-alarm rate); a leak must alarm within a bounded
  number of ticks (benchmark reports detection delay).

### `sim.py` (Slice B)
- `run_benchmark(seed=42, duration=1800, dt=1.0) -> dict` deterministic.
  Scenarios: `nominal` (no fault), `leak`, `pump_degraded`, `heater_stuck`,
  `sensor_drift` — fault starts at t=600 in fault scenarios. Control policy:
  simple deterministic schedule / proportional controller shared by all
  scenarios (document it). Per scenario report:
  - `prediction_rmse`: twin 60 s-ahead prediction vs true future state,
    per variable (sampled every 60 s), plus persistence baseline RMSE
    (future = current observed) for honest comparison.
  - `alarm`: {first_alarm_t (or null), detection_delay_s (or null),
    alarm_ticks, false_alarm_ticks_before_fault}
  - `drift`: mean |twin - true| per variable over the run (twin drift).
  - `what_if`: one scripted what-if (e.g. heater=1, valve=0 for 300 s) from a
    synced twin: violations found; and a safe what-if with none.
  Aggregate alarm precision/recall across fault scenarios at tick level
  (alarm tick = positive; ground truth positive = fault active), reported
  honestly including the sensor_drift ambiguity.
  Returns JSON-serialisable dict; `bench/results.json` committed at integration
  from the real run (never fabricated; if core missing, exit 2).

## CLI `bin/mirror` (Slice B, executable, exit 0/2/1)
`demo` (short twin-vs-real run printing sync/alarm/what-if), `bench`
(writes `bench/results.json`, prints table). Stdlib only.
NOTE: API push may drop exec bit — integration fixes mode to 100755.

## SPEC.md (Slice B)
RFC-style, explicitly not an IETF document: twin sync protocol (observation,
prediction, residual, alarm messages with field tables), divergence semantics
(z-scores, hysteresis), what-if gate, fault taxonomy, security/robustness
(sensor spoofing, twin poisoning via crafted observations, alarm fatigue),
honest limits (simulated plant, matched nominal model is generous, sensor
drift vs leak ambiguity, no real actuator safety case).

## Demo `web/` (Slice C)
Self-contained, zero external resources, honestly labelled in-browser
simulation mirroring core rules (same dynamics constants/formulas in JS):
real tank vs twin tank side by side, level/temp/pressure readouts in words,
divergence score + alarm banner, fault injection buttons (leak / pump /
heater / drift / heal), what-if panel (run heater-full what-if on twin,
show violations before applying), play/pause/step/reset, loading state,
reduced-motion + keyboard support, status in words not colour alone.
Root `index.html` redirects to `web/`.

## Tests `tests/` (each slice adds its own)
unittest, discoverable: `python -m unittest discover -s tests -v`.
Slice A: dynamics bounds, determinism, fault effects, sync/residual/alarm
hysteresis, predict/what-if non-mutation + violations.
Slice B: benchmark structure/determinism, CLI exit codes, SPEC presence.
Slice C: demo files exist, no external resources, simulation label present,
root redirect.

## Workflow
Workers clone https://github.com/GeltraxGT/mirror-world.git to
~/workspace/mirror-world-a (Slice A), -b (Slice B), -c (Slice C).
Branch per slice (`slice-a-core`, `slice-b-spec-bench`, `slice-c-demo`),
commit as GeltraxGT <88043201+GeltraxGT@users.noreply.github.com>,
push branch via `python3 ~/workspace/ci-healer-tools/api_push.py <clone> <branch> mirror-world`,
open PR via GitHub API (custom.github-geltraxgt surrogate: backfill.api),
PR body references its issue. Coordinator merges only after green CI
(Python 3.10 + 3.12). Integration: real benchmark, screenshots/GIF
(headless Chromium), README, Pages 200 verification, fresh-clone tests.
