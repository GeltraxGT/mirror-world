"""Benchmark harness for the Mirror World digital twin (Slice B).

Runs the physical system (Slice A: ``mirrorworld.physical``) against the
digital twin (Slice A: ``mirrorworld.twin``) under five scenarios --
``nominal``, ``leak``, ``pump_degraded``, ``heater_stuck`` and
``sensor_drift`` -- with any fault starting at t=600 s, and reports
prediction accuracy, alarm behaviour, twin drift and what-if gate results.

This module codes against the CONTRACT.md interface only.  If the core
modules are not present yet (parallel slices), importing this module still
succeeds, ``CORE_AVAILABLE`` is False, and ``run_benchmark`` raises
``CoreMissingError`` -- callers (the CLI) turn that into exit code 2.
Benchmark numbers are never fabricated: ``bench/results.json`` is only ever
written from a real run against the real core.

Controller (shared by every scenario, deterministic)
----------------------------------------------------
A proportional controller that sees only the noisy observation -- exactly
what a real controller would see, so a drifting sensor fools the controller
as well as the twin:

* level error ``e = (500 - level_obs) / 500`` (target 500 L, mid-tank);
  ``pump = clamp(0.5 + e)``, ``valve = clamp(0.5 - e)``.  Pump and valve
  are driven in opposition, so the loop is stabilising whatever the nominal
  flow constants are, and it fights a leak / degraded pump by opening the
  pump further -- which is also what makes those faults visible as
  residuals.
* ``heater = clamp(0.5 + (55 - temp_obs) / 20)`` (target 55 degC).

All controls are clamped to 0..1.  The same controller, seeds and noise
streams are used in every scenario; the fault is the only difference.
"""

from __future__ import annotations

import math
import random

try:  # Slice A core; may not be merged yet when this slice is reviewed.
    from mirrorworld.physical import Fault, PhysicalSystem
    from mirrorworld.twin import DigitalTwin

    CORE_AVAILABLE = True
    _CORE_IMPORT_ERROR = None
except Exception as exc:  # ImportError, or a half-merged core
    Fault = PhysicalSystem = DigitalTwin = None  # type: ignore[assignment]
    CORE_AVAILABLE = False
    _CORE_IMPORT_ERROR = exc


class CoreMissingError(RuntimeError):
    """Raised when the Slice A core (physical.py / twin.py) is unavailable."""


VARIABLES = ("level", "temp", "pressure")

FAULT_START_S = 600.0
PREDICTION_HORIZON_S = 60.0
PREDICTION_SAMPLE_EVERY_S = 60.0
WHAT_IF_AT_S = 300.0  # pre-fault, synced twin: comparable across scenarios
WHAT_IF_STEPS = 300

# Fault magnitudes (see CONTRACT.md for units/semantics).  Chosen to be
# unambiguous faults, not borderline ones: a 2.5 L/s leak, a pump at 20% of
# commanded flow, a heater pinned fully on, and a level sensor drifting
# 0.05 L/s (180 L/hour -- large over the run, slow per tick; see SPEC.md on
# why slow drift is the hard case for a residual alarm).
SCENARIOS = {
    "nominal": None,
    "leak": ("leak", 2.5),
    "pump_degraded": ("pump_degraded", 0.8),
    "heater_stuck": ("heater_stuck", 1.0),
    "sensor_drift": ("sensor_drift", 0.05),
}

CONTROLLER_DESCRIPTION = (
    "Proportional controller on the noisy observation, shared by all "
    "scenarios: e=(500-level_obs)/500; pump=clamp(0.5+e); "
    "valve=clamp(0.5-e); heater=clamp(0.5+(55-temp_obs)/20); "
    "all controls clamped to 0..1."
)


def _clamp01(x: float) -> float:
    return min(1.0, max(0.0, x))


def controller(observation: dict) -> dict:
    """Deterministic proportional controller; see module docstring."""
    level_error = (500.0 - float(observation["level"])) / 500.0
    return {
        "pump": _clamp01(0.5 + level_error),
        "heater": _clamp01(0.5 + (55.0 - float(observation["temp"])) / 20.0),
        "valve": _clamp01(0.5 - level_error),
    }


def _rmse(errors: list[float]) -> float | None:
    if not errors:
        return None
    return math.sqrt(sum(e * e for e in errors) / len(errors))


def _what_if_summary(result: dict) -> dict:
    """Keep the gate-relevant fields; drop the full trajectory."""
    return {
        "violations": list(result.get("violations", [])),
        "min_level": result.get("min_level"),
        "max_level": result.get("max_level"),
        "max_temp": result.get("max_temp"),
        "max_pressure": result.get("max_pressure"),
    }


def _run_scenario(name: str, seed: int, duration: float, dt: float) -> tuple[dict, dict]:
    """Run one scenario; return (report, tick-level alarm confusion counts)."""
    fault_spec = SCENARIOS[name]
    faults = ()
    if fault_spec is not None:
        kind, magnitude = fault_spec
        faults = (Fault(kind=kind, start=FAULT_START_S, magnitude=magnitude),)

    plant = PhysicalSystem(seed=seed, faults=faults)
    twin = DigitalTwin()
    # Same observation-noise stream in every scenario: the fault is the
    # only difference between runs.
    obs_rng = random.Random(seed + 1000)

    observation = plant.observe(obs_rng)
    controls = controller(observation)
    twin.sync(observation, controls, dt)  # first sync initialises the twin

    true_by_t: dict[float, dict] = {round(float(plant.t), 6): dict(plant.state)}
    prediction_samples = []  # (t, twin 60 s-ahead prediction, observation)
    drift_totals = {v: 0.0 for v in VARIABLES}
    drift_ticks = 0

    first_alarm_t = None
    alarm_ticks = 0
    false_alarm_ticks_before_fault = 0
    confusion = {"tp": 0, "fp": 0, "fn": 0, "tn": 0}
    what_if_report = None

    steps = int(round(duration / dt))
    for _ in range(steps):
        controls = controller(observation)
        plant.step(dt, controls)
        observation = plant.observe(obs_rng)
        sync = twin.sync(observation, controls, dt)
        t = float(plant.t)
        true_state = dict(plant.state)
        true_by_t[round(t, 6)] = true_state

        for v in VARIABLES:
            drift_totals[v] += abs(float(twin.state[v]) - float(true_state[v]))
        drift_ticks += 1

        alarm = bool(sync["alarm"])
        fault_active = fault_spec is not None and t >= FAULT_START_S
        if alarm:
            alarm_ticks += 1
            if first_alarm_t is None:
                first_alarm_t = t
            if t < FAULT_START_S:
                false_alarm_ticks_before_fault += 1
        if fault_spec is not None:
            if alarm and fault_active:
                confusion["tp"] += 1
            elif alarm:
                confusion["fp"] += 1
            elif fault_active:
                confusion["fn"] += 1
            else:
                confusion["tn"] += 1

        # What-if gate, exercised once per scenario from the synced,
        # pre-fault twin so scenarios are comparable: a dangerous sequence
        # (heater full, valve shut, pump full for 300 s) and a safe one
        # (hold the controller's current controls for 300 s).
        if what_if_report is None and t >= WHAT_IF_AT_S:
            dangerous = [{"pump": 1.0, "heater": 1.0, "valve": 0.0}] * WHAT_IF_STEPS
            safe = [dict(controls)] * WHAT_IF_STEPS
            what_if_report = {
                "at_t": t,
                "dangerous": _what_if_summary(twin.what_if(dangerous, dt=1.0)),
                "safe": _what_if_summary(twin.what_if(safe, dt=1.0)),
            }

        # 60 s-ahead prediction, sampled every 60 s.  The twin rolls its
        # nominal model forward holding current controls; the controller
        # will in fact move them, which is part of the honest error.
        if (
            abs(t % PREDICTION_SAMPLE_EVERY_S) < 1e-9
            and t + PREDICTION_HORIZON_S <= duration + 1e-9
        ):
            trajectory = twin.predict(PREDICTION_HORIZON_S, controls, dt=1.0)
            if trajectory:
                prediction_samples.append((t, trajectory[-1], dict(observation)))

    twin_errors = {v: [] for v in VARIABLES}
    persistence_errors = {v: [] for v in VARIABLES}
    for t, predicted, observed in prediction_samples:
        future = true_by_t.get(round(t + PREDICTION_HORIZON_S, 6))
        if future is None:
            continue
        for v in VARIABLES:
            twin_errors[v].append(float(predicted[v]) - float(future[v]))
            persistence_errors[v].append(float(observed[v]) - float(future[v]))

    detection_delay = None
    if fault_spec is not None and first_alarm_t is not None and first_alarm_t >= FAULT_START_S:
        detection_delay = first_alarm_t - FAULT_START_S

    report = {
        "fault": (
            None
            if fault_spec is None
            else {
                "kind": fault_spec[0],
                "start": FAULT_START_S,
                "magnitude": fault_spec[1],
            }
        ),
        "prediction_rmse": {
            "horizon_s": PREDICTION_HORIZON_S,
            "samples": len(twin_errors["level"]),
            "twin": {v: _rmse(twin_errors[v]) for v in VARIABLES},
            "persistence": {v: _rmse(persistence_errors[v]) for v in VARIABLES},
        },
        "alarm": {
            "first_alarm_t": first_alarm_t,
            "detection_delay_s": detection_delay,
            "alarm_ticks": alarm_ticks,
            "false_alarm_ticks_before_fault": false_alarm_ticks_before_fault,
        },
        "drift": {
            v: (drift_totals[v] / drift_ticks if drift_ticks else None)
            for v in VARIABLES
        },
        "what_if": what_if_report,
    }
    return report, confusion


def run_benchmark(seed: int = 42, duration: float = 1800, dt: float = 1.0) -> dict:
    """Run all five scenarios deterministically; return a JSON-serialisable dict.

    Raises CoreMissingError if the Slice A core is not available -- the
    benchmark is never faked.
    """
    if not CORE_AVAILABLE:
        raise CoreMissingError(
            "mirrorworld core (physical.py / twin.py, Slice A) is not "
            f"available: {_CORE_IMPORT_ERROR!r}"
        )

    scenarios = {}
    totals = {"tp": 0, "fp": 0, "fn": 0, "tn": 0}
    for name in SCENARIOS:
        report, confusion = _run_scenario(name, seed, float(duration), float(dt))
        scenarios[name] = report
        for key in totals:
            totals[key] += confusion[key]

    tp, fp, fn = totals["tp"], totals["fp"], totals["fn"]
    precision = tp / (tp + fp) if (tp + fp) else None
    recall = tp / (tp + fn) if (tp + fn) else None

    return {
        "seed": seed,
        "duration_s": duration,
        "dt_s": dt,
        "fault_start_s": FAULT_START_S,
        "controller": CONTROLLER_DESCRIPTION,
        "scenarios": scenarios,
        "aggregate": {
            "alarm_precision": precision,
            "alarm_recall": recall,
            "tick_counts": totals,
            "note": (
                "Tick-level, fault scenarios only: alarm tick = positive, "
                "fault active (t >= 600) = ground-truth positive. Recall is "
                "dragged down by detection delay and by any fault the "
                "residual alarm cannot see; sensor_drift is scored as a "
                "fault even though the twin cannot distinguish it from a "
                "real leak by level alone (see SPEC.md). Nominal-scenario "
                "false alarms are reported per scenario, not here."
            ),
        },
    }
