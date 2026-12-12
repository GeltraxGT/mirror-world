"""Physical system: a simulated heated process tank.

The tank has a pump (inflow), a heater, and an outlet valve.  This module
owns the *nominal* dynamics constants and the pure nominal step function;
:mod:`mirrorworld.twin` imports both so the twin's model matches the nominal
plant exactly.  Seeded faults are the only plant/model mismatch, plus small
process noise in the plant and multiplicative sensor noise in observations.

Honest limit: the "physical" system is itself a simulation.  This proves the
digital-twin protocol shape, not plant performance.
"""

from __future__ import annotations

import math
import random
from dataclasses import dataclass

# --- Nominal constants (shared verbatim with the twin's model) -------------
#
# Flows are deliberately comparable so a mid-range pump/valve pair roughly
# balances: pump=0.45 -> 3.6 L/s in, valve=0.51 -> ~3.6 L/s out.  A 1.5 L/s
# leak is then a large fraction of the through-flow and must be detectable,
# while still being small next to the 500 L nominal inventory.
PUMP_MAX_LPS = 8.0        # inflow at pump=1, litres/second
VALVE_MAX_LPS = 7.0       # outflow at valve=1, litres/second
AMBIENT_C = 20.0          # ambient / inflow temperature, degC
HEATER_RISE_C = 75.0      # equilibrium rise at heater=1 (20 -> 95 degC)
TEMP_TAU_S = 90.0         # thermal time constant toward equilibrium
# Inflow mixing: cold inflow pulls tank temperature toward ambient.  The
# coefficient is a dimensionless fudge (< 1) so mixing tempers, but does not
# defeat, full heating: at pump=0.5, level=500 the heater=1 equilibrium is
# ~90 degC, still above the 85 degC safe bound used by what-if checks.
MIX_COEFF = 0.10
PRESSURE_BASE_KPA = 70.0  # pressure target at level=0, temp<=ambient
PRESSURE_PER_LITRE = 0.09  # kPa per litre of level in the pressure target
PRESSURE_PER_C = 0.9      # kPa per degC above ambient in the target
PRESSURE_TAU_S = 15.0     # pressure relaxation time constant

# Nominal state ranges (hard clamps in the dynamics).
LEVEL_MIN, LEVEL_MAX = 0.0, 1000.0      # litres
TEMP_MIN, TEMP_MAX = 5.0, 95.0          # degC
PRESSURE_MIN, PRESSURE_MAX = 80.0, 220.0  # kPa

STATE_KEYS = ("level", "temp", "pressure")
CONTROL_KEYS = ("pump", "heater", "valve")
FAULT_KINDS = ("leak", "pump_degraded", "heater_stuck", "sensor_drift")

# Small process noise (1-sigma per sqrt(second) of step).  Kept well below
# sensor noise (0.4% of reading: ~2 L at level=500) so nominal residuals are
# dominated by the sensor, as the twin's z-score normalisation assumes.
PROCESS_NOISE = {"level": 0.03, "temp": 0.005, "pressure": 0.01}


def pressure_target(level: float, temp: float) -> float:
    """Level/temp-dependent pressure the tank relaxes toward (kPa)."""
    return (
        PRESSURE_BASE_KPA
        + PRESSURE_PER_LITRE * level
        + PRESSURE_PER_C * max(0.0, temp - AMBIENT_C)
    )


# Nominal starting point: half-full, warm, pressure on target
# (70 + 0.09*500 + 0.9*25 = 137.5 kPa).
INITIAL_STATE = {
    "level": 500.0,
    "temp": 45.0,
    "pressure": pressure_target(500.0, 45.0),
}

_RANGES = {
    "level": (LEVEL_MIN, LEVEL_MAX),
    "temp": (TEMP_MIN, TEMP_MAX),
    "pressure": (PRESSURE_MIN, PRESSURE_MAX),
}


def clamp_state(state: dict) -> dict:
    """Return a copy of ``state`` clamped to the nominal ranges."""
    return {
        key: min(max(float(state[key]), lo), hi)
        for key, (lo, hi) in _RANGES.items()
    }


def clamp_controls(controls: dict | None) -> dict:
    """Return controls as floats clamped to 0..1 (missing keys default 0)."""
    controls = controls or {}
    return {
        key: min(max(float(controls.get(key, 0.0)), 0.0), 1.0)
        for key in CONTROL_KEYS
    }


def nominal_step(
    state: dict,
    dt: float,
    controls: dict | None,
    *,
    leak_lps: float = 0.0,
) -> dict:
    """Advance the nominal (fault-free) dynamics one step.  Pure function.

    ``leak_lps`` is an extra outflow used only by the physical plant when a
    leak fault is active; the twin always calls this with the default 0.
    Faults that act through the controls (pump degradation, heater stuck)
    are applied by the plant by passing modified controls, so this one
    function is the single source of truth for the dynamics.
    """
    if dt <= 0:
        raise ValueError(f"dt must be positive, got {dt!r}")
    c = clamp_controls(controls)
    level = float(state["level"])
    temp = float(state["temp"])
    pressure = float(state["pressure"])

    pump_flow = c["pump"] * PUMP_MAX_LPS
    valve_flow = c["valve"] * VALVE_MAX_LPS
    new_level = level + (pump_flow - valve_flow - leak_lps) * dt

    # Temperature moves toward the heater-set equilibrium, tempered by
    # cold-inflow mixing proportional to inflow per unit inventory.
    equilibrium = AMBIENT_C + c["heater"] * HEATER_RISE_C
    heating = (equilibrium - temp) * (1.0 - math.exp(-dt / TEMP_TAU_S))
    mixing = (
        -MIX_COEFF
        * pump_flow
        / max(level, 100.0)
        * (temp - AMBIENT_C)
        * dt
    )
    new_temp = temp + heating + mixing

    # Pressure relaxes toward the target implied by the *new* level/temp.
    target = pressure_target(new_level, new_temp)
    new_pressure = pressure + (target - pressure) * (
        1.0 - math.exp(-dt / PRESSURE_TAU_S)
    )

    return clamp_state(
        {"level": new_level, "temp": new_temp, "pressure": new_pressure}
    )


@dataclass(frozen=True)
class Fault:
    """A seeded fault, active when sim time >= ``start``.

    kind / magnitude semantics:
    - ``leak``: extra outflow of ``magnitude`` L/s.
    - ``pump_degraded``: effective pump flow multiplied by
      ``1 - magnitude`` (magnitude clamped to 0..0.9).
    - ``heater_stuck``: heater forced to ``magnitude`` (clamped 0..1)
      regardless of the commanded control.
    - ``sensor_drift``: observed level offset grows ``magnitude`` L/s after
      ``start``; the true state is unaffected.  Note the twin cannot
      distinguish sensor drift from a real leak by level alone -- both show
      up as a persistent level residual of the same sign and rate.
    """

    kind: str
    start: float
    magnitude: float

    def __post_init__(self) -> None:
        if self.kind not in FAULT_KINDS:
            raise ValueError(
                f"unknown fault kind {self.kind!r}; expected one of {FAULT_KINDS}"
            )


class PhysicalSystem:
    """Simulated heated process tank with optional seeded faults.

    Deterministic given ``seed``: process noise comes from a seeded RNG.
    ``faults`` is a plain list attribute, so a scenario can "heal" the plant
    by clearing it (``plant.faults = []``) mid-run.
    """

    def __init__(self, seed: int = 42, faults=()) -> None:
        self._rng = random.Random(seed)
        self.faults = list(faults)
        self._state = dict(INITIAL_STATE)
        self.t = 0.0

    @property
    def state(self) -> dict:
        """True state {level, temp, pressure} (a copy)."""
        return dict(self._state)

    def active_faults(self) -> list[Fault]:
        """Faults active at the current sim time.

        Ground truth for benchmark scoring only; the twin never reads this.
        """
        return [f for f in self.faults if self.t >= f.start]

    def step(self, dt: float, controls: dict | None) -> dict:
        """Advance the true dynamics one step; returns the new true state."""
        if dt <= 0:
            raise ValueError(f"dt must be positive, got {dt!r}")
        effective = clamp_controls(controls)
        leak_lps = 0.0
        for fault in self.active_faults():
            if fault.kind == "leak":
                leak_lps += fault.magnitude
            elif fault.kind == "pump_degraded":
                factor = 1.0 - min(max(fault.magnitude, 0.0), 0.9)
                effective["pump"] *= factor
            elif fault.kind == "heater_stuck":
                effective["heater"] = min(max(fault.magnitude, 0.0), 1.0)
            # sensor_drift does not touch the true state.

        new_state = nominal_step(self._state, dt, effective, leak_lps=leak_lps)

        # Small seeded process noise, scaled by sqrt(dt) like a diffusion.
        scale = math.sqrt(dt)
        for key in STATE_KEYS:
            new_state[key] += self._rng.gauss(0.0, PROCESS_NOISE[key] * scale)
        self._state = clamp_state(new_state)
        self.t += dt
        return self.state

    def observe(self, rng=None, noise: float = 0.004) -> dict:
        """Noisy sensor reading of the true state, including ``t``.

        Multiplicative gaussian noise: ``reading = state * (1 + N(0, noise))``
        per variable.  An active ``sensor_drift`` fault adds a growing offset
        to the observed level only.  ``rng`` may be a ``random.Random``, an
        int seed, or None (use the plant's own seeded RNG).
        """
        if rng is None:
            rng = self._rng
        elif isinstance(rng, int):
            rng = random.Random(rng)

        drift_offset = sum(
            fault.magnitude * (self.t - fault.start)
            for fault in self.active_faults()
            if fault.kind == "sensor_drift"
        )
        reading = {
            key: self._state[key] * (1.0 + rng.gauss(0.0, noise))
            for key in STATE_KEYS
        }
        reading["level"] += drift_offset
        reading["t"] = self.t
        return reading
