"""Digital twin: sync, divergence alarm, prediction, and what-if gate.

The twin runs the *same* nominal dynamics as the plant
(:func:`mirrorworld.physical.nominal_step`, shared constants) with no faults.
Each protocol tick it predicts from its previous state, compares the
prediction with the noisy observation, and turns the per-variable residuals
into z-scores normalised by the expected sensor-noise sigma.

Divergence score -- why a smoothed *signed* z, normalised:
    With the contract's complementary filter (0.65 predicted + 0.35 observed)
    a persistent fault does not produce an ever-growing residual; it produces
    a persistent residual *bias*.  A 1.5 L/s leak at level~500 (sensor sigma
    ~2 L) settles to a predicted-vs-observed gap of 1.5/(1-0.65) ~ 4.3 L,
    i.e. a steady z of only ~2.1 -- below a 3-sigma threshold on any single
    tick, forever.  Instantaneous |z| therefore cannot detect the leak the
    contract requires detected.  What distinguishes a fault from sensor
    noise is persistence of sign, so the score is the max over variables of
    an exponentially-smoothed signed z (a bias estimate), divided by the
    nominal standard deviation of that smoother, sqrt(alpha/(2-alpha)).
    The score then keeps its sigma meaning: nominally it behaves like
    max|N(0, ~1)|, the 3.0 threshold is a 3-sigma bound on the smoothed
    bias, and a steady z-bias of 2.1 scores ~7 -- alarm within ~10 ticks.
    The same mechanism catches slow sensor drift, whose per-tick residual
    is tiny but perfectly persistent.  (And, honestly, it cannot tell that
    drift apart from a real leak by level alone; both are the same bias.)

Alarm hysteresis: ON when score > threshold for ``alarm_window``
consecutive ticks; OFF when score < threshold/2 for ``alarm_window``
consecutive ticks.  The window rejects single-tick noise excursions and
the half-threshold clear level stops alarm flapping near the boundary.
"""

from __future__ import annotations

import math

from .physical import (
    INITIAL_STATE,
    STATE_KEYS,
    clamp_state,
    nominal_step,
)

# Complementary-filter weights (contract): trust the model prediction more
# than any single noisy observation, but let observations pull the twin
# back so it tracks slow real changes instead of drifting away.
PREDICTED_WEIGHT = 0.65
OBSERVED_WEIGHT = 0.35

# Smoothing for the signed-z bias estimate.  alpha=0.15 gives an effective
# averaging window of ~13 ticks: long enough that nominal bias excursions
# past 3 sigma for 5 consecutive ticks are rare, short enough that a
# 1.5 L/s leak alarms in roughly ten 1-second ticks and the score decays
# back below the clear level within a few tens of ticks after a heal.
SCORE_ALPHA = 0.15
_SCORE_NORM = math.sqrt(SCORE_ALPHA / (2.0 - SCORE_ALPHA))

# Sigma floors so z-scores stay finite at tiny readings / noise=0.  At
# nominal readings the multiplicative term dominates (level sigma ~2 L at
# 500 L with noise=0.004); floors only bind near zero.
SIGMA_FLOOR = {"level": 0.25, "temp": 0.02, "pressure": 0.1}

# Safe bounds checked by what_if (the "before touching real" gate).
SAFE_LEVEL_MIN = 100.0
SAFE_LEVEL_MAX = 950.0
SAFE_TEMP_MAX = 85.0
SAFE_PRESSURE_MAX = 200.0


class DigitalTwin:
    """Software mirror of a :class:`~mirrorworld.physical.PhysicalSystem`."""

    def __init__(
        self,
        noise: float = 0.004,
        alarm_threshold: float = 3.0,
        alarm_window: int = 5,
    ) -> None:
        self.noise = float(noise)
        self.alarm_threshold = float(alarm_threshold)
        self.alarm_window = int(alarm_window)
        # Before the first sync the twin holds the nominal initial state so
        # predict()/what_if() still work; the first sync re-initialises it
        # from the observation.
        self._state = dict(INITIAL_STATE)
        self._initialised = False
        self._t = 0.0
        self._bias = {key: 0.0 for key in STATE_KEYS}
        self._score = 0.0
        self._alarm = False
        self._above = 0  # consecutive ticks score > threshold
        self._below = 0  # consecutive ticks score < threshold / 2

    @property
    def state(self) -> dict:
        """Current twin state {level, temp, pressure} (a copy)."""
        return dict(self._state)

    @property
    def alarm(self) -> bool:
        """Whether the divergence alarm is currently raised."""
        return self._alarm

    @property
    def score(self) -> float:
        """Current smoothed divergence score (sigma units)."""
        return self._score

    def sync(self, observation: dict, controls: dict | None, dt: float) -> dict:
        """One protocol tick: predict, compare, filter, score, alarm.

        ``observation`` is a sensor reading as produced by
        ``PhysicalSystem.observe`` (includes ``t``); ``controls`` are the
        controls that were applied over the last ``dt`` seconds.
        """
        if dt <= 0:
            raise ValueError(f"dt must be positive, got {dt!r}")
        observed = {key: float(observation[key]) for key in STATE_KEYS}
        t = float(observation.get("t", self._t + dt))

        if not self._initialised:
            # First sync initialises state from the observation; there is
            # no prediction to residual against yet.
            self._state = clamp_state(observed)
            self._initialised = True
            self._t = t
            self._score = 0.0
            return {
                "t": t,
                "state": self.state,
                "residuals": {key: 0.0 for key in STATE_KEYS},
                "score": 0.0,
                "alarm": self._alarm,
                "alarm_changed": False,
            }

        predicted = nominal_step(self._state, dt, controls)

        residuals = {}
        for key in STATE_KEYS:
            sigma = max(self.noise * abs(predicted[key]), SIGMA_FLOOR[key])
            z = (observed[key] - predicted[key]) / sigma
            residuals[key] = z
            self._bias[key] += SCORE_ALPHA * (z - self._bias[key])
        self._score = max(abs(self._bias[key]) for key in STATE_KEYS) / _SCORE_NORM

        # Complementary filter, clamped to nominal ranges.
        self._state = clamp_state(
            {
                key: PREDICTED_WEIGHT * predicted[key]
                + OBSERVED_WEIGHT * observed[key]
                for key in STATE_KEYS
            }
        )
        self._t = t

        alarm_changed = self._update_alarm()
        return {
            "t": t,
            "state": self.state,
            "residuals": residuals,
            "score": self._score,
            "alarm": self._alarm,
            "alarm_changed": alarm_changed,
        }

    def _update_alarm(self) -> bool:
        """Hysteresis state machine; returns True iff the alarm flipped."""
        if not self._alarm:
            self._below = 0
            if self._score > self.alarm_threshold:
                self._above += 1
                if self._above >= self.alarm_window:
                    self._alarm = True
                    self._above = 0
                    return True
            else:
                self._above = 0
        else:
            self._above = 0
            if self._score < self.alarm_threshold / 2.0:
                self._below += 1
                if self._below >= self.alarm_window:
                    self._alarm = False
                    self._below = 0
                    return True
            else:
                self._below = 0
        return False

    def predict(
        self, horizon_s: float, controls: dict | None, dt: float = 1.0
    ) -> list[dict]:
        """Roll the nominal model forward from the current twin state.

        Returns ``[{t_offset, level, temp, pressure}, ...]`` including the
        current state at ``t_offset=0`` and one point per ``dt`` up to the
        horizon (so ``trajectory[-1]`` is the horizon-ahead prediction when
        ``horizon_s`` is a multiple of ``dt``).  Does not mutate the twin.
        """
        if dt <= 0:
            raise ValueError(f"dt must be positive, got {dt!r}")
        if horizon_s < 0:
            raise ValueError(f"horizon_s must be >= 0, got {horizon_s!r}")
        steps = int(round(horizon_s / dt))
        state = dict(self._state)
        trajectory = [{"t_offset": 0.0, **state}]
        for i in range(1, steps + 1):
            state = nominal_step(state, dt, controls)
            trajectory.append({"t_offset": i * dt, **state})
        return trajectory

    def what_if(self, controls_seq, dt: float = 1.0) -> dict:
        """Simulate a control sequence on a copy of the twin.

        Each control dict in ``controls_seq`` is held for ``dt`` seconds.
        Returns the trajectory (including the starting state), extremes, and
        ``violations``: the safe bounds breached anywhere on the trajectory,
        named like ``"level>950"``.  Never mutates the twin; this is the
        gate to run before applying a plan to the real system.
        """
        if dt <= 0:
            raise ValueError(f"dt must be positive, got {dt!r}")
        state = dict(self._state)
        trajectory = [{"t_offset": 0.0, **state}]
        for i, controls in enumerate(controls_seq, start=1):
            state = nominal_step(state, dt, controls)
            trajectory.append({"t_offset": i * dt, **state})

        violations: list[str] = []

        def flag(name: str) -> None:
            if name not in violations:
                violations.append(name)

        for point in trajectory:
            if point["level"] < SAFE_LEVEL_MIN:
                flag(f"level<{SAFE_LEVEL_MIN:g}")
            if point["level"] > SAFE_LEVEL_MAX:
                flag(f"level>{SAFE_LEVEL_MAX:g}")
            if point["temp"] > SAFE_TEMP_MAX:
                flag(f"temp>{SAFE_TEMP_MAX:g}")
            if point["pressure"] > SAFE_PRESSURE_MAX:
                flag(f"pressure>{SAFE_PRESSURE_MAX:g}")

        return {
            "trajectory": trajectory,
            "min_level": min(p["level"] for p in trajectory),
            "max_level": max(p["level"] for p in trajectory),
            "max_temp": max(p["temp"] for p in trajectory),
            "max_pressure": max(p["pressure"] for p in trajectory),
            "violations": violations,
        }
