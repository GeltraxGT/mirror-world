"""Slice A tests: dynamics, faults, twin sync/alarm, predict/what-if."""

import copy
import random
import statistics
import unittest

from mirrorworld import DigitalTwin, Fault, PhysicalSystem

# Roughly balanced controls: pump in ~= valve out, moderate heating.
NOMINAL = {"pump": 0.45, "heater": 0.4, "valve": 0.51}


def run_twin(faults=(), ticks=600, seed=42, controls=NOMINAL, heal_at=None):
    """Step plant+twin together; return (results, plant, twin)."""
    plant = PhysicalSystem(seed=seed, faults=faults)
    twin = DigitalTwin()
    rng = random.Random(seed + 999)
    twin.sync(plant.observe(rng), controls, 1.0)
    results = []
    for _ in range(ticks):
        if heal_at is not None and plant.t >= heal_at:
            plant.faults = []
        plant.step(1.0, controls)
        results.append(twin.sync(plant.observe(rng), controls, 1.0))
    return results, plant, twin


class TestDynamics(unittest.TestCase):
    def test_state_stays_in_nominal_bounds_under_extreme_controls(self):
        for controls in (
            {"pump": 1.0, "heater": 1.0, "valve": 0.0},
            {"pump": 0.0, "heater": 0.0, "valve": 1.0},
            {"pump": 1.0, "heater": 0.0, "valve": 1.0},
            {"pump": 0.0, "heater": 1.0, "valve": 0.0},
        ):
            plant = PhysicalSystem(seed=1)
            for _ in range(2000):
                state = plant.step(1.0, controls)
                self.assertTrue(0.0 <= state["level"] <= 1000.0, state)
                self.assertTrue(5.0 <= state["temp"] <= 95.0, state)
                self.assertTrue(80.0 <= state["pressure"] <= 220.0, state)

    def test_level_clamps_at_full_and_empty(self):
        plant = PhysicalSystem(seed=1)
        for _ in range(500):
            plant.step(1.0, {"pump": 1.0, "heater": 0.0, "valve": 0.0})
        self.assertEqual(plant.state["level"], 1000.0)
        for _ in range(1000):
            plant.step(1.0, {"pump": 0.0, "heater": 0.0, "valve": 1.0})
        self.assertEqual(plant.state["level"], 0.0)

    def test_controls_are_clamped(self):
        a, b = PhysicalSystem(seed=3), PhysicalSystem(seed=3)
        for _ in range(50):
            sa = a.step(1.0, {"pump": 5.0, "heater": -2.0, "valve": 0.5})
            sb = b.step(1.0, {"pump": 1.0, "heater": 0.0, "valve": 0.5})
        self.assertEqual(sa, sb)

    def test_deterministic_given_seed(self):
        def trajectory(seed):
            plant = PhysicalSystem(seed=seed)
            rng = random.Random(seed)
            out = []
            for _ in range(200):
                plant.step(1.0, NOMINAL)
                out.append((plant.state, plant.observe(rng)))
            return out

        self.assertEqual(trajectory(42), trajectory(42))
        self.assertNotEqual(trajectory(42), trajectory(43))

    def test_invalid_dt_and_fault_kind_rejected(self):
        plant = PhysicalSystem()
        with self.assertRaises(ValueError):
            plant.step(0.0, NOMINAL)
        with self.assertRaises(ValueError):
            Fault("explosion", 0.0, 1.0)


class TestFaults(unittest.TestCase):
    def _level_after(self, faults, controls, ticks=20):
        plant = PhysicalSystem(seed=5, faults=faults)
        for _ in range(ticks):
            plant.step(1.0, controls)
        return plant

    def test_leak_drains_faster_than_nominal(self):
        controls = {"pump": 0.5, "heater": 0.0, "valve": 0.5}
        nominal = self._level_after((), controls)
        leaking = self._level_after([Fault("leak", 0.0, 1.5)], controls)
        # 1.5 L/s over 20 s = 30 L extra outflow (process noise is tiny).
        self.assertAlmostEqual(
            nominal.state["level"] - leaking.state["level"], 30.0, delta=1.0
        )

    def test_fault_inactive_before_start(self):
        controls = {"pump": 0.5, "heater": 0.0, "valve": 0.5}
        nominal = self._level_after((), controls, ticks=10)
        future = self._level_after([Fault("leak", 100.0, 5.0)], controls, ticks=10)
        self.assertEqual(nominal.state, future.state)
        self.assertEqual(future.active_faults(), [])

    def test_pump_degraded_reduces_inflow(self):
        controls = {"pump": 1.0, "heater": 0.0, "valve": 0.0}
        nominal = self._level_after((), controls, ticks=10)
        degraded = self._level_after(
            [Fault("pump_degraded", 0.0, 0.5)], controls, ticks=10
        )
        gained_nominal = nominal.state["level"] - 500.0
        gained_degraded = degraded.state["level"] - 500.0
        self.assertAlmostEqual(gained_degraded, gained_nominal / 2.0, delta=1.0)

    def test_heater_stuck_overrides_control_both_ways(self):
        stuck_on = self._level_after(
            [Fault("heater_stuck", 0.0, 1.0)],
            {"pump": 0.0, "heater": 0.0, "valve": 0.0},
            ticks=120,
        )
        self.assertGreater(stuck_on.state["temp"], 75.0)

        stuck_off = self._level_after(
            [Fault("heater_stuck", 0.0, 0.0)],
            {"pump": 0.0, "heater": 1.0, "valve": 0.0},
            ticks=120,
        )
        # Falls toward ambient despite heater commanded full.
        self.assertLess(stuck_off.state["temp"], 35.0)

    def test_sensor_drift_offsets_observation_not_true_state(self):
        controls = NOMINAL
        clean = PhysicalSystem(seed=7)
        drifted = PhysicalSystem(
            seed=7, faults=[Fault("sensor_drift", 10.0, 0.5)]
        )
        for _ in range(110):
            clean.step(1.0, controls)
            drifted.step(1.0, controls)
        self.assertEqual(clean.state, drifted.state)
        # noise=0 isolates the offset: 0.5 L/s * (110 - 10) s = 50 L.
        obs = drifted.observe(random.Random(0), noise=0.0)
        self.assertAlmostEqual(obs["level"] - drifted.state["level"], 50.0)
        self.assertEqual(obs["t"], drifted.t)

    def test_observe_noise_is_small_and_centred(self):
        plant = PhysicalSystem(seed=9)
        rng = random.Random(9)
        errors = [
            plant.observe(rng)["level"] - plant.state["level"]
            for _ in range(2000)
        ]
        # sigma = 0.004 * 500 = 2 L; mean should be near zero.
        self.assertAlmostEqual(statistics.mean(errors), 0.0, delta=0.2)
        self.assertAlmostEqual(statistics.pstdev(errors), 2.0, delta=0.2)


class TestTwinSync(unittest.TestCase):
    def test_first_sync_initialises_from_observation(self):
        twin = DigitalTwin()
        result = twin.sync(
            {"level": 400.0, "temp": 30.0, "pressure": 120.0, "t": 5.0},
            NOMINAL,
            1.0,
        )
        self.assertEqual(result["state"]["level"], 400.0)
        self.assertEqual(result["score"], 0.0)
        self.assertFalse(result["alarm"])
        self.assertFalse(result["alarm_changed"])
        self.assertEqual(result["t"], 5.0)

    def test_nominal_residuals_small_and_no_false_alarm(self):
        results, _, _ = run_twin(ticks=1800, seed=42)
        self.assertFalse(any(r["alarm"] for r in results))
        mean_abs_z = statistics.mean(
            abs(r["residuals"]["level"]) for r in results
        )
        self.assertLess(mean_abs_z, 1.5)
        # Score is in sigma units; nominal excursions stay near/below 3.
        self.assertLess(max(r["score"] for r in results), 4.0)

    def test_nominal_no_false_alarm_across_seeds(self):
        for seed in range(5):
            results, _, _ = run_twin(ticks=900, seed=seed)
            self.assertFalse(
                any(r["alarm"] for r in results), f"false alarm, seed={seed}"
            )

    def test_leak_alarms_within_bounded_ticks(self):
        results, _, _ = run_twin(
            faults=[Fault("leak", 600.0, 1.5)], ticks=900, seed=42
        )
        self.assertFalse(any(r["alarm"] for r in results[:600]))
        first_alarm_t = next(r["t"] for r in results if r["alarm"])
        self.assertLessEqual(first_alarm_t - 600.0, 30.0)
        # alarm_changed fires exactly on the transition tick.
        changed = [r for r in results if r["alarm_changed"]]
        self.assertEqual(changed[0]["t"], first_alarm_t)
        self.assertTrue(changed[0]["alarm"])

    def test_each_fault_kind_eventually_alarms(self):
        cases = [
            Fault("leak", 100.0, 1.5),
            Fault("pump_degraded", 100.0, 0.5),
            Fault("heater_stuck", 100.0, 1.0),
            Fault("sensor_drift", 100.0, 1.0),
        ]
        for fault in cases:
            results, _, _ = run_twin(faults=[fault], ticks=400, seed=42)
            self.assertTrue(
                any(r["alarm"] for r in results), f"no alarm for {fault.kind}"
            )

    def test_alarm_hysteresis_clears_after_heal(self):
        results, _, twin = run_twin(
            faults=[Fault("leak", 0.0, 1.5)], ticks=300, seed=42, heal_at=100
        )
        self.assertTrue(any(r["alarm"] for r in results[:100]))
        # Not cleared instantly on heal: hysteresis needs sustained calm.
        self.assertTrue(results[100]["alarm"])
        cleared = [
            r for r in results[100:] if r["alarm_changed"] and not r["alarm"]
        ]
        self.assertTrue(cleared, "alarm never cleared after heal")
        self.assertLessEqual(cleared[0]["t"] - 100.0, 90.0)
        self.assertFalse(twin.alarm)


class TestPredictWhatIf(unittest.TestCase):
    def _synced_twin(self):
        _, _, twin = run_twin(ticks=120, seed=42)
        return twin

    def test_predict_shape_and_non_mutation(self):
        twin = self._synced_twin()
        before_state = copy.deepcopy(twin.state)
        before_alarm, before_score = twin.alarm, twin.score
        trajectory = twin.predict(60.0, NOMINAL, dt=1.0)
        self.assertEqual(len(trajectory), 61)
        self.assertEqual(trajectory[0]["t_offset"], 0.0)
        self.assertEqual(trajectory[-1]["t_offset"], 60.0)
        self.assertEqual(trajectory[0]["level"], before_state["level"])
        self.assertEqual(twin.state, before_state)
        self.assertEqual(twin.alarm, before_alarm)
        self.assertEqual(twin.score, before_score)

    def test_predict_heater_full_raises_temp(self):
        twin = self._synced_twin()
        trajectory = twin.predict(
            300.0, {"pump": 0.0, "heater": 1.0, "valve": 0.0}
        )
        self.assertGreater(trajectory[-1]["temp"], 85.0)
        temps = [p["temp"] for p in trajectory]
        self.assertEqual(temps, sorted(temps))

    def test_what_if_dangerous_sequence_violations(self):
        twin = self._synced_twin()
        result = twin.what_if(
            [{"pump": 1.0, "heater": 1.0, "valve": 0.0}] * 300, dt=1.0
        )
        self.assertIn("level>950", result["violations"])
        self.assertIn("temp>85", result["violations"])
        self.assertIn("pressure>200", result["violations"])
        self.assertGreater(result["max_level"], 950.0)
        self.assertGreater(result["max_temp"], 85.0)
        self.assertGreater(result["max_pressure"], 200.0)
        self.assertEqual(len(result["trajectory"]), 301)

    def test_what_if_safe_sequence_no_violations(self):
        twin = self._synced_twin()
        result = twin.what_if([NOMINAL] * 300, dt=1.0)
        self.assertEqual(result["violations"], [])
        self.assertTrue(100.0 <= result["min_level"] <= result["max_level"] <= 950.0)
        self.assertLessEqual(result["max_temp"], 85.0)
        self.assertLessEqual(result["max_pressure"], 200.0)

    def test_what_if_drain_violates_low_level(self):
        twin = self._synced_twin()
        result = twin.what_if(
            [{"pump": 0.0, "heater": 0.0, "valve": 1.0}] * 600, dt=1.0
        )
        self.assertIn("level<100", result["violations"])
        self.assertLess(result["min_level"], 100.0)

    def test_what_if_does_not_mutate_twin(self):
        twin = self._synced_twin()
        before_state = copy.deepcopy(twin.state)
        before_alarm, before_score = twin.alarm, twin.score
        twin.what_if([{"pump": 1.0, "heater": 1.0, "valve": 0.0}] * 300)
        twin.what_if([])
        self.assertEqual(twin.state, before_state)
        self.assertEqual(twin.alarm, before_alarm)
        self.assertEqual(twin.score, before_score)


if __name__ == "__main__":
    unittest.main()
