"""Slice B tests: benchmark structure/determinism, CLI exit codes, SPEC.

Tests that need the Slice A core (physical.py / twin.py) skip cleanly when
it is absent; the CLI-without-core behaviour is asserted only in that case.
"""

import json
import subprocess
import sys
import unittest
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO_ROOT))

from mirrorworld import sim  # noqa: E402

CORE = sim.CORE_AVAILABLE
SCENARIO_NAMES = {"nominal", "leak", "pump_degraded", "heater_stuck", "sensor_drift"}


def run_cli(*args):
    return subprocess.run(
        [sys.executable, str(REPO_ROOT / "bin" / "mirror"), *args],
        capture_output=True,
        text=True,
        cwd=REPO_ROOT,
    )


class TestController(unittest.TestCase):
    def test_controller_is_deterministic_and_clamped(self):
        obs = {"level": 500.0, "temp": 55.0, "pressure": 150.0}
        self.assertEqual(sim.controller(obs), sim.controller(obs))
        self.assertEqual(
            sim.controller(obs), {"pump": 0.5, "heater": 0.5, "valve": 0.5}
        )
        for extreme in (
            {"level": 0.0, "temp": 5.0, "pressure": 80.0},
            {"level": 1000.0, "temp": 95.0, "pressure": 220.0},
        ):
            for value in sim.controller(extreme).values():
                self.assertGreaterEqual(value, 0.0)
                self.assertLessEqual(value, 1.0)

    def test_controller_fights_low_level(self):
        low = sim.controller({"level": 100.0, "temp": 55.0, "pressure": 120.0})
        self.assertGreater(low["pump"], low["valve"])


@unittest.skipUnless(CORE, "Slice A core (physical.py/twin.py) not present")
class TestBenchmark(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.results = sim.run_benchmark(seed=42, duration=1800, dt=1.0)

    def test_structure(self):
        r = self.results
        self.assertEqual(r["seed"], 42)
        self.assertEqual(r["fault_start_s"], 600.0)
        self.assertEqual(set(r["scenarios"]), SCENARIO_NAMES)
        self.assertIsNone(r["scenarios"]["nominal"]["fault"])
        for name in SCENARIO_NAMES - {"nominal"}:
            fault = r["scenarios"][name]["fault"]
            self.assertEqual(fault["kind"], name)
            self.assertEqual(fault["start"], 600.0)
        for report in r["scenarios"].values():
            rmse = report["prediction_rmse"]
            self.assertEqual(rmse["horizon_s"], 60.0)
            self.assertGreater(rmse["samples"], 0)
            for var in ("level", "temp", "pressure"):
                self.assertIsNotNone(rmse["twin"][var])
                self.assertIsNotNone(rmse["persistence"][var])
                self.assertIsNotNone(report["drift"][var])
            alarm = report["alarm"]
            for key in (
                "first_alarm_t",
                "detection_delay_s",
                "alarm_ticks",
                "false_alarm_ticks_before_fault",
            ):
                self.assertIn(key, alarm)
            what_if = report["what_if"]
            self.assertIsNotNone(what_if)
            for key in ("dangerous", "safe"):
                self.assertIn("violations", what_if[key])
        agg = r["aggregate"]
        for key in ("alarm_precision", "alarm_recall", "tick_counts"):
            self.assertIn(key, agg)
        for value in (agg["alarm_precision"], agg["alarm_recall"]):
            if value is not None:
                self.assertGreaterEqual(value, 0.0)
                self.assertLessEqual(value, 1.0)

    def test_json_serialisable(self):
        json.dumps(self.results)

    def test_deterministic(self):
        again = sim.run_benchmark(seed=42, duration=1800, dt=1.0)
        self.assertEqual(again, self.results)

    def test_leak_alarms_after_fault_start(self):
        # CONTRACT: a leak must alarm within a bounded number of ticks.
        alarm = self.results["scenarios"]["leak"]["alarm"]
        self.assertIsNotNone(alarm["detection_delay_s"])
        self.assertLess(alarm["detection_delay_s"], 600)


class TestCoreMissingBehaviour(unittest.TestCase):
    @unittest.skipIf(CORE, "core present; missing-core path not applicable")
    def test_run_benchmark_raises(self):
        with self.assertRaises(sim.CoreMissingError):
            sim.run_benchmark()

    @unittest.skipIf(CORE, "core present; missing-core path not applicable")
    def test_cli_bench_and_demo_exit_2_without_core(self):
        for command in ("bench", "demo"):
            proc = run_cli(command)
            self.assertEqual(proc.returncode, 2, proc.stderr)
            self.assertIn("core", proc.stderr.lower())


class TestCli(unittest.TestCase):
    def test_usage_errors_exit_1(self):
        for args in ((), ("bogus",), ("demo", "extra")):
            proc = run_cli(*args)
            self.assertEqual(proc.returncode, 1, args)
            self.assertIn("usage", proc.stderr.lower())

    @unittest.skipUnless(CORE, "Slice A core not present")
    def test_demo_exits_0(self):
        proc = run_cli("demo")
        self.assertEqual(proc.returncode, 0, proc.stderr)
        self.assertIn("what-if", proc.stdout.lower())


class TestSpec(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.spec = (REPO_ROOT / "SPEC.md").read_text(encoding="utf-8")

    def test_spec_present_and_not_an_rfc(self):
        self.assertIn("not an IETF document", self.spec)

    def test_key_sections(self):
        lowered = self.spec.lower()
        for phrase in (
            "observation",
            "prediction",
            "residual",
            "alarm",
            "z-score",
            "complementary filter",
            "hysteresis",
            "what-if",
            "fault taxonomy",
            "sensor spoofing",
            "twin poisoning",
            "alarm fatigue",
            "sensor drift vs leak",
            "simulated",
            "matched nominal model",
            "no actuator safety case",
        ):
            self.assertIn(phrase, lowered, phrase)


if __name__ == "__main__":
    unittest.main()
