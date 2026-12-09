"""Deterministic schedules and sample-boundary gating without SITL dependencies."""

import unittest

from sensor_outages import StreamOutage, outage_plan


class SensorOutagesTest(unittest.TestCase):
    def test_default_and_independent_opt_in(self):
        self.assertEqual(outage_plan({}), {})
        for sensor in ("range", "depth"):
            plan = outage_plan(
                {"SIM_NOISE_SEED": "24", f"SIM_{sensor.upper()}_OUTAGE_S": "4"}
            )
            self.assertEqual(list(plan), [sensor])
            self.assertEqual(plan[sensor]["duration_s"], 4)

    def test_repeatable_separate_windows(self):
        env = {
            "SIM_NOISE_SEED": "24",
            "SIM_RANGE_OUTAGE_S": "4",
            "SIM_DEPTH_OUTAGE_S": "7",
        }
        plan = outage_plan(env)
        self.assertEqual(plan, outage_plan(env))
        self.assertLess(
            plan["range"]["planned_end_sim_s"], plan["depth"]["planned_start_sim_s"]
        )
        self.assertNotEqual(plan, outage_plan(dict(env, SIM_NOISE_SEED="25")))

    def test_invalid_settings(self):
        with self.assertRaises(ValueError):
            outage_plan(
                {
                    "SIM_NOISE_SEED": "24",
                    "SIM_RANGE_OUTAGE_S": "1e308",
                    "SIM_DEPTH_OUTAGE_S": "1e308",
                }
            )
        for value in ("-1", "nan", "inf", "no"):
            with self.assertRaises(ValueError):
                outage_plan({"SIM_RANGE_OUTAGE_S": value})
        for seed in ("", "-1", "1.5", "4294967296", "２４"):
            with self.assertRaises(ValueError):
                outage_plan({"SIM_RANGE_OUTAGE_S": "4", "SIM_NOISE_SEED": seed})

    def test_exact_boundaries_no_replay_and_interrupted_window(self):
        gate = StreamOutage({"planned_start_sim_s": 2, "planned_end_sim_s": 4})
        self.assertTrue(gate.forward(1.9))
        self.assertFalse(gate.forward(2))
        self.assertFalse(gate.forward(3.9))
        self.assertIsNone(gate.record["actual_end_sim_s"])
        self.assertTrue(gate.forward(4))
        self.assertTrue(gate.forward(4.1))
        self.assertEqual(gate.record["actual_start_sim_s"], 2)
        self.assertEqual(gate.record["actual_end_sim_s"], 4)
        self.assertEqual(gate.record["suppressed_samples"], 2)


if __name__ == "__main__":
    unittest.main()
