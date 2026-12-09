"""Ground-truth geometry and report outcome checks (run in the ROS container)."""

import json
import math
import os
import unittest
from pathlib import Path

from course_measurements import CourseMeasurements, obstacle_distance

ROOT = Path("/workspace")


class CourseMeasurementsTest(unittest.TestCase):
    def measurements(self):
        env = dict(
            os.environ,
            SIM_DEPTH_STDDEV="0",
            SIM_RANGE_STDDEV="0",
            SIM_NOISE_SEED="24",
            SIM_RANGE_OUTAGE_S="0",
            SIM_DEPTH_OUTAGE_S="0",
        )
        return CourseMeasurements(
            ROOT,
            {"world": "survey_course"},
            env,
            900,
            ROOT / "config/ros/survey-course.yaml",
            0,
        )

    def test_rotated_box_and_cylinder(self):
        box = {"pose_enu": (10, 20, 2, 0, 0, math.pi / 2), "box_size_m": (4, 2, 4)}
        self.assertAlmostEqual(obstacle_distance((10, 23, 2), box), 1)
        self.assertEqual(obstacle_distance((10, 20, 2), box), 0)
        cylinder = {"pose_enu": (0, 0, 2, 0, 0, 0), "radius_m": 1, "length_m": 4}
        self.assertAlmostEqual(obstacle_distance((4, 0, 8), cylinder), 5)
        self.assertEqual(obstacle_distance((0, 0, 1), cylinder), 0)

    def test_report_preserves_failed_flight_diagnostics(self):
        measurements = self.measurements()
        self.assertEqual(len(measurements.obstacles), 12)
        measurements.on_log("Avoidance hold: target=(0, 1), planning=3.000ms")
        measurements.on_log("Avoidance hold: target=(0, 1), planning=7.000ms")
        report, error = measurements.finalize_report(
            "unsuccessful", "timed out waiting for the mission result"
        )
        report = json.loads(report)
        self.assertEqual(error, report["error"])
        self.assertEqual(report["mission_outcome"], "unsuccessful")
        self.assertFalse(report["successful"])
        self.assertEqual(report["hold_events"], {"planner": 1})
        self.assertEqual(report["planning_p95_ms"], 7)

    def test_completed_without_measurements_fails(self):
        _, error = self.measurements().finalize_report("completed", None)
        self.assertIn("missing Gazebo poses", error)

    def test_contact_fails_even_after_mission_completion(self):
        measurements = self.measurements()
        measurements.pose_samples = 1
        measurements.latencies = [1]
        measurements.contacts.append(
            {"collision1": "obstacle", "collision2": "vehicle"}
        )
        _, error = measurements.finalize_report("completed", None)
        self.assertEqual(error, "Gazebo reported obstacle contacts")


if __name__ == "__main__":
    unittest.main()
