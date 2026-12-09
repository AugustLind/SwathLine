"""Focused SDF overlay checks; run with python3 -m unittest discover -s scripts/container."""

import argparse
import tempfile
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

from sensor_noise import standard_deviation, update_models

ROOT = Path(__file__).resolve().parents[2]


class SensorNoiseTest(unittest.TestCase):
    def test_outage_topics_keep_clean_camera(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            camera = root / "stock/OakD-Lite"
            camera.mkdir(parents=True)
            (camera / "model.sdf").write_text(
                '<sdf><model><link><sensor name="StereoOV7251"><camera/></sensor></link></model></sdf>'
            )
            for index, sensors in enumerate(({"range"}, {"depth"}, {"range", "depth"})):
                overlay = root / f"overlay-{index}"
                overlay.mkdir()
                update_models(
                    root / "stock",
                    overlay,
                    0,
                    0,
                    0,
                    0,
                    0,
                    ROOT / "config/sim/models",
                    dict.fromkeys(sensors),
                )
                model = ET.parse(overlay / "x500_depth_range/model.sdf")
                self.assertEqual(
                    model.findtext(".//sensor/topic"),
                    "/swathline/raw/range" if "range" in sensors else None,
                )
                if "depth" in sensors:
                    model = ET.parse(overlay / "OakD-Lite/model.sdf")
                    self.assertEqual(
                        model.findtext(".//sensor/topic"), "/swathline/raw/depth"
                    )
                    self.assertIsNone(model.find(".//camera/noise"))
                else:
                    self.assertFalse((overlay / "OakD-Lite").exists())

    def test_independent_levels(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            stock = root / "stock"
            camera = stock / "OakD-Lite"
            camera.mkdir(parents=True)
            original = '<sdf><model><link><sensor name="StereoOV7251"><camera/></sensor></link></model></sdf>'
            (camera / "model.sdf").write_text(original)
            for depth, range_stddev in [
                (0, 0),
                (0.02, 0),
                (0.05, 0),
                (0.02, 0.02),
                (0.02, 0.05),
            ]:
                overlay = root / f"{depth}-{range_stddev}"
                overlay.mkdir()
                update_models(
                    stock,
                    overlay,
                    depth,
                    0,
                    0,
                    0,
                    range_stddev,
                    ROOT / "config/sim/models",
                )
                model = ET.parse(overlay / "x500_depth_range/model.sdf")
                self.assertEqual(
                    float(model.findtext(".//ray/noise/stddev")), range_stddev
                )
                self.assertIsNone(model.find(".//sensor/topic"))
                self.assertEqual(model.findtext(".//include/uri"), "model://x500_depth")
                if depth:
                    model = ET.parse(overlay / "OakD-Lite/model.sdf")
                    self.assertEqual(
                        float(model.findtext(".//camera/noise/stddev")), depth
                    )
                else:
                    self.assertFalse((overlay / "OakD-Lite").exists())
            self.assertEqual((camera / "model.sdf").read_text(), original)

    def test_invalid_stddev(self):
        for value in ["-1", "nan", "inf"]:
            with self.assertRaises(argparse.ArgumentTypeError):
                standard_deviation(value)


if __name__ == "__main__":
    unittest.main()
