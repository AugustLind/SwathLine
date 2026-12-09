"""Measure stationary native Gazebo depth/range samples across seeded SITL starts."""

import hashlib
import json
import os
import subprocess
import tempfile
import time
from pathlib import Path

import numpy as np
from gz.msgs10.image_pb2 import Image
from gz.msgs10.laserscan_pb2 import LaserScan
from gz.transport13 import Node
from obstacle_course import stop_process


def measure(depth, range_stddev):
    frames, ranges = [], []
    node = Node()

    def image(message):
        patch = (
            np.frombuffer(message.data, dtype="<f4")
            .reshape(message.height, message.step // 4)[234:246, 314:326]
            .copy()
        )
        if np.isfinite(patch).all():
            frames.append(patch)

    def scan(message):
        ranges.append(message.ranges[0])

    topic = "/world/stationary_noise/model/x500_depth_range_0/link/lidar_sensor_link/sensor/lidar/scan"
    assert node.subscribe(Image, "/depth_camera", image)
    assert node.subscribe(LaserScan, topic, scan)
    with tempfile.TemporaryDirectory() as work:
        env = dict(
            os.environ,
            PX4_GZ_WORLD="stationary_noise",
            SIM_NOISE_SEED="24",
            SIM_DEPTH_STDDEV=str(depth),
            SIM_RANGE_STDDEV=str(range_stddev),
            PX4_SIM_WORK_DIR=work,
            HEADLESS="1",
        )
        with open(f"/tmp/noise-{depth}-{range_stddev}.log", "w") as log:
            process = subprocess.Popen(
                ["/workspace/scripts/container/sim_launch.sh"],
                env=env,
                stdout=log,
                stderr=log,
                start_new_session=True,
            )
            try:
                deadline = time.monotonic() + 120
                while len(frames) < 120 or len(ranges) < 200:
                    if process.poll() is not None or time.monotonic() > deadline:
                        raise RuntimeError(
                            f"SITL failed: {len(frames)} frames, {len(ranges)} scans; see {log.name}"
                        )
                    time.sleep(0.1)
            finally:
                stop_process(process)
    node.unsubscribe("/depth_camera")
    node.unsubscribe(topic)
    pixels = np.stack(frames[:120])
    samples = np.array(ranges[:200])
    return {
        "seed": 24,
        "depth_stddev_m": depth,
        "range_stddev_m": range_stddev,
        "depth_frames": 120,
        "range_samples": 200,
        "measured_depth_stddev_m": float(
            np.median(pixels.astype(float).std(axis=0, ddof=1))
        ),
        "measured_range_stddev_m": float(samples.std(ddof=1)),
        "mean_range_m": float(samples.mean()),
        "first_depth_patch_sha256": hashlib.sha256(pixels[0].tobytes()).hexdigest(),
        "first_20_ranges_sha256": hashlib.sha256(samples[:20].tobytes()).hexdigest(),
    }


if __name__ == "__main__":
    results = []
    for depth, range_stddev in [
        (0, 0),
        (0.02, 0),
        (0.05, 0),
        (0.02, 0.02),
        (0.02, 0.05),
        (0.02, 0.02),
    ]:
        result = measure(depth, range_stddev)
        for sensor in ("depth", "range"):
            expected = result[f"{sensor}_stddev_m"]
            measured = result[f"measured_{sensor}_stddev_m"]
            if not np.isfinite(measured) or (
                abs(measured - expected) > max(0.0001, 0.25 * expected)
            ):
                raise RuntimeError(
                    f"{sensor} noise outside calibration tolerance: {result}"
                )
        results.append(result)
        print(json.dumps(result), flush=True)
        Path("/workspace/docs/measurements/sensor-noise.json").write_text(
            json.dumps(results, indent=2) + "\n"
        )
