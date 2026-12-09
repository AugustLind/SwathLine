"""Seeded native Gazebo stream outages; zero durations leave stock topics intact."""

import json
import math
import os
import random
import signal
import threading
from pathlib import Path


def outage_plan(env):
    durations = {}
    for sensor in ("range", "depth"):
        value = float(env.get(f"SIM_{sensor.upper()}_OUTAGE_S", "0"))
        if not math.isfinite(value) or value < 0:
            raise ValueError("outage durations must be finite and nonnegative")
        durations[sensor] = value
    if not any(durations.values()):
        return {}
    seed = env.get("SIM_NOISE_SEED", "")
    if not seed.isascii() or not seed.isdecimal() or int(seed) > 2**32 - 1:
        raise ValueError("outages require SIM_NOISE_SEED (unsigned 32-bit integer)")
    rng = random.Random(int(seed))
    start = 18 + rng.uniform(0, 3)
    starts = {
        "range": start,
        "depth": start + durations["range"] + 6 + rng.uniform(0, 3),
    }
    plan = {
        sensor: {
            "duration_s": duration,
            "planned_start_sim_s": starts[sensor],
            "planned_end_sim_s": starts[sensor] + duration,
        }
        for sensor, duration in durations.items()
        if duration
    }
    if any(not math.isfinite(window["planned_end_sim_s"]) for window in plan.values()):
        raise ValueError("outage windows exceed finite simulation time")
    return plan


class StreamOutage:
    """Gate by measurement time; never buffer or replay suppressed measurements."""

    def __init__(self, window):
        self.record = dict(
            window,
            actual_start_sim_s=None,
            actual_end_sim_s=None,
            last_before_sim_s=None,
            suppressed_samples=0,
        )

    def forward(self, stamp):
        record = self.record
        if stamp < record["planned_start_sim_s"]:
            record["last_before_sim_s"] = stamp
            return True
        if stamp < record["planned_end_sim_s"]:
            if record["actual_start_sim_s"] is None:
                record["actual_start_sim_s"] = stamp
            record["suppressed_samples"] += 1
            return False
        if (
            record["actual_start_sim_s"] is not None
            and record["actual_end_sim_s"] is None
        ):
            record["actual_end_sim_s"] = stamp
        return True


def main():
    # Keep planning and gating importable without Gazebo (unit tests / report setup).
    from gz.msgs10.camera_info_pb2 import CameraInfo
    from gz.msgs10.image_pb2 import Image
    from gz.msgs10.laserscan_pb2 import LaserScan
    from gz.transport13 import Node

    env = os.environ
    plan = outage_plan(env)
    node = Node()
    lock = threading.Lock()
    gates = {name: StreamOutage(window) for name, window in plan.items()}
    report = Path(env["SIM_OUTAGE_REPORT"])
    world = env["PX4_GZ_WORLD"]
    topics = {
        "range": f"/world/{world}/model/x500_depth_range_0/link/lidar_sensor_link/sensor/lidar/scan",
        "depth": "/depth_camera",
    }
    publishers = {}
    callbacks = []
    finished = threading.Event()
    publish_failed = threading.Event()

    def save():
        temporary = report.with_suffix(".tmp")
        temporary.write_text(
            json.dumps(
                {
                    "seed": int(env["SIM_NOISE_SEED"]),
                    "time_basis": "Gazebo measurement header, seconds since simulation start",
                    "sensors": {name: gate.record for name, gate in gates.items()},
                },
                indent=2,
            )
            + "\n"
        )
        temporary.replace(report)

    def callback(sensor):
        def receive(message):
            stamp = message.header.stamp.sec + message.header.stamp.nsec * 1e-9
            with lock:
                gate = gates[sensor]
                before = (
                    gate.record["actual_start_sim_s"],
                    gate.record["actual_end_sim_s"],
                )
                if gate.forward(stamp) and not publishers[sensor].publish(message):
                    publish_failed.set()
                    finished.set()
                    return
                after = (
                    gate.record["actual_start_sim_s"],
                    gate.record["actual_end_sim_s"],
                )
                if before != after:
                    save()
                    print(
                        f"{sensor} outage transition at sim {stamp:.6f}s: {after}",
                        flush=True,
                    )

        return receive

    save()
    if "depth" in gates:
        # Harmonic derives this metadata topic from the image topic. Preserve
        # calibration stamps so the existing exact-time ROS synchronizer works.
        info_publisher = node.advertise("/camera_info", CameraInfo)

        def calibration(message):
            if not info_publisher.publish(message):
                publish_failed.set()
                finished.set()

        callbacks.append(calibration)
        if not node.subscribe(CameraInfo, "/swathline/raw/camera_info", calibration):
            raise RuntimeError("could not subscribe to depth calibration")
    for sensor in gates:
        message_type = LaserScan if sensor == "range" else Image
        publishers[sensor] = node.advertise(topics[sensor], message_type)
        receive = callback(sensor)
        callbacks.append(receive)
        if not node.subscribe(message_type, f"/swathline/raw/{sensor}", receive):
            raise RuntimeError(f"could not subscribe to raw {sensor}")
    signal.signal(signal.SIGTERM, lambda *_: finished.set())
    signal.signal(signal.SIGINT, lambda *_: finished.set())
    print(f"Sensor outage report: {report}", flush=True)
    finished.wait()
    for sensor in gates:
        node.unsubscribe(f"/swathline/raw/{sensor}")
    if "depth" in gates:
        node.unsubscribe("/swathline/raw/camera_info")
    with lock:
        save()
    if publish_failed.is_set():
        raise RuntimeError("could not publish sensor measurement")


if __name__ == "__main__":
    main()
