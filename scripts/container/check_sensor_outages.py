"""Record real consumer streams and PX4 estimator telemetry during a seeded course."""

import argparse
import json
import math
import os
import re
import subprocess
import threading
import time
from pathlib import Path

import rclpy
from gz.msgs10.laserscan_pb2 import LaserScan
from gz.transport13 import Node as GazeboNode
from obstacle_course import stop_process
from rcl_interfaces.msg import Log
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import PointCloud2
from sensor_outages import outage_plan

TOPICS = (
    "distance_sensor",
    "estimator_status_flags",
    "estimator_aid_src_rng_hgt",
    "estimator_aid_src_baro_hgt",
    "estimator_aid_src_gnss_hgt",
    "vehicle_local_position",
)


def fields(text):
    result = {}
    for line in text.splitlines():
        match = re.match(r"\s+(\w+): (\S+)", line)
        if match:
            key, value = match.groups()
            if key not in {
                "timestamp",
                "timestamp_sample",
                "time_last_fuse",
                "fused",
                "innovation_rejected",
                "cs_rng_hgt",
                "cs_baro_hgt",
                "cs_gps_hgt",
                "cs_in_air",
                "cs_rng_stuck",
                "z",
                "z_valid",
                "v_z_valid",
                "dead_reckoning",
                "current_distance",
                "orientation",
            }:
                continue
            if value in ("True", "False"):
                value = value == "True"
            else:
                try:
                    number = float(value)
                    value = number if math.isfinite(number) else value
                except ValueError:
                    pass
            result[key] = value
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--course-report", type=Path, required=True)
    parser.add_argument(
        "--attach", action="store_true", help="observe an already running course"
    )
    args = parser.parse_args()
    env = dict(os.environ)
    env.setdefault("SIM_NOISE_SEED", "24")
    env.setdefault("SIM_RANGE_OUTAGE_S", "4")
    env.setdefault("SIM_DEPTH_OUTAGE_S", "4")
    plan = outage_plan(env)
    if set(plan) != {"range", "depth"}:
        parser.error("this combined-stream check requires both outages enabled")
    data = {
        "plan": plan,
        "seed": int(env["SIM_NOISE_SEED"]),
        "range_stamps": [],
        "depth_clouds": [],
        "stale_depth_sim_s": [],
        "px4": [],
    }
    sim_time = 0.0
    rclpy.init()
    node = rclpy.create_node("check_sensor_outages")
    gazebo = GazeboNode()
    range_topic = "/world/obstacle_course/model/x500_depth_range_0/link/lidar_sensor_link/sensor/lidar/scan"

    def scan(message):
        data["range_stamps"].append(
            message.header.stamp.sec + message.header.stamp.nsec * 1e-9
        )

    def clock(message):
        nonlocal sim_time
        sim_time = message.clock.sec + message.clock.nanosec * 1e-9

    def cloud(message):
        data["depth_clouds"].append(
            {
                "stamp": message.header.stamp.sec + message.header.stamp.nanosec * 1e-9,
                "points": message.width,
            }
        )

    def log(message):
        if (
            message.name == "swathline_mission_node"
            and message.msg == "Avoidance hold sample: stale_depth"
        ):
            data["stale_depth_sim_s"].append(sim_time)

    assert gazebo.subscribe(LaserScan, range_topic, scan)
    node.create_subscription(Clock, "/clock", clock, qos_profile_sensor_data)
    node.create_subscription(
        PointCloud2, "/camera/depth/obstacles", cloud, qos_profile_sensor_data
    )
    node.create_subscription(Log, "/rosout", log, 100)
    done = threading.Event()
    px4 = Path("/opt/PX4-Autopilot/build/px4_sitl_default/bin/px4-listener")

    def snapshots():
        previous = -1
        while not done.wait(0.1):
            current = int(sim_time)
            if current < 10 or current == previous:
                continue
            previous = current
            snapshot = {"sim_s": sim_time}
            for topic in TOPICS:
                result = subprocess.run(
                    [px4, topic, "-n", "1"],
                    capture_output=True,
                    text=True,
                    timeout=5,
                    check=False,
                )
                snapshot[topic] = fields(result.stdout)
            data["px4"].append(snapshot)

    worker = threading.Thread(target=snapshots)
    worker.start()
    process = None
    try:
        if not args.attach:
            process = subprocess.Popen(
                [
                    "python3",
                    "-u",
                    "/workspace/scripts/container/obstacle_course.py",
                    "--report",
                    str(args.course_report),
                ],
                env=env,
                start_new_session=True,
            )
        deadline = time.monotonic() + 400
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            if process is not None and process.poll() is not None:
                break
            if args.attach and sim_time > plan["depth"]["planned_end_sim_s"] + 15:
                break
    finally:
        if process is not None:
            stop_process(process)
        done.set()
        worker.join()
        gazebo.unsubscribe(range_topic)
        node.destroy_node()
        rclpy.shutdown()
        args.output.write_text(json.dumps(data, indent=2, allow_nan=False) + "\n")
    if process is not None and process.returncode:
        raise RuntimeError(
            f"course failed ({process.returncode}); evidence saved to {args.output}"
        )
    stamps = {
        "range": data["range_stamps"],
        "depth": [c["stamp"] for c in data["depth_clouds"]],
    }
    for sensor, window in plan.items():
        start, end = window["planned_start_sim_s"], window["planned_end_sim_s"]
        assert any(t < start for t in stamps[sensor]), f"no {sensor} before outage"
        assert not any(start <= t < end for t in stamps[sensor]), (
            f"fresh {sensor} during outage"
        )
        assert any(end <= t < end + 2 for t in stamps[sensor]), (
            f"{sensor} failed to resume"
        )
        other = "depth" if sensor == "range" else "range"
        assert any(start <= t < end for t in stamps[other]), f"{other} also interrupted"
    depth = plan["depth"]
    assert any(
        depth["planned_start_sim_s"] < t < depth["planned_end_sim_s"]
        for t in data["stale_depth_sim_s"]
    ), "no MarginNav stale-depth hold"
    start = plan["range"]["planned_start_sim_s"]
    end = plan["range"]["planned_end_sim_s"]

    def fresh(snapshot, topic):
        now = snapshot["vehicle_local_position"].get("timestamp", 0)
        stamp = snapshot[topic].get("timestamp", -1e9)
        return 0 <= now - stamp < 1_000_000

    def range_fused(snapshot):
        aid = snapshot["estimator_aid_src_rng_hgt"]
        now = snapshot["vehicle_local_position"].get("timestamp", 0)
        return (
            snapshot["estimator_status_flags"].get("cs_rng_hgt") is True
            and aid.get("fused") is True
            and fresh(snapshot, "distance_sensor")
            and 0 <= now - aid.get("time_last_fuse", -1e9) < 1_000_000
        )

    def fallback(snapshot):
        position = snapshot["vehicle_local_position"]
        return (
            snapshot["estimator_status_flags"].get("cs_rng_hgt") is False
            and not fresh(snapshot, "distance_sensor")
            and position.get("z_valid") is True
            and position.get("v_z_valid") is True
            and position.get("dead_reckoning") is False
            and all(
                snapshot[t].get("fused") is True
                and fresh(snapshot, t)
                and 0
                <= position["timestamp"] - snapshot[t].get("time_last_fuse", -1e9)
                < 1_000_000
                for t in ("estimator_aid_src_baro_hgt", "estimator_aid_src_gnss_hgt")
            )
        )

    assert any(s["sim_s"] < start and range_fused(s) for s in data["px4"]), (
        "no initial range height fusion"
    )
    assert any(start < s["sim_s"] < end and fallback(s) for s in data["px4"]), (
        "no estimator fallback proof"
    )
    assert any(s["sim_s"] > end and range_fused(s) for s in data["px4"]), (
        "no estimator range height recovery"
    )
    print(
        f"Consumer gaps, independent windows, fresh resumption, stale-depth hold and PX4 fallback/recovery verified: {args.output}"
    )


if __name__ == "__main__":
    main()
