"""Measurements for the recorded obstacle course."""

import json
import math
import re
from threading import Lock
from xml.etree import ElementTree

from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GazeboNode
from rcl_interfaces.msg import Log
from sensor_outages import outage_plan

PLAN = re.compile(r"^Avoidance (advance|hold): .* planning=([\d.]+)ms$")


class CourseMeasurements:
    def __init__(self, root, scenario, env, timeout, params_file, nav_dll_act):
        world_file = root / "config/sim/worlds" / f"{scenario['world']}.sdf"
        model = ElementTree.parse(world_file).find(
            "./world/model[@name='obstacle_block_1']"
        )
        x, y, z, roll, pitch, yaw = map(float, model.findtext("pose").split())
        if (roll, pitch, yaw) != (0, 0, 0):
            raise ValueError("The first obstacle must be an axis-aligned box")
        self.center = (x, y, z)
        self.size = tuple(
            map(float, model.findtext("link/collision/geometry/box/size").split())
        )
        self.pose_topic = f"/world/{scenario['world']}/dynamic_pose/info"
        self.vehicle = "x500_depth_range_0"
        self.config = {
            "scenario": scenario,
            "ros_parameters": params_file.read_text(),
            "sim_environment": (root / "config/sim/sim.env").read_text(),
            "headless": env.get("HEADLESS", "1"),
            "timeout_s": timeout,
            "nav_dll_act": nav_dll_act,
            "depth_stddev_m": float(env["SIM_DEPTH_STDDEV"]),
            "range_stddev_m": float(env["SIM_RANGE_STDDEV"]),
            "noise_seed": int(env["SIM_NOISE_SEED"]),
            "sensor_outages": outage_plan(env),
            "clearance_reference": {
                "vehicle_model_origin": self.vehicle,
                "obstacle": "obstacle_block_1",
                "center_enu_m": self.center,
                "box_size_m": self.size,
            },
        }
        noise_overrides = {
            name: env[name]
            for name in ("SIM_GYRO_STDDEV", "SIM_ACCEL_STDDEV", "SIM_GPS_STDDEV")
            if env.get(name)
        }
        if noise_overrides:
            self.config["sim_noise_overrides"] = noise_overrides
        self.pose_lock = Lock()
        self.minimum_clearance = None
        self.pose_samples = 0
        self.latencies = []
        self.holds = {}
        self.previous_hold = None
        self.outages = None

    def subscribe(self, node, mission_logger, cleanup):
        gazebo = GazeboNode()
        if not gazebo.subscribe(Pose_V, self.pose_topic, self.on_pose):
            raise RuntimeError(f"could not subscribe to {self.pose_topic}")
        cleanup.callback(gazebo.unsubscribe, self.pose_topic)
        node.create_subscription(
            Log,
            "/rosout",
            lambda message: (
                self.on_log(message.msg) if message.name == mission_logger else None
            ),
            100,
        )

    def on_pose(self, message):
        for pose in message.pose:
            if pose.name != self.vehicle:
                continue
            point = pose.position
            clearance = math.hypot(
                *(
                    max(abs(value - center) - size / 2, 0)
                    for value, center, size in zip(
                        (point.x, point.y, point.z), self.center, self.size
                    )
                )
            )
            with self.pose_lock:
                if self.minimum_clearance is None or clearance < self.minimum_clearance:
                    self.minimum_clearance = clearance
                self.pose_samples += 1

    def on_log(self, message):
        plan = PLAN.fullmatch(message)
        if plan:
            status, latency = plan.groups()
            self.latencies.append(float(latency))
            reason = "planner" if status == "hold" else None
        elif message.startswith("Avoidance hold sample: "):
            reason = message.removeprefix("Avoidance hold sample: ")
        else:
            return

        if reason is not None and reason != self.previous_hold:
            self.holds[reason] = self.holds.get(reason, 0) + 1
        self.previous_hold = reason

    def finalize_report(self, outcome, error):
        ordered = sorted(self.latencies)
        with self.pose_lock:
            minimum_clearance = self.minimum_clearance
            pose_samples = self.pose_samples
        if (
            outcome == "completed"
            and error is None
            and (not pose_samples or not ordered)
        ):
            error = "missing Gazebo poses or planner timing samples"
        report = (
            json.dumps(
                {
                    "configuration": self.config,
                    "sensor_outages": self.outages,
                    "mission_outcome": outcome,
                    "error": error,
                    "minimum_sampled_clearance_m": minimum_clearance,
                    "pose_samples": pose_samples,
                    "hold_events": self.holds,
                    "planning_samples": len(ordered),
                    "planning_p95_ms": ordered[math.ceil(0.95 * len(ordered)) - 1]
                    if ordered
                    else None,
                },
                indent=2,
                allow_nan=False,
            )
            + "\n"
        )
        return report, error
