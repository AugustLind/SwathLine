"""Measurements for the recorded obstacle course."""

import json
import math
import re
from threading import Lock
from xml.etree import ElementTree

from gz.msgs10.contacts_pb2 import Contacts
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GazeboNode
from rcl_interfaces.msg import Log
from sensor_outages import outage_plan

PLAN = re.compile(r"^Avoidance (advance|hold): .* planning=([\d.]+)ms$")


class CourseMeasurements:
    def __init__(self, root, scenario, env, timeout, params_file, nav_dll_act):
        world_file = root / "config/sim/worlds" / f"{scenario['world']}.sdf"
        self.obstacles = []
        for model in ElementTree.parse(world_file).findall("./world/model"):
            if not model.get("name", "").startswith("obstacle_"):
                continue
            pose = tuple(map(float, model.findtext("pose").split()))
            if pose[3:5] != (0, 0):
                raise ValueError("Obstacle roll and pitch must be zero")
            geometry = model.find("link/collision/geometry")
            box = geometry.find("box")
            cylinder = geometry.find("cylinder")
            if box is not None:
                shape = {"box_size_m": tuple(map(float, box.findtext("size").split()))}
            elif cylinder is not None:
                shape = {
                    "radius_m": float(cylinder.findtext("radius")),
                    "length_m": float(cylinder.findtext("length")),
                }
            else:
                raise ValueError("Unsupported obstacle geometry")
            self.obstacles.append(
                {"name": model.get("name"), "pose_enu": pose, **shape}
            )
        if not self.obstacles:
            raise ValueError("Course has no obstacle geometry")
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
                "obstacles": self.obstacles,
                "metric": "sampled model-origin distance to collision geometry",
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
        self.obstacle_minima = {}
        self.trace = []
        self.last_trace_time = None
        self.mission_events = []
        self.contacts = []
        self.latencies = []
        self.holds = {}
        self.previous_hold = None
        self.outages = None

    def subscribe(self, node, mission_logger, cleanup):
        gazebo = GazeboNode()
        if not gazebo.subscribe(Pose_V, self.pose_topic, self.on_pose):
            raise RuntimeError(f"could not subscribe to {self.pose_topic}")
        cleanup.callback(gazebo.unsubscribe, self.pose_topic)
        if self.config["scenario"]["world"] == "survey_course":
            for obstacle in self.obstacles:
                topic = (
                    f"/world/{self.config['scenario']['world']}/model/{obstacle['name']}"
                    "/link/link/sensor/contact/contact"
                )
                if not gazebo.subscribe(Contacts, topic, self.on_contacts):
                    raise RuntimeError(f"could not subscribe to {topic}")
                cleanup.callback(gazebo.unsubscribe, topic)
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
            position = (point.x, point.y, point.z)
            stamp = message.header.stamp.sec + message.header.stamp.nsec / 1e9
            distances = [
                (obstacle["name"], obstacle_distance(position, obstacle))
                for obstacle in self.obstacles
            ]
            with self.pose_lock:
                clearance = min(distance for _, distance in distances)
                if self.minimum_clearance is None or clearance < self.minimum_clearance:
                    self.minimum_clearance = clearance
                for name, distance in distances:
                    previous = self.obstacle_minima.get(name)
                    if previous is None or distance < previous["clearance_m"]:
                        self.obstacle_minima[name] = {
                            "clearance_m": distance,
                            "time_s": stamp,
                            "position_enu_m": position,
                        }
                self.pose_samples += 1
                if self.last_trace_time is None or stamp - self.last_trace_time >= 0.5:
                    self.trace.append({"time_s": stamp, "position_enu_m": position})
                    self.last_trace_time = stamp

    def on_contacts(self, message):
        with self.pose_lock:
            for contact in message.contact:
                self.contacts.append(
                    {
                        "collision1": str(contact.collision1),
                        "collision2": str(contact.collision2),
                    }
                )

    def on_log(self, message):
        if message.startswith(
            (
                "Search path generated:",
                "Completed segment ",
                "Search complete.",
                "Landed and disarmed.",
            )
        ):
            self.mission_events.append(message)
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
        if self.contacts and error is None:
            error = "Gazebo reported obstacle contacts"
        report = (
            json.dumps(
                {
                    "configuration": self.config,
                    "sensor_outages": self.outages,
                    "mission_outcome": outcome,
                    "successful": outcome == "completed" and error is None,
                    "error": error,
                    "minimum_sampled_clearance_m": minimum_clearance,
                    "pose_samples": pose_samples,
                    "obstacle_minima": self.obstacle_minima,
                    "trajectory_2hz": self.trace,
                    "mission_events": self.mission_events,
                    "obstacle_contacts": self.contacts,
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


def obstacle_distance(position, obstacle):
    """Distance from a world point to an upright box or cylinder's solid volume."""
    x, y, z, _, _, yaw = obstacle["pose_enu"]
    dx, dy, dz = (value - center for value, center in zip(position, (x, y, z)))
    local = (
        math.cos(yaw) * dx + math.sin(yaw) * dy,
        -math.sin(yaw) * dx + math.cos(yaw) * dy,
        dz,
    )
    if "box_size_m" in obstacle:
        return math.hypot(
            *(
                max(abs(value) - size / 2, 0)
                for value, size in zip(local, obstacle["box_size_m"])
            )
        )
    return math.hypot(
        max(math.hypot(dx, dy) - obstacle["radius_m"], 0),
        max(abs(dz) - obstacle["length_m"] / 2, 0),
    )
