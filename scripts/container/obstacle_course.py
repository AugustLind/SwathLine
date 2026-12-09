"""Run the recorded obstacle course in a dedicated PX4 SITL session."""

import argparse
import json
import os
import signal
import subprocess
import sys
import time
from contextlib import ExitStack
from pathlib import Path
from tempfile import TemporaryDirectory

import rclpy
import yaml
from geometry_msgs.msg import Point
from px4_msgs.msg import VehicleStatus
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Bool
from swathline_interfaces.srv import StartSearch

ROOT = Path("/workspace")
MISSION = "/swathline_mission_node"
PARAMS_FILE = ROOT / "config/ros/obstacle-course.yaml"
NAV_DLL_ACT = 0


def stop_process(process):
    try:
        os.killpg(process.pid, signal.SIGTERM)
        process.wait(timeout=10)
    except ProcessLookupError:
        pass
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGKILL)
        process.wait()


def run_course(node, processes, scenario, timeout):
    result = None
    status = None

    def on_result(message):
        nonlocal result
        result = message.data

    def on_status(message):
        nonlocal status
        status = message

    def ready():
        return (
            status.arming_state == VehicleStatus.ARMING_STATE_DISARMED
            and status.pre_flight_checks_pass
            and not status.failsafe
        )

    node.create_subscription(Bool, f"{MISSION}/search_result", on_result, 10)
    node.create_subscription(
        VehicleStatus, "/fmu/out/vehicle_status_v1", on_status, qos_profile_sensor_data
    )
    client = node.create_client(StartSearch, f"{MISSION}/start_search")
    request = StartSearch.Request(
        corners=[Point(**corner) for corner in scenario["corners"]],
        swath_width=scenario["swath_width"],
        altitude=scenario["altitude"],
    )
    deadline = time.monotonic() + timeout

    def wait_until(condition, phase):
        while True:
            for process in processes:
                if process.poll() is not None:
                    raise RuntimeError(
                        f"{process.args[0]} exited ({process.returncode})"
                    )
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise RuntimeError(f"timed out {phase}")
            if condition():
                return
            rclpy.spin_once(node, timeout_sec=min(remaining, 0.1))

    wait_until(lambda: status is not None, "waiting for PX4 telemetry")
    # PX4 applies the airframe defaults before starting DDS. Configure the
    # simulator-only run here so it can arm without a ground station.
    px4_root = Path(os.environ.get("PX4_AUTOPILOT_DIR", "/opt/PX4-Autopilot"))
    subprocess.run(
        [
            px4_root / "build/px4_sitl_default/bin/px4-param",
            "set",
            "NAV_DLL_ACT",
            str(NAV_DLL_ACT),
        ],
        check=True,
        timeout=max(0, deadline - time.monotonic()),
    )
    wait_until(
        lambda: (
            ready()
            and client.service_is_ready()
            and node.count_publishers(f"{MISSION}/search_result") == 1
        ),
        "waiting for PX4 and the mission node",
    )
    future = client.call_async(request)
    wait_until(future.done, "waiting for mission acceptance")
    response = future.result()
    if not response.accepted:
        raise RuntimeError(f"mission rejected: {response.message}")
    wait_until(lambda: result is not None, "waiting for the mission result")
    if not result:
        raise RuntimeError("mission aborted")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--scenario",
        choices=("obstacle-course", "survey-course"),
        default="obstacle-course",
    )
    parser.add_argument("--timeout", type=int, default=None, metavar="SECONDS")
    parser.add_argument(
        "--report",
        type=Path,
        metavar="PATH",
        help="save a JSON report to a new file in the mounted workspace",
    )
    args = parser.parse_args()
    if args.timeout is None:
        args.timeout = 900 if args.scenario == "survey-course" else 360
    if args.timeout <= 0:
        parser.error("--timeout must be positive")

    scenario = yaml.safe_load(
        (ROOT / f"config/scenarios/{args.scenario}.yaml").read_text()
    )
    params_file = ROOT / f"config/ros/{args.scenario}.yaml"
    env = os.environ.copy()
    env.update(PX4_GZ_WORLD=scenario["world"])
    env.setdefault("SIM_NOISE_SEED", str(scenario["seed"]))
    env.setdefault("SIM_DEPTH_STDDEV", "0")
    resolved = subprocess.check_output(
        ["bash", "-c", "set -a; source /workspace/config/sim/sim.env; env -0"],
        env=env,
    )
    env.update(entry.split("=", 1) for entry in resolved.decode().split("\0") if entry)
    from sensor_outages import outage_plan

    try:
        outage_plan(env)
    except ValueError as error:
        parser.error(str(error))
    scripts = ROOT / "scripts/container"

    if args.scenario == "survey-course" and args.report is None:
        report_dir = ROOT / "log/survey-course"
        report_dir.mkdir(parents=True, exist_ok=True)
        args.report = report_dir / f"{time.time_ns()}.json"
        print(f"Run report: {args.report}", flush=True)

    outcome = "unsuccessful"
    error_message = None
    report_error = None
    measurements = None
    try:
        with ExitStack() as output:
            if args.report:
                from course_measurements import CourseMeasurements

                measurements = CourseMeasurements(
                    ROOT, scenario, env, args.timeout, params_file, NAV_DLL_ACT
                )
                report = output.enter_context(args.report.open("x"))
            try:
                run_session(
                    scenario, env, scripts, args.timeout, measurements, params_file
                )
                outcome = "completed"
            except (
                RuntimeError,
                OSError,
                subprocess.SubprocessError,
                KeyboardInterrupt,
                ExternalShutdownException,
            ) as error:
                error_message = str(error) or "interrupted"
                raise
            finally:
                if measurements:
                    report_contents, report_error = measurements.finalize_report(
                        outcome, error_message
                    )
                    report.write(report_contents)
            if report_error is not None:
                raise RuntimeError(report_error)
    except (
        ValueError,
        RuntimeError,
        OSError,
        subprocess.SubprocessError,
        KeyboardInterrupt,
        ExternalShutdownException,
    ) as error:
        print(
            f"Obstacle course unsuccessful: {str(error) or 'interrupted'}",
            file=sys.stderr,
        )
        return 1

    print("Obstacle course successful: coverage completed, landed and disarmed.")
    return 0


def run_session(scenario, env, scripts, timeout, measurements, params_file=PARAMS_FILE):
    with ExitStack() as cleanup:
        # Keep the independent SITL run and its PX4 parameters out of the
        # workspace used by the interactive simulator.
        env["PX4_SIM_WORK_DIR"] = cleanup.enter_context(TemporaryDirectory())
        env["SIM_OUTAGE_REPORT"] = str(Path(env["PX4_SIM_WORK_DIR"]) / "outages.json")
        if measurements:

            def collect_outages():
                report = Path(env["SIM_OUTAGE_REPORT"])
                if report.exists():
                    measurements.outages = json.loads(report.read_text())

            cleanup.callback(collect_outages)
        rclpy.init()
        cleanup.callback(rclpy.try_shutdown)
        node = rclpy.create_node("swathline_obstacle_course")
        cleanup.callback(node.destroy_node)
        commands = [
            [str(scripts / "sim_launch.sh")],
            [
                str(scripts / "swathline_launch.sh"),
                f"params_file:={params_file}",
            ],
        ]
        if measurements:
            measurements.subscribe(node, MISSION.lstrip("/"), cleanup)
            commands[1].append(f"log_level:={MISSION.lstrip('/')}:=debug")
        processes = []
        for command in commands:
            process = subprocess.Popen(command, env=env, start_new_session=True)
            processes.append(process)
            cleanup.callback(stop_process, process)
        run_course(node, processes, scenario, timeout)


if __name__ == "__main__":
    sys.exit(main())
