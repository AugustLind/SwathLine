"""Validate a seeded SITL profile and create temporary x500 SDF overlays."""

import argparse
import math
import xml.etree.ElementTree as ET
from pathlib import Path

from sensor_outages import outage_plan


def standard_deviation(value):
    result = float(value)
    if not math.isfinite(result) or result < 0:
        raise argparse.ArgumentTypeError(
            "expected a finite, nonnegative standard deviation"
        )
    return result


def child(parent, tag):
    element = parent.find(tag)
    return ET.SubElement(parent, tag) if element is None else element


def set_noise(parent, stddev, *, camera=False):
    noise = child(parent, "noise")
    if camera:
        child(noise, "type").text = "gaussian"
    else:
        noise.set("type", "gaussian")
    child(noise, "mean").text = "0"
    child(noise, "stddev").text = str(stddev)


def required_element(root, path):
    element = root.find(path)
    if element is None:
        raise ValueError(f"missing SDF element: {path}")
    return element


def update_models(
    stock_models,
    overlay,
    depth,
    gyro,
    accel,
    gps,
    range_stddev,
    project_models,
    outages=None,
):
    def load(name):
        source = project_models if name == "x500_depth_range" else stock_models
        return ET.parse(source / name / "model.sdf")

    def save(name, tree):
        source = (project_models if name == "x500_depth_range" else stock_models) / name
        destination = overlay / name
        destination.mkdir()
        for asset in source.iterdir():
            if asset.name != "model.sdf":
                (destination / asset.name).symlink_to(asset.resolve())
        tree.write(destination / "model.sdf", encoding="utf-8", xml_declaration=True)

    tree = load("x500_depth_range")
    outages = outages or {}
    if "range" in outages:
        child(
            required_element(tree, ".//sensor[@name='lidar']"), "topic"
        ).text = "/swathline/raw/range"
    ray = required_element(tree, ".//sensor[@name='lidar']/ray")
    set_noise(ray, range_stddev)
    save("x500_depth_range", tree)

    if depth or "depth" in outages:
        tree = load("OakD-Lite")
        if "depth" in outages:
            child(
                required_element(tree, ".//sensor[@name='StereoOV7251']"), "topic"
            ).text = "/swathline/raw/depth"
        camera = required_element(tree, ".//sensor[@name='StereoOV7251']/camera")
        if depth:
            set_noise(camera, depth, camera=True)
        save("OakD-Lite", tree)

    if gyro or accel or gps:
        tree = load("x500_base")
        if gyro or accel:
            imu = required_element(tree, ".//sensor[@name='imu_sensor']/imu")
            for measurement, stddev in (
                ("angular_velocity", gyro),
                ("linear_acceleration", accel),
            ):
                if stddev:
                    for axis in "xyz":
                        set_noise(
                            required_element(imu, f"{measurement}/{axis}"), stddev
                        )
        if gps:
            sensor = required_element(tree, ".//sensor[@name='navsat_sensor']")
            position = child(child(sensor, "navsat"), "position_sensing")
            for direction in ("horizontal", "vertical"):
                set_noise(child(position, direction), gps)
        save("x500_base", tree)


def main():
    import os

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("stock_models", type=Path)
    parser.add_argument("overlay", type=Path)
    parser.add_argument("seed")
    parser.add_argument("project_models", type=Path)
    for argument in ("depth", "gyro", "accel", "gps", "range_stddev"):
        parser.add_argument(argument, type=standard_deviation)
    args = parser.parse_args()
    if (
        not args.seed.isascii()
        or not args.seed.isdecimal()
        or int(args.seed) > 2**32 - 1
    ):
        parser.error("SIM_NOISE_SEED must be an unsigned 32-bit integer")
    try:
        update_models(
            args.stock_models,
            args.overlay,
            args.depth,
            args.gyro,
            args.accel,
            args.gps,
            args.range_stddev,
            args.project_models,
            outage_plan(os.environ),
        )
    except (OSError, ValueError, ET.ParseError) as error:
        parser.error(str(error))


if __name__ == "__main__":
    main()
