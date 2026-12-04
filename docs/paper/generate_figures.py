"""Regenerate the offline results CSV and figures with Python, Matplotlib and g++."""

import csv
import io
import subprocess
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Circle, Polygon

PAPER = Path(__file__).resolve().parent
PLANNER = PAPER.parents[1] / "src/ros/margin_nav"
BLUE = "#2166ac"
ORANGE = "#b44c19"

# Keep the entire planning path shared. Replace only the final comparison in a
# temporary source copy so even equal-progress ties follow the baseline rule.
PREFERENCE = """candidate.progress >= progress_fraction * best_progress &&
        (best == nullptr || std::tie(candidate.braking_reserve_squared, candidate.progress) >
                                std::tie(best->braking_reserve_squared, best->progress))"""
BASELINE = "best == nullptr || candidate.progress > best->progress"


def run_sweep():
    source = PLANNER / "src/local_planner.cpp"
    code = source.read_text()
    if code.count(PREFERENCE) != 1:
        raise RuntimeError("Review the offline baseline against the changed selector")

    with tempfile.TemporaryDirectory() as scratch:
        baseline = Path(scratch) / "baseline.cpp"
        baseline.write_text(code.replace(PREFERENCE, BASELINE))
        rows = {}
        for name, implementation in (("progress", baseline), ("preference", source)):
            binary = Path(scratch) / name
            subprocess.run(
                [
                    "g++",
                    "-std=c++17",
                    "-O2",
                    "-I",
                    str(PLANNER / "include"),
                    str(PAPER / "fixture_sweep.cpp"),
                    str(implementation),
                    "-o",
                    str(binary),
                ],
                check=True,
            )
            data = subprocess.check_output([str(binary)], text=True)
            rows[name] = list(csv.DictReader(io.StringIO(data)))
    return rows


def save(fig, name):
    fig.savefig(PAPER / "figures" / f"{name}.pdf", metadata={"CreationDate": None})
    plt.close(fig)


def fixture_figure(baseline, preference):
    fig, (ax, profile) = plt.subplots(1, 2, figsize=(7.0, 2.25), layout="constrained")
    point = (6, 0.9)
    ax.add_patch(Circle(point, 0.75, color="#888888", alpha=0.18))
    ax.scatter(*point, marker="x", color="black", s=28, zorder=4)
    for row, color, label in (
        (baseline, BLUE, "Progress only"),
        (preference, ORANGE, "Braking preference"),
    ):
        bx, by, sx, sy = (
            float(row[key])
            for key in ("brake_north_m", "brake_east_m", "stop_north_m", "stop_east_m")
        )
        ax.plot([0, bx], [0, by], color=color, linestyle="--")
        ax.plot([bx, sx], [by, sy], color=color, linewidth=2, label=label)
        ax.scatter(sx, sy, color=color, s=13)
    ax.annotate(
        "Target at 20 m",
        (8.0, 0),
        (7.8, -0.9),
        ha="right",
        arrowprops={"arrowstyle": "->", "lw": 0.8},
    )
    ax.set(
        xlabel="North (m)",
        ylabel="East (m)",
        xlim=(-0.2, 8.2),
        ylim=(-2.3, 1.8),
        aspect="equal",
    )
    ax.set_title("(a) Horizontal paths")
    ax.legend(loc="upper left", frameon=False)

    # Both fixture maneuvers start at rest. Recover speed from the returned
    # braking segment length using the default acceleration bound.
    for row, color, style in ((baseline, BLUE, "-"), (preference, ORANGE, "--")):
        dx = float(row["stop_north_m"]) - float(row["brake_north_m"])
        dy = float(row["stop_east_m"]) - float(row["brake_east_m"])
        speed = np.sqrt(2 * 2.0 * np.hypot(dx, dy))
        ramp = speed / 2.0
        profile.plot(
            [0, ramp, ramp + 1, 2 * ramp + 1],
            [0, speed, speed, 0],
            color=color,
            linestyle=style,
            linewidth=1.6,
        )
    for name, start, end in (("Steer", 0, 1.5), ("Coast", 1.5, 2.5), ("Brake", 2.5, 4)):
        profile.axvspan(
            start, end, color="#4d677a", alpha=0.10 if name != "Coast" else 0.04
        )
        profile.text((start + end) / 2, 3.25, name, ha="center")
    profile.set(
        xlabel="Modeled time (s)",
        ylabel="Speed (m/s)",
        title="(b) Speed profiles",
        xlim=(0, 4),
        ylim=(0, 3.55),
    )
    save(fig, "fixture")


def sweep_figure(north, east, gain, loss):
    fig, axes = plt.subplots(
        2, 1, figsize=(3.45, 2.83), sharex=True, layout="constrained"
    )
    extent = [min(north) - 0.05, max(north) + 0.05, min(east) - 0.05, max(east) + 0.05]
    shape = (len(set(north)), len(set(east)))
    for ax, values, name, cmap in zip(
        axes,
        (gain, loss),
        ("Braking clearance gain (m)", "Progress loss (%)"),
        ("Blues", "Oranges"),
    ):
        grid = np.asarray(values).reshape(shape).T
        image = ax.imshow(
            grid,
            origin="lower",
            extent=extent,
            cmap=cmap,
            aspect="auto",
            vmin=0,
            interpolation="nearest",
        )
        ax.scatter(6, 0.9, marker="x", color="black", s=16)
        ax.set(ylabel="Obstacle east (m)", title=name)
        fig.colorbar(image, ax=ax)
    axes[-1].set_xlabel("Obstacle north (m)")
    save(fig, "sweep")


def course_figure():
    world = PAPER.parents[1] / "config/sim/worlds/obstacle_course.sdf"
    fig, ax = plt.subplots(figsize=(3.45, 1.85), layout="constrained")
    for model in ET.parse(world).findall(".//world/model"):
        name = model.get("name")
        if not name.startswith("obstacle_"):
            continue
        x, y, _, _, _, yaw = map(float, model.findtext("pose").split())
        geometry = model.find("link/collision/geometry")
        if geometry.find("box") is not None:
            width, length, _ = map(float, geometry.findtext("box/size").split())
            corners = np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]])
            rotation = np.array(
                [[np.cos(yaw), np.sin(yaw)], [-np.sin(yaw), np.cos(yaw)]]
            )
            footprint = corners * [width / 2, length / 2] @ rotation + [x, y]
            patch = Polygon(footprint)
        else:
            patch = Circle((x, y), float(geometry.findtext("cylinder/radius")))
        patch.set(facecolor="#bfc7d1", edgecolor="#2d3b49", linewidth=0.8)
        ax.add_patch(patch)
        label = name.removeprefix("obstacle_").replace("_", " ").capitalize()
        if label == "Pillar 1":
            label = "Pillar"
        ax.text(
            x,
            y + (4.2 if name == "obstacle_wall" else 1.3),
            label,
            ha="center",
            fontsize=7,
        )
    survey = [(1, -0.52), (12, -0.84), (12, 0.55), (1, 0.87)]
    ax.add_patch(
        Polygon(survey, fill=False, edgecolor=ORANGE, linestyle="--", linewidth=1.1)
    )
    ax.scatter(0, 0, marker="+", color="black", s=18)
    ax.text(0, 1.3, "Origin", ha="center", fontsize=7)
    ax.text(5.5, -2.1, "Survey", color=ORANGE, ha="center", fontsize=7)
    ax.set(
        xlabel="World east (m)",
        ylabel="World north (m)",
        xlim=(-2, 31),
        ylim=(-6, 7.5),
        aspect="equal",
    )
    save(fig, "course")


def pilot_figure():
    fig, axes = plt.subplots(1, 2, figsize=(3.45, 2.15), layout="constrained")
    labels = ["Clean", "Noisy"]
    for index, (minimum, median, p95, color) in enumerate(
        zip((0.68, 0.58), (1.93, 16.08), (4.61, 35.62), (BLUE, ORANGE))
    ):
        axes[0].bar(index, minimum, color=color, width=0.55)
        axes[1].vlines(index, median, p95, color=color, linewidth=2)
        axes[1].scatter(index, median, color=color, s=17)
        axes[1].scatter(index, p95, facecolor="white", edgecolor=color, s=21, zorder=3)
    for ax, ylabel, bounds in zip(
        axes, ("Min. box clearance (m)", "Planning latency (ms)"), ((0, 0.8), (0, 40))
    ):
        ax.set(
            xticks=[0, 1],
            xticklabels=labels,
            xlim=(-0.55, 1.55),
            ylabel=ylabel,
            ylim=bounds,
        )
        ax.spines[["right", "top"]].set_visible(False)
    save(fig, "pilots")


def main():
    plt.rcParams.update({"font.family": "serif", "font.size": 8, "axes.labelsize": 8})
    rows = run_sweep()
    north, east, gain, loss = [], [], [], []
    with (PAPER / "fixture_sweep.csv").open("w", newline="") as output:
        fields = ["selector", *rows["progress"][0]]
        writer = csv.DictWriter(output, fieldnames=fields, lineterminator="\n")
        writer.writeheader()
        for baseline, preference in zip(
            rows["progress"], rows["preference"], strict=True
        ):
            assert baseline["advance"] == preference["advance"] == "1"
            for selector, row in (("progress", baseline), ("preference", preference)):
                writer.writerow({"selector": selector, **row})
            x, y = float(baseline["point_north_m"]), float(baseline["point_east_m"])
            assert (x, y) == (
                float(preference["point_north_m"]),
                float(preference["point_east_m"]),
            )
            north.append(x)
            east.append(y)
            p0, p1 = float(baseline["progress_m"]), float(preference["progress_m"])
            gain.append(
                float(preference["braking_clearance_m"])
                - float(baseline["braking_clearance_m"])
            )
            loss.append(100 * (p0 - p1) / p0)
            if (x, y) == (6, 0.9):
                fixture_figure(baseline, preference)

    assert min(loss) >= -1e-8 and max(loss) <= 10 + 1e-8
    sweep_figure(north, east, gain, loss)
    pilot_figure()
    course_figure()
    changed = np.asarray(loss) > 1e-8
    values = np.asarray(gain)
    print(
        f"{len(gain)} pairs, {sum(changed)} positive progress losses, "
        f"{sum(values > 1e-8)} clearance gains, {sum(values < -1e-8)} clearance losses"
    )
    print(
        f"Maximum loss {max(loss):.3f}%, maximum gain {max(gain):.3f} m; "
        f"median gain {np.median(values[values > 1e-8]):.3f} m among improvements"
    )


if __name__ == "__main__":
    main()
