#!/usr/bin/env python3
"""Plot aligned Gazebo and estimator trajectories from a benchmark CSV."""
import argparse
import csv
import json
import math
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle


OUTPUT = Path(__file__).resolve().parents[3] / "outputs/tower2_world_v2"
SERIES = {
    "actual": ("Gazebo aktual", "#a44900", "-"),
    "rf2o": ("RF2O", "#00789a", "-"),
    "pose": ("EKF RF2O", "#7448a7", "--"),
    "gyro": ("EKF RF2O + gyro", "#b01a58", ":"),
    "wheel": ("EKF RF2O + gyro + encoder", "#16834a", "-."),
}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("comparison", type=Path, help="Folder hasil benchmark yang berisi poses.csv.")
    args = parser.parse_args()
    directory = args.comparison
    with (directory / "poses.csv").open() as file:
        rows = list(csv.DictReader(file))
    if not rows:
        parser.error("CSV tidak memiliki pasangan pose.")
    layout = json.loads((OUTPUT / "layout.json").read_text())
    spawn = json.loads((OUTPUT / "ky123_in_tower2.json").read_text())["spawn_pose_xyz_rpy_m_rad"]
    x0, y0, _, _, _, yaw0 = spawn
    c, s = math.cos(yaw0), math.sin(yaw0)
    fig, (track, error) = plt.subplots(2, 1, figsize=(12, 8.4), gridspec_kw={"height_ratios": [1.6, 1]},
                                      layout="constrained")
    fig.suptitle("KY123 · Perbandingan odometri pada rute lorong dan lobi barat", weight="bold")
    track.set_facecolor("#f4f6f8")
    for w in layout["walls"]:
        t = w["thickness"]
        dx, dy = abs(w["x2"] - w["x1"]), abs(w["y2"] - w["y1"])
        track.add_patch(Rectangle((min(w["x1"], w["x2"]) - (0 if dx else t / 2),
                                   min(w["y1"], w["y2"]) - (0 if dy else t / 2)),
                                  dx or t, dy or t, color="#9da8b1", linewidth=0))
    for col in layout["columns"]:
        w, h = col["width"], col["depth"]
        track.add_patch(Rectangle((col["x"] - w / 2, col["y"] - h / 2), w, h,
                                  color="#677584", linewidth=0))
    ts = [float(row["elapsed_s"]) for row in rows]
    ext_x, ext_y = [], []
    for name, (label, color, style) in SERIES.items():
        local = [(float(row[name + "_x_m"]), float(row[name + "_y_m"])) for row in rows]
        xx = [x0 + c * x - s * y for x, y in local]
        yy = [y0 + s * x + c * y for x, y in local]
        ext_x.extend(xx)
        ext_y.extend(yy)
        track.plot(xx, yy, linestyle=style, color=color, linewidth=1.6, label=label)
        track.scatter(xx[-1], yy[-1], facecolor="white", edgecolor=color, s=25, zorder=8)
        if name != "actual":
            error.plot(ts, [float(row[name + "_error_xy_m"]) for row in rows],
                       linestyle=style, color=color, linewidth=1.7)
    stops = {row["phase"].split()[1]: row for row in rows if row["phase"].startswith("stabil ")
             and row["phase"].split()[1].isdigit()}
    for leg, row in stops.items():
        if leg == "7" and "3" in stops:
            continue
        x, y = float(row["actual_x_m"]), float(row["actual_y_m"])
        label = "3/7" if leg == "3" and "7" in stops else leg
        offset = (5, -13) if leg == "3" else (5, 6)
        track.annotate(label, (x0 + c * x - s * y, y0 + s * x + c * y),
                       xytext=offset, textcoords="offset points", color="#713600", weight="bold")
    track.scatter([x0], [y0], marker="x", color="#243447", s=55, zorder=9)
    track.annotate("Mulai", (x0, y0), xytext=(5, 9), textcoords="offset points", color="#243447")
    track.set(xlim=(min(0, min(ext_x) - 1), max(ext_x) + 1.5),
              ylim=(min(1, min(ext_y) - 1), max(ext_y) + 2), xlabel="X world (m)", ylabel="Y world (m)")
    track.set_aspect("equal")
    track.legend(loc="upper left", bbox_to_anchor=(0, 1.18), ncol=3, fontsize=9, frameon=False)
    error.set(xlabel="Waktu simulasi sejak trial dimulai (s)", ylabel="Galat posisi XY (m)")
    error.grid(color="#dce2e8", linewidth=0.7)
    last_phase = ""
    for row, elapsed in zip(rows, ts):
        phase = row["phase"]
        if phase != last_phase and phase[:1].isdigit():
            error.axvline(elapsed, color="#adb8c1", linewidth=0.8)
            error.text(elapsed + 0.6, 0.93, phase.split(" ", 1)[0],
                       transform=error.get_xaxis_transform(), color="#566575", fontsize=9)
        last_phase = phase
    target = directory / "lintasan-dan-galat.png"
    fig.savefig(target, dpi=160)
    print(target)


if __name__ == "__main__":
    main()
