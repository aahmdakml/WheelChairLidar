#!/usr/bin/env python3
"""Summarize paired estimator results across nominal and seeded motion runs."""
import argparse
import csv
import json
import math
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageFilter, StorageOptions
from std_msgs.msg import String

from benchmark import FILTERS, VARIANTS


def motion_series(bag):
    reader = SequentialReader()
    reader.open(StorageOptions(uri=str(bag)), ConverterOptions("", ""))
    reader.set_filter(StorageFilter(topics=["/rf2o_trial/status"]))
    series = {}
    while reader.has_next():
        _, raw, *_ = reader.read_next_ext()
        row = json.loads(deserialize_message(raw, String).data)
        if "elapsed_s" in row and "motion" in row:
            series[row["elapsed_s"]] = row["motion"]
    return sorted(series.items())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("comparisons", type=Path, nargs="+", help="Folders containing benchmark summaries.")
    args = parser.parse_args()

    records = []
    for directory in args.comparisons:
        comparison = json.loads((directory / "summary.json").read_text())
        bag = Path(comparison["bag"])
        capture_file = bag.parent.parent / "experiments" / bag.name / "summary.json"
        capture = json.loads(capture_file.read_text())
        if not (comparison["completed"] and capture["bag_complete"] and capture["result"] == "completed"):
            parser.error(f"Trial or benchmark incomplete: {bag.name}")
        motion = capture["motion"]
        label = "Nominal" if motion["seed"] is None else f"Seed {motion['seed']}"
        samples = motion_series(bag)
        if not samples:
            parser.error(f"Motion status missing: {bag.name}")
        with (directory / "poses.csv").open() as file:
            poses = list(csv.DictReader(file))
        path = sum(math.hypot(float(b["actual_x_m"]) - float(a["actual_x_m"]),
                              float(b["actual_y_m"]) - float(a["actual_y_m"]))
                   for a, b in zip(poses, poses[1:]))
        records.append((label, capture, comparison, samples, path, poses[-1]))

    args.output.mkdir(parents=True, exist_ok=True)
    table = args.output / "ringkasan-profil.csv"
    with table.open("w", newline="") as file:
        writer = csv.writer(file)
        writer.writerow(("profile", "bag", "paired_samples", "duration_s", "actual_path_m",
                         "peak_cmd_v_m_s", "peak_cmd_omega_rad_s", "peak_cmd_accel_m_s2",
                         "peak_cmd_angular_accel_rad_s2", "variant", "rmse_xy_m", "final_xy_m", "max_yaw_deg"))
        for label, capture, comparison, samples, path, end in records:
            maxima = [max(abs(row.get(key, 0)) for _, row in samples) for key in
                      ("linear_m_s", "angular_rad_s", "linear_accel_m_s2", "angular_accel_rad_s2")]
            for variant, metrics in comparison["variants"].items():
                writer.writerow((label, comparison["bag"], comparison["paired_samples"],
                                 capture["phases"][-1]["elapsed_s"], path, *maxima, variant,
                                 metrics["rmse_xy_m"], end[f"{variant}_error_xy_m"],
                                 metrics["max_abs_yaw_error_deg"]))

    fig, (linear, angular, delta) = plt.subplots(3, 1, figsize=(11, 9), layout="constrained")
    fig.suptitle("KY123 · Profil gerak tanh dan perbandingan odometri", weight="bold")
    palette = ("#156995", "#b65508", "#16834a", "#853c93")
    for index, (label, _, _, samples, _, _) in enumerate(records):
        t = [ts for ts, _ in samples]
        v = [row["linear_m_s"] for _, row in samples]
        w = [row["angular_rad_s"] for _, row in samples]
        color = palette[index % len(palette)]
        linear.plot(t, v, label=label, color=color, linewidth=1.4)
        angular.plot(t, w, color=color, linewidth=1.4)
    for name in FILTERS:
        label, rgb = VARIANTS[name]
        difference = [(r[2]["variants"][name]["rmse_xy_m"] - r[2]["variants"]["rf2o"]["rmse_xy_m"]) * 100
                      for r in records]
        delta.plot([r[0] for r in records], difference, marker="o", label=label,
                   color="#%02x%02x%02x" % tuple(round(v * 0.68) for v in rgb))
    linear.set(ylabel="Perintah maju (m/s)")
    angular.set(ylabel="Perintah putar (rad/s)", xlabel="Waktu simulasi (s)")
    delta.set(ylabel="Δ RMSE terhadap RF2O (cm)", xlabel="Profil gerak")
    delta.axhline(0, color="#405060", linewidth=0.9)
    for axes in (linear, angular, delta):
        axes.grid(color="#dee5ed", linewidth=0.7)
    linear.legend(ncol=min(4, len(records)), frameon=False)
    delta.legend(ncol=2, frameon=False)
    figure = args.output / "profil-dan-galat.png"
    fig.savefig(figure, dpi=160)
    print(table)
    print(figure)


if __name__ == "__main__":
    main()
