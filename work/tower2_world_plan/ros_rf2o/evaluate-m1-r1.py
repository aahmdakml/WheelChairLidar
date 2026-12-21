#!/usr/bin/env python3
"""Run native RF2O and three native EKFs against each recorded R1 input."""
import argparse
import csv
import json
import math
import os
import signal
import statistics
import subprocess
import sys
import time
import xml.etree.ElementTree as ET
from contextlib import ExitStack
from copy import deepcopy
from pathlib import Path

import numpy as np
import rclpy
import yaml
from nav_msgs.msg import Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageFilter, StorageOptions
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage

from trial import message_stamp, stamp_ns, yaw

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "ros_stage3"))
from imu_fusion_core import ImuSample, fuse

NANO = 10**9
LABELS = {"rf2o": "RF2O", "ekf1": "EKF + 1 IMU", "ekf2": "EKF + 2 IMU", "ekf3": "EKF + 3 IMU"}
CHANNELS = {f"/imu_{i}/raw": i for i in range(1, 4)}
COLUMNS = {"rmse_xy_m": "RMSE posisi (m)", "rmse_yaw_deg": "RMSE yaw (°)",
           "rpe_xy_m": "RPE posisi, RMSE (m)", "rpe_yaw_deg": "RPE yaw, RMSE (°)"}
ROUTE = ["W2", "W3", "W4", "W5", "W6", "W8"]


def write_json(path, data):
    path.write_text(json.dumps(data, indent=2, allow_nan=False) + "\n")


def load_bag(bag):
    types = {"/scan": LaserScan, "/tf_static": TFMessage, "/batch/route_events": String,
             "/gazebo/ky123_pose": TFMessage, **dict.fromkeys(CHANNELS, Imu)}
    reader = SequentialReader()
    reader.open(StorageOptions(uri=str(bag)), ConverterOptions("", ""))
    available = {entry.name for entry in reader.get_all_topics_and_types()}
    if missing := types.keys() - available:
        raise ValueError(f"Topik wajib tidak lengkap: {sorted(missing)}")
    reader.set_filter(StorageFilter(topics=list(types)))
    scans, transforms, poses = {}, {}, {}
    events = []
    imu = {i: {} for i in CHANNELS.values()}
    while reader.has_next():
        topic, raw, *_ = reader.read_next_ext()
        if topic not in types:
            continue
        msg = deserialize_message(raw, types[topic])
        if topic == "/scan":
            scans[stamp_ns(msg.header.stamp)] = msg
        elif topic == "/batch/route_events":
            events.append(json.loads(msg.data))
        elif topic in CHANNELS:
            timestamp = stamp_ns(msg.header.stamp)
            g, a = msg.angular_velocity, msg.linear_acceleration
            imu[CHANNELS[topic]][timestamp] = ImuSample(
                (g.x, g.y, g.z), (a.x, a.y, a.z), timestamp/NANO, timestamp)
        elif topic == "/tf_static":
            transforms.update((t.child_frame_id, t) for t in msg.transforms)
        else:
            for t in msg.transforms:
                if t.child_frame_id == "mysella_ky123":
                    p = t.transform.translation
                    poses[stamp_ns(t.header.stamp)] = (p.x, p.y, yaw(t.transform.rotation))
    requests = [event for event in events if event["event"] == "requested"]
    terminal = [event for event in events if event["event"] == "terminal"]
    if ([event["name"] for event in requests] != ROUTE
            or [event["name"] for event in terminal] != ROUTE
            or any(event.get("nav_status") != 4 for event in terminal)):
        raise ValueError(f"R1 belum lengkap: goal diminta {[e['name'] for e in requests]}, hasil {terminal}")
    start, end = requests[0]["stamp_ns"], terminal[-1]["stamp_ns"]
    if not scans or not poses or not transforms or start >= end:
        raise ValueError("Scan, pose Gazebo, TF statis, atau waktu rute tidak valid.")
    return scans, TFMessage(transforms=list(transforms.values())), poses, imu, start, end, events


def start_child(stack, command, log, env):
    output = stack.enter_context(log.open("w"))
    process = subprocess.Popen(command, env=env, stdout=output, stderr=subprocess.STDOUT)
    stack.callback(stop_child, process)
    return process


def stop_child(process):
    if process.poll() is None:
        process.send_signal(signal.SIGINT)
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()


def spin_for(node, duration, condition=lambda: False):
    until = time.monotonic() + duration
    while not condition() and time.monotonic() < until:
        rclpy.spin_once(node, timeout_sec=min(0.005, max(0, until-time.monotonic())))
    return condition()


def pose(msg):
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    return (p.x, p.y, yaw(q))


def replay_rf2o(node, clock, scans, transforms, directory, overlay):
    scan_pub = node.create_publisher(LaserScan, "/scan", 5)
    static_pub = node.create_publisher(TFMessage, "/tf_static",
                                      QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    output = {}
    subscription = node.create_subscription(
        Odometry, "/odom_rf2o", lambda msg: output.update({stamp_ns(msg.header.stamp): msg}), 20)
    with ExitStack() as stack:
        program = overlay.parent / "rf2o_laser_odometry/lib/rf2o_laser_odometry/rf2o_laser_odometry_node"
        command = ["bash", "-c", 'source "$1"; shift; exec "$@"', "rf2o", str(overlay),
                   str(program), "--ros-args", "-r", "__node:=ky123_rf2o",
                   "--params-file", str(HERE/"rf2o.yaml"), "-p", "freq:=100.0"]
        rf2o = start_child(stack, command, directory/"rf2o.log", os.environ)
        if not spin_for(node, 10, lambda: scan_pub.get_subscription_count() and subscription.get_publisher_count()):
            raise RuntimeError(f"RF2O/DDS tidak siap, status proses {rf2o.poll()}.")
        static_pub.publish(transforms)
        spin_for(node, 0.5)
        for index, (ns, scan) in enumerate(sorted(scans.items())):
            clock.publish(Clock(clock=message_stamp(ns)))
            scan_pub.publish(scan)
            if index == 0:
                spin_for(node, 0.3)
                continue
            if not spin_for(node, 1, lambda: ns in output):
                raise RuntimeError(f"RF2O tidak menghasilkan odom untuk scan {index} pada {ns}; periksa log.")
    node.destroy_subscription(subscription)
    node.destroy_publisher(scan_pub)
    node.destroy_publisher(static_pub)
    return output


def prepare_gyro(imu, groups, start, end, calibration_s):
    calibration = start - int(calibration_s*NANO)
    timestamps = sorted(set.intersection(*(set(series) for series in imu.values())))
    coverage = len(timestamps) / max(map(len, imu.values()))
    if coverage < 0.98:
        raise ValueError(f"IMU yang sinkron hanya {coverage:.1%}.")
    series, audit = {}, {}
    for name, channels in groups.items():
        fused = {}
        rejected = 0
        enabled = dict.fromkeys(channels, True)
        for ns in timestamps:
            if ns > end:
                break
            result = fuse({i: imu[i][ns] for i in channels}, enabled, ns/NANO)
            if result.gyro is not None:
                fused[ns] = result.gyro[2]
            if len(result.accepted) != len(channels):
                rejected += 1
        still = [v for ns, v in fused.items() if calibration <= ns < start]
        if len(still) < 30 or min(fused) > calibration + 100_000_000:
            raise ValueError(f"Rekaman fase diam {calibration_s:g} s tidak cukup untuk {name}.")
        bias = statistics.mean(still)
        variance = max(statistics.variance(still), 1e-6)
        audit[name] = {"channels": channels, "bias_rad_s": bias, "variance_rad2_s2": variance,
                       "calibration_samples": len(still), "gyro_messages": len(fused),
                       "samples_with_channel_rejected": rejected}
        series[name] = {ns: value-bias for ns, value in fused.items()}
    return series, audit, coverage


def replay_ekfs(node, clock, odometry, gyro, audit, directory, rate):
    config = yaml.safe_load((HERE/"ekf.yaml").read_text())["/ky123_trial_ekf"]["ros__parameters"]
    config_path = directory/"ekf.yaml"
    output = {name: {} for name in gyro}
    nodes, publishers, subscriptions = {}, {}, {}
    odom_pub = node.create_publisher(Odometry, "/odom_rf2o/ekf_input", 30)
    for name in gyro:
        imu_topic = f"/m1/gyro/{name}"
        nodes[f"/m1_{name}"] = {"ros__parameters": {**deepcopy(config), "imu0": imu_topic, "publish_tf": False}}
        publishers[name] = node.create_publisher(Imu, imu_topic, 50)
        subscriptions[name] = node.create_subscription(
            Odometry, f"/m1/output/{name}",
            lambda msg, n=name: output[n].update({stamp_ns(msg.header.stamp): pose(msg)}), 50)
    config_path.write_text(yaml.safe_dump(nodes))
    timeline = sorted({*odometry, *(ns for stream in gyro.values() for ns in stream)})
    step = 16_666_667
    origin = timeline[0] - step
    with ExitStack() as stack:
        ekf = Path("/opt/ros/lyrical/lib/robot_localization/ekf_node")
        for name in gyro:
            cmd = [str(ekf), "--ros-args", "-r", f"__node:=m1_{name}", "-r",
                   f"odometry/filtered:=/m1/output/{name}", "--params-file", str(config_path)]
            start_child(stack, cmd, directory/f"{name}.log", os.environ)
        ready = lambda: odom_pub.get_subscription_count() == len(gyro) and all(
            publishers[n].get_subscription_count() and subscriptions[n].get_publisher_count() for n in gyro)
        deadline = time.monotonic() + 10
        while not ready() and time.monotonic() < deadline:
            # robot_localization creates its I/O after receiving the first clock.
            clock.publish(Clock(clock=message_stamp(origin)))
            spin_for(node, 0.05, ready)
        if not ready():
            raise RuntimeError("Node EKF atau topik input/output DDS tidak siap.")
        covariance = [0.0] * 36
        for axis, value in enumerate((0.15**2, 0.15**2, 1e3, 1e3, 1e3, math.radians(5)**2)):
            covariance[axis*7] = value

        index = 0
        for tick in range(origin, timeline[-1]+4*step, step):
            clock.publish(Clock(clock=message_stamp(tick)))
            spin_for(node, step/NANO/rate/2)
            while index < len(timeline) and timeline[index] <= tick:
                ns = timeline[index]
                if ns in odometry:
                    msg = odometry[ns]
                    msg.pose.covariance = covariance
                    odom_pub.publish(msg)
                for name, series in gyro.items():
                    if ns not in series:
                        continue
                    msg = Imu()
                    msg.header.stamp = message_stamp(ns)
                    msg.header.frame_id = "base_link"
                    msg.orientation_covariance[0] = -1.0
                    msg.linear_acceleration_covariance[0] = -1.0
                    msg.angular_velocity.z = series[ns]
                    msg.angular_velocity_covariance[8] = audit[name]["variance_rad2_s2"]
                    publishers[name].publish(msg)
                index += 1
            spin_for(node, step/NANO/rate/2)
        spin_for(node, 0.5)
    return output


def resample(series, timestamps, max_gap):
    keys = np.asarray(sorted(series), dtype=np.int64)
    values = np.asarray([series[k] for k in keys])
    if len(keys) < 2 or not np.isfinite(values).all():
        raise ValueError("Pose estimasi kosong atau tidak finite.")
    right = np.searchsorted(keys, timestamps).clip(1, len(keys)-1)
    valid = ((timestamps >= keys[0]) & (timestamps <= keys[-1]) &
             ((keys[right]-keys[right-1] <= max_gap) | (timestamps == keys[right])))
    cols = (values[:, 0], values[:, 1], np.unwrap(values[:, 2]))
    return np.column_stack([np.interp(timestamps-keys[0], keys-keys[0], col) for col in cols]), valid


def relative(values, reference):
    delta = values - reference
    c, s = np.cos(reference[..., 2]), np.sin(reference[..., 2])
    return np.column_stack((c*delta[:, 0]+s*delta[:, 1], -s*delta[:, 0]+c*delta[:, 1], delta[:, 2]))


def evaluate(seed, directory, series, first, last, interval, groups):
    # Common RF2O scan stamps and their exact +2s mates for all estimators.
    timestamps = np.asarray([t for t in sorted(series["rf2o"]) if first <= t <= last], dtype=np.int64)
    if not len(timestamps):
        raise ValueError("Tidak ada scan selama misi.")
    future = timestamps + round(interval*NANO)
    current, later = {}, {}
    common = np.ones(len(timestamps), dtype=bool)
    pairs = future <= last
    max_gaps = {}
    for name, values in series.items():
        limit = 360_000_000 if name == "rf2o" else 200_000_000
        current[name], valid = resample(values, timestamps, limit)
        later[name], next_valid = resample(values, future, limit)
        common &= valid
        pairs &= next_valid
        stamps = sorted(t for t in values if first <= t <= last)
        max_gaps[name] = float(np.max(np.diff(stamps))/NANO) if len(stamps) > 1 else None
    pairs &= common
    if common.mean() < .98 or pairs.sum()/max(1, (future <= last).sum()) < .98:
        raise RuntimeError(f"Cakupan common/RPE kurang: {common.mean():.2%}/{pairs.sum()/max(1, (future <= last).sum()):.2%}")
    aligned = {name: relative(values[common], values[common][0]) for name, values in current.items()}
    moves = {name: relative(later[name][pairs], values[pairs]) for name, values in current.items()}
    rows = []
    for name in LABELS:
        for_error = aligned[name] - aligned["gazebo"]
        for_rpe = moves[name] - moves["gazebo"]

        def xy_rmse(error):
            return float(np.sqrt(np.mean(np.sum(error[:, :2]**2, axis=1))))

        def yaw_rmse(error):
            angles = (error[:, 2]+np.pi)%(2*np.pi)-np.pi
            return float(np.rad2deg(np.sqrt(np.mean(angles**2))))

        rows.append({"seed": seed, "variant": name, "imu_channels": "+".join(map(str, groups.get(name, []))),
                     "samples_rmse": int(common.sum()), "pairs_rpe": int(pairs.sum()),
                     "rmse_xy_m": xy_rmse(for_error), "rmse_yaw_deg": yaw_rmse(for_error),
                     "rpe_xy_m": xy_rmse(for_rpe), "rpe_yaw_deg": yaw_rmse(for_rpe)})
    with (directory/"poses.csv").open("w", newline="") as handle:
        names = list(aligned)
        writer = csv.writer(handle, lineterminator="\n")
        writer.writerow(["stamp_ns", *[f"{name}_{key}" for name in names for key in ("x_m", "y_m", "yaw_rad")]])
        for i, ns in enumerate(timestamps[common]):
            writer.writerow([ns, *(v for name in names for v in aligned[name][i])])
    return rows, {"common_coverage": float(common.mean()), "rpe_interval_s": interval,
                  "mission_duration_s": (last-first)/NANO, "max_pose_gap_s": max_gaps}


def process(suite, seed, bag, overlay, rate):
    protocol = json.loads((suite/"protocol.json").read_text())
    groups = protocol["imu_subsets"][str(seed)]
    directory = suite/"replay"/str(seed)
    directory.mkdir(parents=True, exist_ok=True)
    scans, tf, truth, imu, start, end, events = load_bag(bag)
    calibration_s = protocol["calibration_sim_s"]
    calibration_poses = [p for ns, p in sorted(truth.items()) if start-calibration_s*NANO <= ns < start]
    if not calibration_poses:
        raise ValueError("Fase kalibrasi tidak punya pose aktual.")
    stationary = relative(np.asarray(calibration_poses), np.asarray(calibration_poses[0]))
    span = float(np.max(np.linalg.norm(stationary[:, :2], axis=1)))
    heading_drift = (stationary[:, 2]+np.pi)%(2*np.pi)-np.pi
    if span > .02 or np.max(np.abs(heading_drift)) > .02:
        raise ValueError(f"Fase kalibrasi tidak stasioner, perpindahan {span:.3f} m.")
    # Keep full initialization history and a small buffer beyond the last scored pose.
    end_replay = end + NANO
    scans = {ns: msg for ns, msg in scans.items() if ns <= end_replay}
    gyro, gyro_audit, sync = prepare_gyro(imu, groups, start, end_replay, calibration_s)
    rclpy.init()
    node = rclpy.create_node("m1_r1_replay")
    clock = node.create_publisher(Clock, "/clock", 5)
    try:
        rf2o = replay_rf2o(node, clock, scans, tf, directory, overlay)
        filtered = replay_ekfs(node, clock, rf2o, gyro, gyro_audit, directory, rate)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    series = {"gazebo": truth, "rf2o": {ns: pose(msg) for ns, msg in rf2o.items()}, **filtered}
    rows, metrics = evaluate(seed, directory, series, start, end, protocol["rpe_interval_sim_s"], groups)
    write_json(directory/"result.json",
               {"seed": seed, "bag": str(bag), "route_events": events,
                "scans": len(scans), "rf2o_poses": len(rf2o), "ekf_poses": {n: len(v) for n,v in filtered.items()},
                "max_pre_goal_drift_m": span, "synchronized_imu_fraction": sync, "gyro": gyro_audit,
                "clock_replay_rate": rate, "metrics": metrics, "results": rows})
    print(f"Seed {seed}: selesai, {len(rf2o)}/{len(scans)} scan RF2O, overlap {metrics['common_coverage']:.1%}", flush=True)


def write_csv(path, rows):
    with path.open("w", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=rows[0].keys(), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def aggregate(suite, partial=False):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    planned = json.loads((suite/"protocol.json").read_text())["seeds"]
    seeds = [seed for seed in planned if (suite/"replay"/str(seed)/"result.json").is_file()] if partial else planned
    if not seeds:
        raise ValueError("Belum ada replay yang selesai.")
    records = [json.loads((suite/"replay"/str(seed)/"result.json").read_text()) for seed in seeds]
    route_audit = []
    for record in records:
        bag = Path(record["bag"])
        batch = bag.parent.parent
        chair = ET.parse(batch/"world.sdf").find("world/model[@name='mysella_ky123']")
        visual_flags = [int(visual.findtext("visibility_flags", "0"), 0) for visual in chair.findall(".//visual")]
        mask = int(chair.findtext(".//sensor[@name='front_lidar']/ray/visibility_mask"), 0)
        planner = yaml.safe_load((batch/"nav.yaml").read_text())["planner_server"]["ros__parameters"]["GridBased"]
        status = json.loads((bag.parent/"status.json").read_text())
        if not visual_flags or any(flag & mask for flag in visual_flags) or mask != 2:
            raise RuntimeError(f"Seed {record['seed']} tidak punya konfigurasi filter bodi yang disyaratkan.")
        if planner["use_astar"] is not False or not status["bag_complete"]:
            raise RuntimeError(f"Seed {record['seed']} tidak punya rosbag Dijkstra yang lengkap.")
        seed = record["seed"]
        first_capture = suite/f"nominal-{seed}"
        captures = [first_capture, *sorted(suite.glob(f"recapture-{seed}-*/nominal-{seed}"))]
        used = next(folder for folder in captures if (folder/"batch.txt").is_file() and
                    Path((folder/"batch.txt").read_text().strip()) == batch)
        route_metrics = json.loads((used/"metrics.json").read_text())
        first_metrics = json.loads((first_capture/"metrics.json").read_text())
        route_audit.append({"seed": record["seed"], "bag": str(bag), "planner": "Dijkstra",
                            "lidar_visibility_mask": mask, "excluded_chair_visuals": len(visual_flags),
                            "route_gate": route_metrics["gate_result"], "first_capture_gate": first_metrics["gate_result"],
                            "recaptured": used != first_capture, "distance_m": route_metrics["distance_m"],
                            "mission_duration_s": record["metrics"]["mission_duration_s"],
                            "overlap_fraction": record["metrics"]["common_coverage"],
                            "rf2o_scan_messages": record["scans"], "rf2o_poses": record["rf2o_poses"]})
    write_csv(suite/"capture-audit.csv", route_audit)
    rows = [row for record in records for row in record["results"]]
    write_csv(suite/"metrics-per-seed.csv", rows)
    stats = []
    deltas = []
    baselines = {row["seed"]: row for row in rows if row["variant"] == "rf2o"}
    for row in rows:
        if row["variant"] != "rf2o":
            deltas.append({"seed": row["seed"], "variant": row["variant"],
                           **{f"delta_{k}": row[k]-baselines[row["seed"]][k] for k in COLUMNS}})
    write_csv(suite/"paired-delta-vs-rf2o.csv", deltas)
    table = []
    for name in LABELS:
        selected = [row for row in rows if row["variant"] == name]
        stats_row = {"variant": name, "seeds": len(selected)}
        for key in COLUMNS:
            values = [row[key] for row in selected]
            stats_row[f"median_{key}"] = statistics.median(values)
            stats_row[f"mean_{key}"] = statistics.mean(values)
            if name != "rf2o":
                differences = [row[f"delta_{key}"] for row in deltas if row["variant"] == name]
                stats_row[f"paired_wins_{key}"] = sum(d < 0 for d in differences)
                stats_row[f"paired_median_delta_{key}"] = statistics.median(differences)
        stats.append(stats_row)
        table.append("| " + " | ".join([LABELS[name], *[f"{stats_row[f'median_{key}']:.4f}" for key in COLUMNS]])+" |")
    write_json(suite/"metrics-summary.json", stats)
    fig, axes = plt.subplots(2, 2, figsize=(12, 7), layout="constrained")
    colors = ("#354763", "#007a78", "#a54f00", "#85439a")
    for ax, (key, title) in zip(axes.flat, COLUMNS.items()):
        for (name, label), color, marker in zip(LABELS.items(), colors, ("o", "s", "^", "D")):
            selected = [row for row in rows if row["variant"] == name]
            ax.plot(seeds, [row[key] for row in selected], label=label, color=color,
                    marker=marker, linewidth=1.3, markersize=4, markerfacecolor="white")
        ax.set(xlabel="Seed Gazebo", ylabel=title, xticks=seeds)
        ax.grid(axis="y", alpha=.25)
    axes[0, 0].legend(loc="best", ncols=2)
    suffix = f" · {len(seeds)}/{len(planned)} seed" if partial else ""
    fig.suptitle(f"M1 · R1 nominal | RF2O dan EKF multi-IMU{suffix}", fontsize=15)
    for extension in ("png", "pdf"):
        fig.savefig(suite/f"metrics-per-seed.{extension}", dpi=180)
    plt.close(fig)
    header = ("| Varian | RMSE posisi (m) | RMSE yaw (°) | RPE posisi (m) | RPE yaw (°) |\n"
              "|---|---:|---:|---:|---:|")
    trial_labels = "| Seed | Varian | Kanal IMU | RMSE posisi (m) | RMSE yaw (°) | RPE posisi (m) | RPE yaw (°) |"
    trial_lines = []
    for row in rows:
        trial_lines.append("| " + " | ".join([str(row["seed"]), LABELS[row["variant"]], row["imu_channels"] or "—",
                                             *[f"{row[key]:.4f}" for key in COLUMNS]]) + " |")
    retried = [str(row["seed"]) for row in route_audit if row["recaptured"]]
    retry_note = ("Seed " + ", ".join(retried) + " direkam ulang dengan seed dan konfigurasi yang sama setelah rute awal terputus. "
                  "Bag awal beserta hasil gate tetap tersimpan.\n\n") if retried else ""
    missing = sorted(set(planned)-set(seeds))
    snapshot = ("**Hasil parsial.** Seed yang belum masuk tabel " + ", ".join(map(str, missing)) + ".\n\n") if missing else ""
    seed_list = ", ".join(map(str, seeds))
    text = ("# M1 — R1 nominal dan jumlah IMU\n\n" + snapshot +
            f"Tabel memakai {len(seeds)} dari {len(planned)} seed Gazebo ({seed_list}) pada rute R1 melalui W2–W6 dan W8 dengan Nav2 Dijkstra."
            " Mask LiDAR di SDF mengecualikan visual kursi roda. Audit capture menyimpan hasil gate dan lokasi setiap rosbag.\n\n" + retry_note +
            "Masing-masing seed memakai satu rosbag Gazebo. Empat varian berbagi scan dan output RF2O yang sama."
            " Ketiga EKF memakai gyro Z yang dikoreksi bias dari 10 s sebelum goal pertama. Encoder dikecualikan dari estimator replay."
            " Ground truth dipakai untuk evaluasi dan cek stasioner.\n\n"
            "Pose tiap varian dan ground truth disetarakan pada pose awal di waktu yang sama."
            " RMSE dihitung dari goal pertama hingga hasil goal W8. RPE menggunakan transformasi relatif SE(2) dengan interval 2 s."
            " Angka berikut adalah median dari hasil per seed.\n\n"+header+"\n"+"\n".join(table)+"\n\n"
            "[Metrik per seed](metrics-per-seed.csv) · [Selisih berpasangan](paired-delta-vs-rf2o.csv)"
            " · [Grafik](metrics-per-seed.png) · [Audit capture](capture-audit.csv) · [Protokol](protocol.json)\n\n"
            "## Hasil per seed\n\n" + trial_labels + "\n|---:|---|---|---:|---:|---:|---:|\n"
            + "\n".join(trial_lines) + "\n")
    (suite/"report.md").write_text(text)
    print(suite/"report.md")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("suite", type=Path)
    parser.add_argument("--seed", type=int)
    parser.add_argument("--partial", action="store_true", help="Ringkas replay yang telah selesai saja")
    parser.add_argument("--bag", type=Path, help="Override recorded bag of a specific seed")
    parser.add_argument("--domain", type=int, default=181)
    parser.add_argument("--rate", type=float, default=4.0)
    args = parser.parse_args()
    suite = args.suite.resolve()
    if args.seed is None:
        aggregate(suite, partial=args.partial)
        return
    if args.rate <= 0:
        parser.error("--rate harus positif")
    os.environ["ROS_DOMAIN_ID"] = str(args.domain)
    bag = args.bag
    if bag is None:
        batch = Path((suite/f"nominal-{args.seed}"/"batch.txt").read_text().strip())
        candidates = list(batch.glob("*/bag/metadata.yaml"))
        if not candidates:
            candidates = list(batch.rglob("metadata.yaml"))
        if len(candidates) != 1:
            raise RuntimeError(f"Harus ada tepat satu rosbag di {batch}, ditemukan {candidates}")
        bag = candidates[0].parent
    overlay = (HERE.parents[2]/"outputs/tower2_world_v2/experiments/rf2o_ws/install/setup.bash")
    if not overlay.is_file():
        raise FileNotFoundError(overlay)
    process(suite, args.seed, bag.resolve(), overlay, args.rate)


if __name__ == "__main__":
    main()
