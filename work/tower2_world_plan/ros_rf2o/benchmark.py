#!/usr/bin/env python3
"""Replay one recorded KY123 maneuver and compare four odometry variants."""
import argparse
import csv
import json
import math
import signal
import statistics
import subprocess
import sys
import time
from collections import deque
from copy import deepcopy
from datetime import datetime, timezone
from pathlib import Path

import rclpy
import yaml
from geometry_msgs.msg import Point, TwistWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.serialization import deserialize_message
from rclpy.signals import SignalHandlerOptions
from rosbag2_py import ConverterOptions, SequentialReader, StorageFilter, StorageOptions
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

from trial import FRAME, OUTPUT, interpolate, interrupted, message_stamp, metrics, relative, stamp_ns, wrap, yaw

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "ros_stage1"))
from odom_tf import WHEEL_RADIUS

INPUTS = ("/scan", "/tf_static", "/odom_rf2o", "/imu/data_fused", "/wheel_states")
VARIANTS = {
    "rf2o": ("RF2O", (98, 217, 239)),
    "pose": ("EKF RF2O", (199, 172, 255)),
    "gyro": ("EKF RF2O + gyro", (247, 142, 169)),
    "wheel": ("EKF RF2O + gyro + encoder", (115, 239, 165)),
    "actual": ("Gazebo aktual", (255, 187, 102)),
}
FILTERS = ("pose", "gyro", "wheel")


def load_recording(bag):
    reader = SequentialReader()
    reader.open(StorageOptions(uri=str(bag)), ConverterOptions("", ""))
    available = {topic.name for topic in reader.get_all_topics_and_types()}
    missing = {*INPUTS, "/rf2o_trial/status"} - available
    if missing:
        raise ValueError("Rekam bag trial dengan encoder terlebih dahulu. Kurang: " + ", ".join(sorted(missing)))
    reader.set_filter(StorageFilter(topics=["/rf2o_trial/status", "/imu/data_fused"]))
    reference = {}
    imu = []
    while reader.has_next():
        topic, raw, *_ = reader.read_next_ext()
        if topic == "/rf2o_trial/status":
            row = json.loads(deserialize_message(raw, String).data)
            if "actual" in row:
                reference.setdefault(row["stamp"], row)
        else:
            msg = deserialize_message(raw, Imu)
            if math.isfinite(msg.angular_velocity.z):
                imu.append((stamp_ns(msg.header.stamp), msg.angular_velocity.z))
    if not reference:
        raise ValueError("Bag tidak memiliki pasangan pose trial.")
    start = min(reference)
    still = [v for ns, v in imu if start <= ns < start + 10_000_000_000]
    if len(still) < 30:
        raise ValueError("Sampel gyro pada 10 detik awal fase diam tidak cukup.")
    return sorted(reference.values(), key=lambda row: row["stamp"]), statistics.mean(still), max(
        statistics.variance(still), 1e-6
    )


def ekf_config(directory):
    base = yaml.safe_load((HERE / "ekf.yaml").read_text())["/ky123_trial_ekf"]["ros__parameters"]
    base["publish_tf"] = False
    nodes = {}
    for name in FILTERS:
        config = deepcopy(base)
        if name == "pose":
            config = {k: v for k, v in config.items() if not k.startswith("imu0")}
        else:
            config["imu0"] = "/rf2o_benchmark/gyro"
        if name == "wheel":
            config["twist0"] = "/rf2o_benchmark/wheel_twist"
            config["twist0_config"] = [i == 6 for i in range(15)]
            config["twist0_queue_size"] = 10
        nodes[f"/benchmark_{name}"] = {"ros__parameters": config}
    path = directory / "ekf.yaml"
    path.write_text(yaml.safe_dump(nodes))
    return path


class Benchmark(Node):
    def __init__(self, reference, bias, variance, writer):
        super().__init__("ky123_rf2o_benchmark")
        self.reference = deque(reference)
        self.start_stamp = reference[0]["stamp"]
        self.writer = writer
        self.bias, self.variance = bias, variance
        self.samples = {name: deque(maxlen=180) for name in FILTERS}
        self.origins = None
        self.errors = {name: [] for name in VARIANTS if name != "actual"}
        self.squared_error = dict.fromkeys(self.errors, 0.0)
        self.straight = {}
        self.leg_errors = {}
        self.count = self.skipped = self.wheel_count = 0
        self.summary = None
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status = self.create_publisher(String, "/rf2o_trial/status", qos)
        self.markers = self.create_publisher(MarkerArray, "/rf2o_benchmark/tracks", qos)
        self.paths = {name: [] for name in VARIANTS}
        self.gyro = self.create_publisher(Imu, "/rf2o_benchmark/gyro", 10)
        self.wheel = self.create_publisher(TwistWithCovarianceStamped, "/rf2o_benchmark/wheel_twist", 10)
        self.create_subscription(Imu, "/imu/data_fused", self.imu_cb, qos_profile_sensor_data)
        self.create_subscription(JointState, "/wheel_states", self.wheel_cb, qos_profile_sensor_data)
        for name in FILTERS:
            self.create_subscription(
                Odometry, f"/rf2o_benchmark/estimates/{name}", lambda msg, n=name: self.pose_cb(n, msg), 100
            )

    def imu_cb(self, msg):
        msg.angular_velocity.z -= self.bias
        covariance = list(msg.angular_velocity_covariance)
        covariance[8] = self.variance
        msg.angular_velocity_covariance = covariance
        self.gyro.publish(msg)

    def wheel_cb(self, msg):
        velocities = dict(zip(msg.name, msg.velocity))
        left, right = velocities.get("left_drive_joint"), velocities.get("right_drive_joint")
        if left is None or right is None or not all(map(math.isfinite, (left, right))):
            return
        twist = TwistWithCovarianceStamped()
        twist.header.stamp = msg.header.stamp
        twist.header.frame_id = "base_link"
        twist.twist.twist.linear.x = WHEEL_RADIUS * (left + right) / 2
        twist.twist.covariance[0] = 0.03**2
        self.wheel.publish(twist)
        self.wheel_count += 1

    def pose_cb(self, name, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        stamp = stamp_ns(msg.header.stamp)
        pose = (p.x, p.y, yaw(q))
        samples = self.samples[name]
        if all(map(math.isfinite, pose)) and (not samples or stamp > samples[-1][0]):
            samples.append((stamp, pose))
        if any(not samples for samples in self.samples.values()):
            return
        latest = min(samples[-1][0] for samples in self.samples.values())
        while self.reference and self.reference[0]["stamp"] <= latest:
            row = self.reference.popleft()
            stamp = row["stamp"]
            poses = {key: tuple(row[key][axis] for axis in ("x", "y", "yaw")) for key in ("rf2o", "actual")}
            poses.update({n: interpolate(list(samples), stamp) for n, samples in self.samples.items()})
            if any(pose is None for pose in poses.values()):
                self.skipped += 1
                continue
            if self.origins is None:
                self.origins = poses
            self.emit(row, {n: relative(pose, self.origins[n]) for n, pose in poses.items()})

    def emit(self, row, poses):
        stamp = row["stamp"]
        actual = poses["actual"]
        csv_row = [stamp / 1e9, row["elapsed_s"], row["phase"], *actual[:2], math.degrees(actual[2])]
        variants = []
        for name, values in self.errors.items():
            x, y, heading = poses[name]
            xy = math.hypot(x - actual[0], y - actual[1])
            yaw_error = math.degrees(wrap(heading - actual[2]))
            values.append((xy, yaw_error))
            self.squared_error[name] += xy**2
            if row["phase"][:1].isdigit():
                self.leg_errors.setdefault(row["phase"], {}).setdefault(name, []).append((xy, yaw_error))
            csv_row.extend((x, y, math.degrees(heading), xy, yaw_error))
            if row["phase"] == "stabil setelah maju":
                self.straight[name] = {"x_m": x, "actual_x_m": actual[0], "xy_error_m": xy}
            label, rgb = VARIANTS[name]
            variants.append(dict(label=label, color="#%02x%02x%02x" % rgb, x=x, y=y, yaw=heading,
                                 error_xy_m=xy, error_yaw_deg=yaw_error,
                                 rmse_xy_m=math.sqrt(self.squared_error[name] / len(values))))
        self.writer.writerow(csv_row)
        self.count += 1
        self.summary = {"phase": row["phase"], "elapsed_s": row["elapsed_s"], "variants": variants,
                        "actual": dict(zip(("x", "y", "yaw"), actual))}
        if "motion" in row:
            self.summary["motion"] = row["motion"]
        self.status.publish(String(data=json.dumps(self.summary, allow_nan=False)))
        self.draw(stamp, poses)

    def draw(self, stamp, poses):
        markers = []
        for name, (x, y, heading) in poses.items():
            label, rgb = VARIANTS[name]
            track = self.paths[name]
            track.append(Point(x=x, y=y))
            r, g, b = (c / 255 for c in rgb)
            for marker_id, marker_type in enumerate((Marker.LINE_STRIP, Marker.ARROW)):
                marker = Marker()
                marker.header.frame_id, marker.header.stamp = FRAME, message_stamp(stamp)
                marker.ns, marker.id, marker.type = label, marker_id, marker_type
                marker.pose.orientation.w = 1.0
                marker.color.r, marker.color.g, marker.color.b, marker.color.a = r, g, b, 1.0
                marker.scale.x = 0.025
                if marker_type == Marker.LINE_STRIP:
                    marker.points = track
                else:
                    marker.scale.y, marker.scale.z = 0.07, 0.10
                    marker.points = [Point(x=x, y=y), Point(x=x + 0.22 * math.cos(heading),
                                                           y=y + 0.22 * math.sin(heading))]
                markers.append(marker)
        self.markers.publish(MarkerArray(markers=markers))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag", type=Path)
    parser.add_argument("--auto", action="store_true", help="Langsung putar setelah startup.")
    parser.add_argument("--rate", type=float, default=1.0, help="Kecepatan playback, default 1×.")
    args = parser.parse_args()
    if not math.isfinite(args.rate) or args.rate <= 0:
        parser.error("--rate harus positif dan finite.")
    bag = args.bag.resolve()
    if not (bag / "metadata.yaml").is_file():
        parser.error(f"Folder rosbag tidak lengkap: {bag}")
    try:
        reference, bias, variance = load_recording(bag)
    except ValueError as exc:
        parser.error(str(exc))
    name = datetime.now(timezone.utc).strftime("compare_%Y%m%d_%H%M%S_%f")
    directory = OUTPUT / "experiments" / name
    directory.mkdir(parents=True)
    config = ekf_config(directory)
    print(f"Input: {bag}\nHasil: {directory}", flush=True)
    print("Replay otomatis." if args.auto else "Tekan Spasi untuk memulai atau menjeda replay.", flush=True)
    prefix = subprocess.check_output(["ros2", "pkg", "prefix", "robot_localization"], text=True).strip()
    children = []
    player = None
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGTERM, interrupted)
    with (directory / "poses.csv").open("w", newline="", buffering=1) as file:
        writer = csv.writer(file)
        writer.writerow(["sim_time_s", "elapsed_s", "phase", "actual_x_m", "actual_y_m", "actual_yaw_deg",
                         *(f"{n}_{field}" for n in ("rf2o", *FILTERS)
                           for field in ("x_m", "y_m", "yaw_deg", "error_xy_m", "error_yaw_deg"))])
        node = Benchmark(reference, bias, variance, writer)
        try:
            adapter = subprocess.Popen([sys.executable, str(HERE / "rf2o-ekf-input.py")], start_new_session=True)
            children.append(adapter)
            for variant in FILTERS:
                children.append(subprocess.Popen([
                    f"{prefix}/lib/robot_localization/ekf_node", "--ros-args",
                    "-r", f"__node:=benchmark_{variant}", "-r", f"odometry/filtered:=/rf2o_benchmark/estimates/{variant}",
                    "--params-file", str(config)
                ], start_new_session=True))
            options = ["--delay", "3", "--disable-keyboard-controls"] if args.auto else ["--start-paused"]
            player = subprocess.Popen([
                "ros2", "bag", "play", str(bag), "--rate", str(args.rate), "--clock", "60", "--topics", *INPUTS,
                "--qos-profile-overrides-path", str(HERE.parent / "ros_stage2/replay-qos.yaml"), *options
            ])
            while player.poll() is None:
                if any(process.poll() is not None for process in children):
                    raise RuntimeError("Salah satu estimator berhenti saat replay.")
                rclpy.spin_once(node, timeout_sec=0.05)
            end = time.monotonic() + 0.5
            while time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=0.05)
        except KeyboardInterrupt:
            pass
        finally:
            if player is not None and player.poll() is None:
                player.send_signal(signal.SIGINT)
            for process in children:
                if process.poll() is None:
                    process.terminate()
            for process in [*children, player]:
                if process is not None:
                    try:
                        process.wait(timeout=4)
                    except subprocess.TimeoutExpired:
                        process.kill()
                        process.wait()
            completed = player is not None and player.returncode == 0 and node.count >= 0.95 * len(reference)
            if node.summary:
                status = "replay selesai" if completed else "replay belum lengkap"
                node.status.publish(String(data=json.dumps({**node.summary, "phase": status})))
                time.sleep(0.2)
            node.destroy_node()
            rclpy.try_shutdown()
    results = {
        "bag": str(bag), "playback_rate": args.rate, "completed": completed, "paired_samples": node.count, "skipped": node.skipped,
        "unprocessed": len(node.reference), "wheel_samples": node.wheel_count,
        "gyro_bias_rad_s": bias, "gyro_variance_rad2_s2": variance, "wheel_sigma_m_s": 0.03,
        "route_legs": {phase: {n: metrics(values) for n, values in leg.items()}
                       for phase, leg in node.leg_errors.items()},
        "variants": {n: {**metrics(errors), "straight": node.straight.get(n)}
                     for n, errors in node.errors.items()},
    }
    (directory / "summary.json").write_text(json.dumps(results, indent=2) + "\n")
    print(f"Ringkasan: {directory / 'summary.json'}\nCSV: {directory / 'poses.csv'}", flush=True)
    return 0 if completed and node.wheel_count > 0 else 1


if __name__ == "__main__":
    raise SystemExit(main())
