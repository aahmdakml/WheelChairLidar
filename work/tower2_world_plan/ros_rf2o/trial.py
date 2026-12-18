#!/usr/bin/env python3
"""Run a fixed RF2O validation maneuver in the isolated Gazebo instance."""
import argparse
import csv
import json
import math
import random
import signal
import subprocess
import time
from bisect import bisect_left
from collections import deque
from datetime import datetime, timezone
from pathlib import Path

import rclpy
import yaml
from builtin_interfaces.msg import Time
from geometry_msgs.msg import Point, PoseStamped, Twist
from nav_msgs.msg import Odometry, Path as PathMsg
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from visualization_msgs.msg import Marker

OUTPUT = Path(__file__).resolve().parents[3] / "outputs/tower2_world_v2"
TOPICS = (
    "/clock", "/scan", "/tf_static", "/cmd_vel", "/odom_rf2o", "/gazebo/ky123_pose",
    "/rf2o_trial/status", "/rf2o_trial/rf2o_pose", "/rf2o_trial/actual_pose",
    "/rf2o_trial/rf2o_path", "/rf2o_trial/actual_path",
)
FUSION_TOPICS = (
    "/imu_1/raw", "/imu_2/raw", "/imu_3/raw", "/imu/data_fused", "/imu/fusion_status",
    "/imu/safe_action_required", "/odom_rf2o/ekf_input", "/odometry/filtered", "/tf",
    "/rf2o_trial/ekf_pose", "/rf2o_trial/ekf_path", "/wheel_states",
)
EKF_FIELDS = ("ekf_x_m", "ekf_y_m", "ekf_yaw_deg", "ekf_error_xy_m", "ekf_error_yaw_deg")
FRAME = "rf2o_trial_start"
CSV_FIELDS = (
    "sim_time_s", "elapsed_s", "phase", "rf2o_x_m", "rf2o_y_m", "rf2o_yaw_deg",
    "actual_x_m", "actual_y_m", "actual_yaw_deg", "error_xy_m", "error_yaw_deg",
)


def wrap(angle):
    return math.remainder(angle, math.tau)


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))


def relative(pose, start):
    dx, dy = pose[0] - start[0], pose[1] - start[1]
    c, s = math.cos(start[2]), math.sin(start[2])
    return (c * dx + s * dy, -s * dx + c * dy, wrap(pose[2] - start[2]))


def stamp_ns(stamp):
    return stamp.sec * 10**9 + stamp.nanosec


def message_stamp(ns):
    sec, nanosec = divmod(ns, 10**9)
    return Time(sec=sec, nanosec=nanosec)


def interpolate(samples, stamp):
    end = bisect_left(samples, stamp, key=lambda sample: sample[0])
    if end == len(samples):
        return None
    if samples[end][0] == stamp:
        return samples[end][1]
    if not end or samples[end][0] - samples[end - 1][0] > 200_000_000:
        return None
    (a, p), (b, q) = samples[end - 1:end + 1]
    ratio = (stamp - a) / (b - a)
    return (p[0] + ratio * (q[0] - p[0]), p[1] + ratio * (q[1] - p[1]),
            wrap(p[2] + ratio * wrap(q[2] - p[2])))


def metrics(errors):
    return {
        "max_xy_error_m": max((xy for xy, _ in errors), default=None),
        "rmse_xy_m": (math.sqrt(sum(xy**2 for xy, _ in errors) / len(errors)) if errors else None),
        "max_abs_yaw_error_deg": max((abs(a) for _, a in errors), default=None),
    }


class Trial(Node):
    def __init__(self, turn, writer, fusion):
        super().__init__("ky123_rf2o_trial", parameter_overrides=[
            rclpy.parameter.Parameter("use_sim_time", value=True),
        ])
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status_pub = self.create_publisher(String, "/rf2o_trial/status", qos)
        pairs = ("rf2o", "actual", "ekf") if fusion else ("rf2o", "actual")
        self.pose_pubs = [self.create_publisher(PoseStamped, f"/rf2o_trial/{name}_pose", qos)
                          for name in pairs]
        self.path_pubs = [self.create_publisher(PathMsg, f"/rf2o_trial/{name}_path", qos)
                          for name in pairs]
        self.paths = [PathMsg() for _ in pairs]
        self.drive = self.create_publisher(Twist, "/cmd_vel", 10)
        self.create_subscription(TFMessage, "/gazebo/ky123_pose", self.truth_cb, qos_profile_sensor_data)
        self.create_subscription(Odometry, "/odom_rf2o", self.rf2o_cb, qos_profile_sensor_data)
        self.truth = deque(maxlen=100)
        self.fusion = fusion
        self.filtered = deque(maxlen=150)
        self.ekf_wall = 0.0
        self.imu_status = {}
        self.ekf_errors = []
        self.invalid_ekf = 0
        if fusion:
            self.create_subscription(Odometry, "/odometry/filtered", self.ekf_cb, qos_profile_sensor_data)
            self.create_subscription(String, "/imu/fusion_status", self.imu_status_cb, 10)
        self.pending = deque(maxlen=30)
        self.turns = {"both": [1, -1], "left": [1], "right": [-1]}[turn]
        self.goal_heading = self.turn_start_yaw = 0.0
        self.turn_index = 0
        self.writer = writer
        self.phase = "waiting"
        self.phases = []
        self.origins = None
        self.start_ns = self.phase_ns = None
        self.truth_wall = self.rf2o_wall = 0.0
        self.last_pair = None
        self.errors = []
        self.motion_status = None
        self.rf2o_squared_error = self.ekf_squared_error = 0.0
        self.invalid = self.unpaired = 0

    def truth_cb(self, msg):
        for transform in msg.transforms:
            if transform.child_frame_id == "mysella_ky123":
                t, r = transform.transform.translation, transform.transform.rotation
                values = (t.x, t.y, yaw(r))
                stamp = stamp_ns(transform.header.stamp)
                if all(map(math.isfinite, values)) and (not self.truth or stamp > self.truth[-1][0]):
                    self.truth.append((stamp, values))
                    self.truth_wall = time.monotonic()
                break

    def rf2o_cb(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        values = (p.x, p.y, yaw(q))
        if not all(map(math.isfinite, (*values, q.x, q.y, q.z, q.w))) or not math.isclose(
            math.hypot(q.x, q.y, q.z, q.w), 1.0, abs_tol=0.001
        ):
            self.invalid += 1
            return
        stamp = stamp_ns(msg.header.stamp)
        self.rf2o_wall = time.monotonic()
        self.pending.append((stamp, values))

    def imu_status_cb(self, msg):
        self.imu_status = json.loads(msg.data)

    def ekf_cb(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        pose = (p.x, p.y, yaw(q))
        if not all(map(math.isfinite, (*pose, q.x, q.y, q.z, q.w))) or not math.isclose(
            math.hypot(q.x, q.y, q.z, q.w), 1.0, abs_tol=0.001
        ):
            self.invalid_ekf += 1
            return
        stamp = stamp_ns(msg.header.stamp)
        if not self.filtered or stamp > self.filtered[-1][0]:
            self.filtered.append((stamp, pose))
            self.ekf_wall = time.monotonic()

    def aligned_pairs(self, ready):
        if not self.truth or (self.fusion and not self.filtered):
            return
        truth = list(self.truth)
        filtered = list(self.filtered)
        latest = min(truth[-1][0], filtered[-1][0]) if self.fusion else truth[-1][0]
        while self.pending and self.pending[0][0] <= latest:
            stamp, estimate = self.pending.popleft()
            actual = interpolate(truth, stamp)
            ekf = interpolate(filtered, stamp) if self.fusion else None
            if actual is None or (self.fusion and ekf is None):
                self.unpaired += int(self.origins is not None)
                continue
            if not ready or (self.last_pair and stamp <= self.last_pair["stamp"]):
                continue
            poses = (estimate, actual, ekf) if self.fusion else (estimate, actual)
            if self.origins is None:
                self.origins = poses
                self.start_ns = stamp
                self.transition("diam", stamp)
            self.log_pair(stamp, [relative(p, origin) for p, origin in zip(poses, self.origins)])

    def log_pair(self, stamp, poses):
        est, ref = poses[:2]
        xy = math.hypot(est[0] - ref[0], est[1] - ref[1])
        heading = math.degrees(wrap(est[2] - ref[2]))
        elapsed = (stamp - self.start_ns) / 1e9
        row = [stamp / 1e9, elapsed, self.phase, *est[:2], math.degrees(est[2]),
               *ref[:2], math.degrees(ref[2]), xy, heading]
        self.errors.append((xy, heading))
        self.rf2o_squared_error += xy**2
        self.last_pair = {
            "stamp": stamp, "elapsed_s": elapsed, "rf2o": {"x": est[0], "y": est[1], "yaw": est[2]},
            "actual": {"x": ref[0], "y": ref[1], "yaw": ref[2]},
            "error_xy_m": xy, "error_yaw_deg": heading,
            "rf2o_rmse_m": math.sqrt(self.rf2o_squared_error / len(self.errors)),
        }
        if self.fusion:
            ekf = poses[2]
            ekf_xy = math.hypot(ekf[0] - ref[0], ekf[1] - ref[1])
            ekf_heading = math.degrees(wrap(ekf[2] - ref[2]))
            self.ekf_errors.append((ekf_xy, ekf_heading))
            self.ekf_squared_error += ekf_xy**2
            row.extend((*ekf[:2], math.degrees(ekf[2]), ekf_xy, ekf_heading))
            self.last_pair.update(
                ekf={"x": ekf[0], "y": ekf[1], "yaw": ekf[2]},
                ekf_error_xy_m=ekf_xy, ekf_error_yaw_deg=ekf_heading,
                ekf_rmse_m=math.sqrt(self.ekf_squared_error / len(self.ekf_errors)),
                accepted_imus=self.imu_status.get("accepted", []),
            )
        self.writer.writerow(row)
        for coords, path, pose_pub, path_pub in zip(poses, self.paths, self.pose_pubs, self.path_pubs):
            pose = PoseStamped()
            pose.header.frame_id, pose.header.stamp = FRAME, message_stamp(stamp)
            pose.pose.position.x, pose.pose.position.y = coords[:2]
            pose.pose.orientation.z = math.sin(coords[2] / 2)
            pose.pose.orientation.w = math.cos(coords[2] / 2)
            path.header = pose.header
            path.poses.append(pose)
            pose_pub.publish(pose)
            path_pub.publish(path)
        self.publish_status()

    def publish_status(self, reason=None):
        payload = {"phase": self.phase, **(self.last_pair or {})}
        if self.motion_status is not None:
            payload["motion"] = self.motion_status
        if reason:
            payload["reason"] = reason
        self.status_pub.publish(String(data=json.dumps(payload, allow_nan=False)))

    def transition(self, phase, stamp):
        event = {"phase": phase, "elapsed_s": (stamp - self.start_ns) / 1e9}
        if self.origins and self.truth:
            x, y, heading = relative(self.truth[-1][1], self.origins[1])
            event.update(actual_x_m=x, actual_y_m=y, actual_yaw_deg=math.degrees(heading))
        self.phases.append(event)
        self.phase, self.phase_ns = phase, stamp
        print(f"{event['elapsed_s']:6.2f} s  {phase}", flush=True)
        self.publish_status()

    def command(self, linear=0.0, angular=0.0):
        msg = Twist()
        msg.linear.x, msg.angular.z = linear, angular
        self.drive.publish(msg)

    def prepare_turn(self, stamp, heading):
        self.turn_start_yaw = heading
        turn = self.turns[self.turn_index]
        self.goal_heading = wrap(heading + turn * math.pi / 2)
        self.transition("putar +90°" if turn > 0 else "putar −90°", stamp)

    def check_freshness(self):
        if time.monotonic() - min(self.truth_wall, self.rf2o_wall) > 3:
            raise RuntimeError("Pose Gazebo atau RF2O berhenti diperbarui.")
        if self.fusion and time.monotonic() - self.ekf_wall > 3:
            raise RuntimeError("Pose EKF berhenti diperbarui.")

    def step(self):
        if self.origins is None:
            self.command()
            return
        self.check_freshness()
        ns, truth = self.truth[-1]
        duration = (ns - self.phase_ns) / 1e9
        x, y, heading = relative(truth, self.origins[1])
        if self.phase == "diam" and duration >= 20:
            self.transition("maju 2 m", ns)
        elif self.phase == "maju 2 m":
            if duration > 30 or abs(y) > 0.25 or abs(heading) > math.radians(15):
                raise RuntimeError("Gerak lurus tidak mencapai target dalam batas trial.")
            distance = 2.0 - x
            if distance > 0.005:
                self.command(linear=min(0.18, max(0.045, 0.8 * distance)))
                return
            self.transition("stabil setelah maju", ns)
        elif self.phase == "stabil setelah maju" and duration >= 1:
            self.prepare_turn(ns, heading)
        elif self.phase.startswith("putar"):
            if duration > 20:
                raise RuntimeError("Putaran tidak mencapai target dalam batas trial.")
            remaining = wrap(self.goal_heading - heading)
            if abs(remaining) > math.radians(0.8):
                self.command(angular=math.copysign(min(0.35, max(0.08, abs(remaining))), remaining))
                return
            self.transition("stabil setelah putar", ns)
        elif self.phase == "stabil setelah putar" and duration >= 1:
            self.phases[-1]["actual_turn_deg"] = math.degrees(wrap(heading - self.turn_start_yaw))
            self.turn_index += 1
            if self.turn_index < len(self.turns):
                self.prepare_turn(ns, heading)
            else:
                self.transition("selesai", ns)
        self.command()


class LongRouteTrial(Trial):
    # Coordinates in the Tower 2 world. Y=8.75 centers the west lobby opening.
    WAYPOINTS = (
        ("1 · lorong sisi timur", 23.0, 9.0),
        ("2 · lorong menuju barat", 10.0, 8.75),
        ("3 · masuk lobi barat", 5.0, 8.75),
        ("4 · lurus ke selatan lobi", 5.0, 3.0),
        ("5 · belok ke barat", 3.0, 3.0),
        ("6 · kembali ke utara", 3.0, 8.75),
        ("7 · akhir loop lobi", 5.0, 8.75),
    )

    LINEAR_ACCEL = 0.24
    ANGULAR_ACCEL = 0.75

    def __init__(self, turn, writer, fusion, seed=None):
        super().__init__(turn, writer, fusion)
        self.leg = 0
        self.last_command_ns = None
        self.linear = self.angular = 0.0
        generator = random.Random(seed)
        self.profiles = []
        for label, _x, _y in self.WAYPOINTS:
            factors = [generator.uniform(0.88, 1.12) for _ in range(4)] if seed is not None else [1.0] * 4
            self.profiles.append(dict(
                label=label, speed_m_s=0.32 * factors[0], turn_rad_s=0.42 * factors[1],
                response_s=0.44 * factors[2], dwell_s=0.70 * factors[3],
            ))
        self.motion_status = {"profile": "tanh", "seed": seed, "linear_m_s": 0.0, "angular_rad_s": 0.0}
        self.scans = deque(maxlen=12)
        self.create_subscription(LaserScan, "/scan", self.scans.append, qos_profile_sensor_data)
        self.scan_view = self.create_publisher(Marker, "/rf2o_trial/live_scan", qos_profile_sensor_data)

    def log_pair(self, stamp, poses):
        super().log_pair(stamp, poses)
        scan = next((s for s in reversed(self.scans) if stamp_ns(s.header.stamp) == stamp), None)
        if scan is None:
            return
        x, y, heading = poses[1]
        # The trial bridge defines lidar_link 0.39 m in front of base_link.
        x += 0.39 * math.cos(heading)
        y += 0.39 * math.sin(heading)
        marker = Marker()
        marker.header.frame_id, marker.header.stamp = FRAME, message_stamp(stamp)
        marker.ns, marker.type = "Scan pada pose aktual Gazebo", Marker.POINTS
        marker.pose.orientation.w = 1.0
        marker.scale.x = marker.scale.y = 0.035
        marker.color.r, marker.color.g, marker.color.b, marker.color.a = 0.63, 0.74, 0.82, 0.65
        for index in range(0, len(scan.ranges), 4):
            distance = scan.ranges[index]
            if math.isfinite(distance) and scan.range_min <= distance < scan.range_max:
                angle = heading + scan.angle_min + index * scan.angle_increment
                marker.points.append(Point(x=x + distance * math.cos(angle),
                                           y=y + distance * math.sin(angle), z=0.01))
        self.scan_view.publish(marker)

    @staticmethod
    def approach(current, target, limit, response, dt):
        # Bounded acceleration, with a smooth transition as the target is reached.
        return current + limit * dt * math.tanh((target - current) / (limit * response))

    def smooth_command(self, ns, profile, linear=0.0, angular=0.0):
        if self.last_command_ns == ns:
            return
        dt = min(0.1, max(0.0, (ns - self.last_command_ns) / 1e9)) if self.last_command_ns is not None else 0.0
        self.last_command_ns = ns
        response = profile["response_s"]
        old_linear, old_angular = self.linear, self.angular
        self.linear = self.approach(old_linear, linear, self.LINEAR_ACCEL, response, dt)
        self.angular = self.approach(old_angular, angular, self.ANGULAR_ACCEL, response, dt)
        self.motion_status.update(
            linear_m_s=self.linear, angular_rad_s=self.angular,
            linear_accel_m_s2=(self.linear - old_linear) / dt if dt else 0.0,
            angular_accel_rad_s2=(self.angular - old_angular) / dt if dt else 0.0,
        )
        self.command(self.linear, self.angular)

    def step(self):
        if self.origins is None:
            self.command()
            return
        self.check_freshness()
        ns, (x, y, heading) = self.truth[-1]
        duration = (ns - self.phase_ns) / 1e9
        label, goal_x, goal_y = self.WAYPOINTS[self.leg]
        profile = self.profiles[self.leg]
        if self.phase == "diam":
            if duration >= 20:
                self.transition(label, ns)
            self.smooth_command(ns, profile)
            return
        if self.phase == "stabil " + label:
            stopped = abs(self.linear) < 0.006 and abs(self.angular) < 0.015
            if stopped and duration >= profile["dwell_s"]:
                if self.leg + 1 == len(self.WAYPOINTS):
                    self.transition("selesai", ns)
                else:
                    self.leg += 1
                    self.transition(self.WAYPOINTS[self.leg][0], ns)
            self.smooth_command(ns, profile)
            return
        distance = math.hypot(goal_x - x, goal_y - y)
        if duration > 85:
            raise RuntimeError(f"Waypoint {label} belum tercapai. Sisa {distance:.2f} m.")
        if distance <= 0.065:
            self.transition("stabil " + label, ns)
            self.smooth_command(ns, profile)
            return
        error = wrap(math.atan2(goal_y - y, goal_x - x) - heading)
        # Continuous heading alignment and a smooth speed cap around the west door.
        alignment = 0.5 * (1.0 + math.tanh((math.radians(12) - abs(error)) / math.radians(3)))
        doorway = 0.5 * (math.tanh((x - 7.0) / 0.16) - math.tanh((x - 8.6) / 0.16))
        cruise = profile["speed_m_s"] * (1.0 - doorway) + 0.18 * doorway
        speed = cruise * math.tanh(distance / 0.55) * alignment
        angular = profile["turn_rad_s"] * math.tanh(error / 0.25)
        self.smooth_command(ns, profile, speed, angular)


def interrupted(_signal, _frame):
    raise KeyboardInterrupt


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--turn", choices=("both", "left", "right"), default="both")
    parser.add_argument("--fusion", action="store_true")
    parser.add_argument("--scene", choices=("corridor", "front-wall"))
    parser.add_argument("--route", choices=("short", "long"), default="short")
    parser.add_argument("--seed", type=int, help="Seed profil gerak tanh; kosong untuk nominal.")
    args = parser.parse_args()
    if args.seed is not None and args.route != "long":
        parser.error("--seed hanya digunakan untuk --route long.")
    if args.route == "long" and args.scene != "corridor":
        parser.error("Rute panjang memerlukan --scene corridor dan world standar.")
    topics_to_record = TOPICS + FUSION_TOPICS if args.fusion else TOPICS
    prefix = "rf2o_ekf_" if args.fusion else "rf2o_"
    if args.route == "long":
        prefix += ("long_tanh_nominal_" if args.seed is None else f"long_tanh_seed{args.seed}_")
    name = datetime.now(timezone.utc).strftime(prefix + "%Y%m%d_%H%M%S_%f")
    directory = OUTPUT / "experiments" / name
    directory.mkdir(parents=True)
    bag = OUTPUT / "bags" / name
    log_path = directory / "recorder.log"
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGTERM, interrupted)
    result = "aborted"
    reason = None
    print(f"Bag: {bag}\nHasil: {directory}", flush=True)
    with (directory / "poses.csv").open("w", newline="", buffering=1) as file, log_path.open("w") as log:
        writer = csv.writer(file)
        writer.writerow(CSV_FIELDS + EKF_FIELDS if args.fusion else CSV_FIELDS)
        if args.route == "long":
            run = LongRouteTrial(args.turn, writer, args.fusion, args.seed)
        else:
            run = Trial(args.turn, writer, args.fusion)
        recorder = subprocess.Popen(
            ["ros2", "bag", "record", "--use-sim-time", "--disable-keyboard-controls",
             "-o", str(bag), "--topics", *topics_to_record],
            stdout=log, stderr=subprocess.STDOUT, start_new_session=True,
        )
        try:
            deadline = time.monotonic() + 35
            ready = False
            next_tick = 0.0
            while run.phase != "selesai":
                rclpy.spin_once(run, timeout_sec=0.02)
                now = time.monotonic()
                if recorder.poll() is not None:
                    raise RuntimeError(f"Recorder berhenti. Periksa {log_path}.")
                if not ready:
                    entries = log_path.read_text()
                    ready = all(f"Subscribed to topic '{topic}'" in entries for topic in topics_to_record)
                run.aligned_pairs(ready)
                if run.origins is None and now > deadline:
                    raise RuntimeError("Data atau recorder belum siap. Cek Play, bridge, dan log recorder.")
                if now >= next_tick:
                    run.step()
                    next_tick = now + 0.05
            result = "completed"
        except (KeyboardInterrupt, RuntimeError) as exc:
            reason = str(exc) or "Dihentikan pengguna"
            run.phase = "dibatalkan"
        finally:
            for _ in range(3):
                run.command()
                run.publish_status(reason)
                time.sleep(0.06)
            if recorder.poll() is None:
                recorder.send_signal(signal.SIGINT)
                try:
                    recorder.wait(timeout=12)
                except subprocess.TimeoutExpired:
                    recorder.kill()
                    recorder.wait()
            run.destroy_node()
            rclpy.try_shutdown()

    metadata = bag / "metadata.yaml"
    topics = {}
    if metadata.is_file():
        info = yaml.safe_load(metadata.read_text())["rosbag2_bagfile_information"]
        topics = {row["topic_metadata"]["name"]: row["message_count"]
                  for row in info["topics_with_message_count"]}
    missing = [topic for topic in topics_to_record if not topics.get(topic)]
    summary = {
        "result": result, "reason": reason, "bag": str(bag), "turn": args.turn,
        "bag_complete": recorder.returncode == 0 and not missing,
        "missing_topics": missing, "topic_counts": topics, "phases": run.phases,
        "paired_samples": len(run.errors), "invalid_rf2o": run.invalid, "unpaired_rf2o": run.unpaired,
        **metrics(run.errors),
        "fusion": args.fusion, "scene": args.scene, "route": args.route,
        "last_comparison": run.last_pair,
    }
    if args.route == "long":
        summary["motion"] = {"profile": "tanh", "seed": args.seed, "segments": run.profiles,
                             "linear_accel_limit_m_s2": run.LINEAR_ACCEL,
                             "angular_accel_limit_rad_s2": run.ANGULAR_ACCEL}
    if args.fusion:
        summary["ekf"] = {**metrics(run.ekf_errors), "invalid": run.invalid_ekf}
    (directory / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    print(f"{result}: {reason or 'manuver selesai'} · bag lengkap={summary['bag_complete']}")
    if metadata.is_file():
        print(f"Rosbag: {bag}")
    print(f"CSV pose: {directory / 'poses.csv'}")
    print(f"Ringkasan: {directory / 'summary.json'}", flush=True)
    return 0 if result == "completed" and summary["bag_complete"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
