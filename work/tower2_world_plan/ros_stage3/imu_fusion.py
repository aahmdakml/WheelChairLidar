#!/usr/bin/env python3
"""Three-IMU consensus fusion with a localhost-only experiment panel."""

import base64
import json
import math
import os
import signal
import subprocess
import threading
import time
from datetime import datetime, timezone
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import rclpy
import yaml
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.clock import Clock
from rclpy.clock_type import ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Imu, JointState, LaserScan
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool

from imu_fusion_core import ImuSample, fuse


HERE = Path(__file__).resolve().parent
OUTPUTS = HERE.parent.parent.parent / "outputs/tower2_world_v2"
EVENT_LOG = OUTPUTS / "experiments/imu_events.jsonl"
REQUIRED_TOPICS = (
    "/clock", "/scan", "/wheel_states", "/odom", "/odom_gazebo",
    "/odom/encoder_enabled", "/tf", "/tf_static", "/map",
    "/imu_1/raw", "/imu_2/raw", "/imu_3/raw", "/imu/data_fused",
    "/imu/fusion_status", "/imu/safe_action_required",
)


class ImuFusion(Node):
    def __init__(self, replay=False, rf2o=False, rf2o_trial=False):
        super().__init__("ky123_sensor_replay" if replay else "ky123_imu_fusion")
        self.replay = replay
        self.rf2o = rf2o
        self.rf2o_trial = rf2o_trial
        self.recorded_fusion = None
        self.map_cells = None
        self.map_revision = 0
        self.bag_info = None
        self.lock = threading.Lock()
        self.samples: dict[int, ImuSample] = {}
        imu_count = int(os.environ.get("KY123_IMU_COUNT", "3"))
        if imu_count not in (1, 2, 3, 4):
            raise ValueError("KY123_IMU_COUNT must be 1–4")
        self.enabled = {i: i <= imu_count for i in range(1, max(imu_count, 3) + 1)}
        self.last_fused_stamp: int | None = None
        self.telemetry = {}
        self.encoder_enabled = None
        self.trial_lock = threading.Lock()
        self.trial = None
        self.recorder = None
        self.create_subscription(LaserScan, "/scan", self.receive_scan, qos_profile_sensor_data)
        if rf2o:
            self.bag_info = read_bag_info(os.environ.get("KY123_REPLAY_BAG"))
            self.create_subscription(Odometry, "/odom_rf2o", self.receive_rf2o, qos_profile_sensor_data)
            if rf2o_trial:
                qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
                self.create_subscription(String, "/rf2o_trial/status", self.receive_rf2o_trial, qos)
                self.create_subscription(JointState, "/wheel_states", self.receive_wheels, qos_profile_sensor_data)
                self.create_subscription(Imu, "/imu/data_fused", self.receive_replayed_imu, qos_profile_sensor_data)
                for sensor_id in (1, 2, 3):
                    self.create_subscription(
                        Imu, f"/imu_{sensor_id}/raw",
                        lambda msg, sid=sensor_id: self.receive(sid, msg), qos_profile_sensor_data,
                    )
            return
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Bool, "/odom/encoder_enabled", self.receive_mode, qos)
        self.create_subscription(OccupancyGrid, "/map", self.receive_map, qos)
        for message_type, topic, callback in (
            (JointState, "/wheel_states", self.receive_wheels),
            (Odometry, "/odom", self.receive_odom),
        ):
            self.create_subscription(message_type, topic, callback, qos_profile_sensor_data)
        for sensor_id in self.enabled:
            self.create_subscription(
                Imu, f"/imu_{sensor_id}/raw",
                lambda msg, sid=sensor_id: self.receive(sid, msg),
                qos_profile_sensor_data,
            )
        if replay:
            self.bag_info = read_bag_info(os.environ.get("KY123_REPLAY_BAG"))
            self.create_subscription(String, "/imu/fusion_status", self.receive_recorded_fusion, 10)
            self.create_subscription(Imu, "/imu/data_fused", self.receive_replayed_imu, 10)
            self.create_subscription(PoseWithCovarianceStamped, "/pose", self.receive_slam_pose, 10)
            self.create_subscription(Odometry, "/odom_gazebo", self.receive_reference_odom, 10)
            self.create_subscription(Twist, "/cmd_vel_observed", self.receive_command, 10)
            return
        self.encoder_client = self.create_client(SetBool, "/odom/set_encoder")
        self.pub_fused = self.create_publisher(Imu, "/imu/data_fused", 10)
        self.pub_status = self.create_publisher(String, "/imu/fusion_status", 10)
        self.pub_safety = self.create_publisher(Bool, "/imu/safe_action_required", 10)
        self.create_timer(0.05, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info("IMU fusion started; /imu/safe_action_required is advisory only")

    def receive(self, sensor_id: int, msg: Imu):
        sample = ImuSample(
            (msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z),
            (msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z),
            time.monotonic(),
            msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec,
        )
        with self.lock:
            self.samples[sensor_id] = sample

    def receive_map(self, msg):
        info = msg.info
        reading = {
            "width": info.width, "height": info.height,
            "resolution": finite(info.resolution), "frame": msg.header.frame_id,
            **pose_fields(info.origin),
        }
        cells = msg.data.tobytes() if self.replay else None
        with self.lock:
            self.map_revision += 1
            reading["revision"] = self.map_revision
            self.telemetry["map"] = (time.monotonic(), reading)
            self.map_cells = cells

    def replay_grid(self):
        with self.lock:
            if self.map_cells is None:
                return None
            grid = self.telemetry["map"][1]
            cells = self.map_cells
        return {**grid, "cells": base64.b64encode(cells).decode("ascii")}

    def receive_slam_pose(self, msg):
        self.store_reading("slam_pose", {
            "frame": msg.header.frame_id, **pose_fields(msg.pose.pose),
        })

    def receive_reference_odom(self, msg):
        self.store_reading("reference_odom", odom_fields(msg))

    def receive_command(self, msg):
        self.store_reading("command", {
            "linear": finite(msg.linear.x), "angular": finite(msg.angular.z),
        })

    def receive_replayed_imu(self, msg):
        self.store_reading("fused_imu", {
            "gyro": vector_fields(msg.angular_velocity),
            "accel": vector_fields(msg.linear_acceleration),
        })

    def receive_recorded_fusion(self, msg):
        self.recorded_fusion = json.loads(msg.data)

    def receive_mode(self, msg):
        self.encoder_enabled = msg.data

    def set_encoder(self, enabled):
        with self.trial_lock:
            if self.recorder is not None:
                raise RuntimeError("Akhiri trial sebelum mengganti mode encoder.")
            if not self.encoder_client.service_is_ready():
                raise RuntimeError("Service odometri belum siap. Mulai ulang bridge ROS.")
            future = self.encoder_client.call_async(SetBool.Request(data=enabled))
            complete = threading.Event()
            future.add_done_callback(lambda _: complete.set())
            if not complete.wait(timeout=3):
                self.encoder_client.remove_pending_request(future)
                raise RuntimeError("Odometri belum mengonfirmasi perubahan.")
            response = future.result()
            if not response.success:
                raise RuntimeError(response.message)
            self.encoder_enabled = enabled

    def start_trial(self):
        with self.trial_lock:
            if self.recorder is not None:
                raise RuntimeError("Trial masih berjalan.")
            if self.encoder_enabled is None or not self.encoder_client.service_is_ready():
                raise RuntimeError("Mode encoder belum tersedia.")
            mode = "encoder_on" if self.encoder_enabled else "encoder_off"
            name = datetime.now(timezone.utc).strftime("%Y%m%d_%H%M%S_%f_") + mode
            EVENT_LOG.parent.mkdir(parents=True, exist_ok=True)
            log = EVENT_LOG.parent / f"{name}.log"
            script = HERE.parent / "ros_stage2/record-inputs.sh"
            with log.open("a") as output:
                self.recorder = subprocess.Popen(
                    [str(script), name], stdout=output, stderr=subprocess.STDOUT,
                    start_new_session=True,
                )
            self.trial = {"name": name, "state": "starting", "mode": mode, "log": str(log)}
            return name

    def trial_state(self):
        if self.trial is None:
            return None
        trial = dict(self.trial)
        if trial["state"] == "starting" and self.recorder is not None:
            if self.recorder.poll() is not None:
                trial["state"] = "failed"
            else:
                with open(trial["log"], encoding="utf-8", errors="replace") as log:
                    entries = log.read()
                    pending = [
                        topic for topic in REQUIRED_TOPICS
                        if f"Subscribed to topic '{topic}'" not in entries
                    ]
                    if pending:
                        trial["pending_topics"] = pending
                    else:
                        trial["state"] = "recording"
        return trial

    def stop_recorder(self):
        if self.recorder is None:
            return
        recorder = self.recorder
        if recorder.poll() is None:
            recorder.send_signal(signal.SIGINT)
            try:
                recorder.wait(timeout=12)
            except subprocess.TimeoutExpired:
                recorder.kill()
                recorder.wait()
                raise RuntimeError("Recorder gagal menutup bag tepat waktu.")
            finally:
                self.recorder = None
        else:
            self.recorder = None
            raise RuntimeError("Recorder sudah berhenti. Periksa log trial.")
        if recorder.returncode != 0:
            raise RuntimeError("Recorder berhenti dengan error. Periksa log trial.")

    def save_trial_map(self):
        name = self.trial["name"]
        try:
            with open(self.trial["log"], "a") as log:
                result = subprocess.run(
                    [str(HERE.parent / "ros_stage2/save-map.sh"), name],
                    stdout=log, stderr=subprocess.STDOUT, timeout=100,
                )
            return result.returncode == 0
        except (OSError, subprocess.TimeoutExpired):
            return False

    def write_trial_report(self):
        report = Path(self.trial["log"]).with_suffix(".json")
        summary = {**self.trial, "report": str(report)}
        temporary = report.with_suffix(".tmp")
        temporary.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
        temporary.replace(report)
        self.trial = summary

    def finish_trial(self, save_map):
        with self.trial_lock:
            if self.recorder is None:
                raise RuntimeError("Tidak ada trial aktif.")
            self.trial = {**self.trial, "state": "saving"}
            outcomes = {}
            name = self.trial["name"]
            bag = OUTPUTS / "bags" / name
            metadata = bag / "metadata.yaml"
            if save_map and self.recorder.poll() is None:
                outcomes["map_saved"] = self.save_trial_map()
            try:
                self.stop_recorder()
                info = yaml.safe_load(metadata.read_text(encoding="utf-8"))
                rows = info["rosbag2_bagfile_information"]["topics_with_message_count"]
                counts = {row["topic_metadata"]["name"]: row["message_count"] for row in rows}
                outcomes.update(
                    bag_saved=any(counts.values()), bag_path=str(bag),
                    topic_counts=counts,
                    missing_topics=[topic for topic in REQUIRED_TOPICS if not counts.get(topic)],
                )
            except (RuntimeError, OSError, yaml.YAMLError, KeyError, TypeError) as exc:
                outcomes.update(bag_saved=False, error=str(exc))
            self.trial = {**self.trial, **outcomes, "state": "finished"}
            self.write_trial_report()

    def save_finished_map(self):
        with self.trial_lock:
            if not self.trial or self.trial["state"] != "finished":
                raise RuntimeError("Hentikan rekaman sebelum menyimpan peta.")
            if self.trial.get("map_saved"):
                return
            self.trial = {**self.trial, "state": "saving"}
            saved = self.save_trial_map()
            self.trial = {**self.trial, "state": "finished", "map_saved": saved}
            self.write_trial_report()

    def store_reading(self, name, reading):
        with self.lock:
            self.telemetry[name] = (time.monotonic(), reading)

    def receive_scan(self, msg):
        ranges = [
            r if math.isfinite(r) and msg.range_min <= r < msg.range_max else None
            for r in msg.ranges
        ]
        forward = None
        if msg.angle_increment > 0:
            index = round(-msg.angle_min / msg.angle_increment)
            if 0 <= index < len(ranges):
                forward = ranges[index]
        front = [
            value for i, value in enumerate(ranges)
            if abs(msg.angle_min + i * msg.angle_increment) <= math.radians(5)
        ]
        front_hits = [value for value in front if value is not None]
        self.store_reading("scan", {
            "front_samples": len(front), "front_hits": len(front_hits),
            "front_nearest": min(front_hits, default=None),
            "ranges": ranges, "angle_min": msg.angle_min, "angle_max": msg.angle_max,
            "angle_increment": msg.angle_increment, "range_max": msg.range_max,
            "forward": forward,
        })

    def receive_wheels(self, msg):
        wheels = {}
        for index, name in enumerate(msg.name):
            if name not in ("left_drive_joint", "right_drive_joint"):
                continue
            wheels[name] = {
                "position": finite(msg.position[index]) if index < len(msg.position) else None,
                "velocity": finite(msg.velocity[index]) if index < len(msg.velocity) else None,
            }
        if wheels:
            self.store_reading("wheels", wheels)

    def receive_odom(self, msg):
        self.store_reading("odom", odom_fields(msg))

    def receive_rf2o(self, msg):
        self.store_reading("rf2o", {
            **odom_fields(msg),
            "frame": msg.header.frame_id,
            "child_frame": msg.child_frame_id,
        })

    def receive_rf2o_trial(self, msg):
        self.store_reading("rf2o_trial", json.loads(msg.data))

    def panel_state(self):
        payload = (dict(self.recorded_fusion)
                   if self.replay and self.recorded_fusion else self.snapshot()[1])
        with self.lock:
            now = time.monotonic()
            payload["telemetry"] = {
                name: {**values, "age_s": now - received}
                for name, (received, values) in self.telemetry.items()
            }
            if self.replay:
                payload["raw_imu"] = {
                    str(i): {
                        "gyro": [finite(v) for v in sample.gyro],
                        "accel": [finite(v) for v in sample.accel],
                    } for i, sample in self.samples.items()
                }
        payload["replay"] = self.replay
        payload["rf2o"] = self.rf2o
        payload["rf2o_trial"] = self.rf2o_trial
        if self.replay:
            payload["bag"] = self.bag_info
            payload["replay_time_s"] = self.get_clock().now().nanoseconds * 1e-9
        payload["encoder_enabled"] = self.encoder_enabled
        payload["trial"] = self.trial_state()
        return payload

    def set_enabled(self, sensor_id: int, enabled: bool):
        with self.lock:
            if self.enabled[sensor_id] == enabled:
                return
            self.enabled[sensor_id] = enabled
            EVENT_LOG.parent.mkdir(parents=True, exist_ok=True)
            with EVENT_LOG.open("a", encoding="utf-8") as f:
                f.write(json.dumps({
                    "time_utc": datetime.now(timezone.utc).isoformat(),
                    "sim_time_ns": self.get_clock().now().nanoseconds,
                    "sensor": sensor_id, "enabled": enabled,
                }) + "\n")
        self.get_logger().info(f"IMU {sensor_id} {'enabled' if enabled else 'disabled'}")

    def snapshot(self):
        now = time.monotonic()
        with self.lock:
            result = fuse(self.samples, self.enabled, now)
            sensors = {
                str(i): {
                    "enabled": self.enabled[i],
                    "status": result.status[i],
                    "age_s": round(now - self.samples[i].received_at, 3) if i in self.samples else None,
                    "gyro_z": finite(self.samples[i].gyro[2]) if i in self.samples else None,
                } for i in self.enabled
            }
        return result, {
            "state": result.state,
            "accepted": list(result.accepted),
            "safe_action_required": result.safe_action_required,
            "sensors": sensors,
            "gyro": list(result.gyro) if result.gyro else None,
            "accel": list(result.accel) if result.accel else None,
            "note": "Safety request only; motion control is not yet connected to this signal.",
        }

    def tick(self):
        result, payload = self.snapshot()
        self.pub_status.publish(String(data=json.dumps(payload)))
        self.pub_safety.publish(Bool(data=result.safe_action_required))
        if result.gyro is None or result.stamp_ns == self.last_fused_stamp:
            return
        self.last_fused_stamp = result.stamp_ns
        msg = Imu()
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(result.stamp_ns, 1_000_000_000)
        msg.header.frame_id = "base_link"
        # MPU-6050 has no absolute heading. Do not pass Gazebo's ground-truth pose.
        msg.orientation.w = 1.0
        msg.orientation_covariance[0] = -1.0
        msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z = result.gyro
        msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z = result.accel
        # Initial noise floors, not an accuracy claim; tune with measured logs.
        for index in (0, 4, 8):
            msg.angular_velocity_covariance[index] = 0.0001
            msg.linear_acceleration_covariance[index] = 0.01
        self.pub_fused.publish(msg)


def finite(value):
    return value if math.isfinite(value) else None


def vector_fields(vector):
    return [finite(vector.x), finite(vector.y), finite(vector.z)]


def pose_fields(pose):
    q = pose.orientation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))
    return {"x": finite(pose.position.x), "y": finite(pose.position.y), "yaw": finite(yaw)}


def odom_fields(msg):
    return {
        **pose_fields(msg.pose.pose),
        "linear": finite(msg.twist.twist.linear.x), "angular": finite(msg.twist.twist.angular.z),
    }


def read_bag_info(path):
    if not path:
        return None
    bag = Path(path)
    metadata = yaml.safe_load((bag / "metadata.yaml").read_text(encoding="utf-8"))
    info = metadata["rosbag2_bagfile_information"]
    return {
        "name": bag.name,
        "duration_s": info["duration"]["nanoseconds"] / 1e9,
        "start_s": info["starting_time"]["nanoseconds_since_epoch"] / 1e9,
        "topics": [
            {"name": row["topic_metadata"]["name"], "count": row["message_count"]}
            for row in info["topics_with_message_count"]
        ],
    }


def make_handler(node: ImuFusion):
    page = (HERE / "sensor_panel.html").read_text(encoding="utf-8")
    batch_dir = os.environ.get("KY123_NAV_BATCH_DIR")
    batch_file = Path(batch_dir) / "batch.json" if batch_dir else None
    if batch_file:
        page = page.replace("<main>", '<main data-nav-batch="true">', 1)

    class Handler(BaseHTTPRequestHandler):
        def respond(self, code, content, content_type):
            body = content.encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", content_type)
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path == "/":
                self.respond(200, page, "text/html; charset=utf-8")
            elif self.path == "/api/batch" and batch_file:
                try:
                    content = batch_file.read_text(encoding="utf-8")
                except FileNotFoundError:
                    self.respond(503, "Batch belum siap.", "text/plain")
                else:
                    self.respond(200, content, "application/json")
            elif self.path == "/api/state":
                self.respond(200, json.dumps(node.panel_state(), allow_nan=False), "application/json")
            elif self.path == "/api/replay/map" and node.replay:
                grid = node.replay_grid()
                self.respond(200, json.dumps(grid, allow_nan=False), "application/json")
            else:
                self.respond(404, "Not found", "text/plain")

        def do_POST(self):
            if node.replay:
                self.respond(403, '{"error":"Replay hanya baca."}', "application/json")
                return
            if self.path in ("/api/encoder", "/api/trial/start", "/api/trial/finish",
                              "/api/trial/stop", "/api/trial/save-map"):
                self.do_trial_post()
                return
            parts = self.path.strip("/").split("/")
            if len(parts) != 3 or parts[:2] != ["api", "imu"] or parts[2] not in ("1", "2", "3"):
                self.respond(404, "Not found", "text/plain")
                return
            try:
                size = int(self.headers.get("Content-Length", "0"))
                if size > 256 or size <= 0:
                    raise ValueError("Invalid size")
                enabled = json.loads(self.rfile.read(size))["enabled"]
                if type(enabled) is not bool:
                    raise ValueError("enabled must be boolean")
            except (ValueError, KeyError, TypeError, json.JSONDecodeError):
                self.respond(400, "Expected {\"enabled\": true|false}", "text/plain")
                return
            node.set_enabled(int(parts[2]), enabled)
            self.respond(200, json.dumps(node.panel_state(), allow_nan=False), "application/json")

        def do_trial_post(self):
            try:
                if self.headers.get_content_type() != "application/json":
                    raise ValueError("Kirim permintaan sebagai JSON.")
                if self.path == "/api/encoder":
                    size = int(self.headers.get("Content-Length", "0"))
                    if not 0 < size <= 256:
                        raise ValueError("Ukuran permintaan tidak valid.")
                    enabled = json.loads(self.rfile.read(size))["enabled"]
                    if type(enabled) is not bool:
                        raise ValueError("enabled harus boolean.")
                    node.set_encoder(enabled)
                elif self.path == "/api/trial/start":
                    node.start_trial()
                elif self.path == "/api/trial/save-map":
                    node.save_finished_map()
                else:
                    node.finish_trial(save_map=self.path == "/api/trial/finish")
                self.respond(200, json.dumps(node.panel_state(), allow_nan=False), "application/json")
            except (RuntimeError, ValueError, KeyError, TypeError, OSError) as exc:
                self.respond(409, json.dumps({"error": str(exc)}), "application/json")

        def log_message(self, *_args):
            pass

    return Handler


def main():
    rclpy.init()
    rf2o_trial = os.environ.get("KY123_PANEL_RF2O_TRIAL") == "1"
    rf2o = rf2o_trial or os.environ.get("KY123_PANEL_RF2O") == "1"
    node = ImuFusion(replay=rf2o or os.environ.get("KY123_PANEL_REPLAY") == "1",
                     rf2o=rf2o, rf2o_trial=rf2o_trial)
    server = None
    if os.environ.get("KY123_IMU_FUSION_ONLY") != "1":
        port = int(os.environ.get("KY123_IMU_PANEL_PORT", "8765"))
        server = ThreadingHTTPServer(("127.0.0.1", port), make_handler(node))
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        print(f"Panel {'RF2O' if rf2o else 'sensor'}: http://127.0.0.1:{port}", flush=True)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if server is not None:
            server.shutdown()
            server.server_close()
        with node.trial_lock:
            try:
                node.stop_recorder()
            except RuntimeError as exc:
                node.get_logger().error(str(exc))
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
