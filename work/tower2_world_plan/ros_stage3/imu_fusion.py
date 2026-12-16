#!/usr/bin/env python3
"""Three-IMU consensus fusion with a localhost-only experiment panel."""

import json
import os
import threading
import time
from datetime import datetime, timezone
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import rclpy
from rclpy.clock import Clock
from rclpy.clock_type import ClockType
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, String

from imu_fusion_core import ImuSample, fuse


HERE = Path(__file__).resolve().parent
EVENT_LOG = HERE.parent.parent.parent / "outputs/tower2_world_v2/experiments/imu_events.jsonl"


class ImuFusion(Node):
    def __init__(self):
        super().__init__("ky123_imu_fusion")
        self.lock = threading.Lock()
        self.samples: dict[int, ImuSample] = {}
        self.enabled = {1: True, 2: True, 3: True}
        self.last_fused_stamp: int | None = None
        self.latest_state: dict = {}
        self.pub_fused = self.create_publisher(Imu, "/imu/data_fused", 10)
        self.pub_status = self.create_publisher(String, "/imu/fusion_status", 10)
        self.pub_safety = self.create_publisher(Bool, "/imu/safe_action_required", 10)
        for sensor_id in (1, 2, 3):
            self.create_subscription(
                Imu, f"/imu_{sensor_id}/raw",
                lambda msg, sid=sensor_id: self.receive(sid, msg),
                qos_profile_sensor_data,
            )
        self.create_timer(0.05, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info("Three-IMU fusion started; /imu/safe_action_required is advisory only")

    def receive(self, sensor_id: int, msg: Imu):
        sample = ImuSample(
            (msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z),
            (msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z),
            time.monotonic(),
            msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec,
        )
        with self.lock:
            self.samples[sensor_id] = sample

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
                    "gyro_z": round(self.samples[i].gyro[2], 4) if i in self.samples else None,
                } for i in (1, 2, 3)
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
        self.latest_state = payload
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


PAGE = """<!doctype html><html lang="id"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>KY123 · IMU</title><style>body{font:16px system-ui;background:#101820;color:#eef5fa;max-width:760px;margin:3rem auto;padding:0 1rem}h1{font-size:1.7rem}.card{background:#202e39;padding:1rem 1.3rem;margin:1rem 0;border-radius:12px;display:flex;justify-content:space-between;align-items:center}.muted{color:#a9b9c4}.healthy{color:#64dc91}.degraded{color:#ffca67}.fault{color:#ff7979}button{border:0;border-radius:8px;padding:.6rem 1rem;cursor:pointer;font-weight:600}button.on{background:#297b50;color:white}button.off{background:#ad5149;color:white}code{color:#afe0fa}</style>
<h1>KY123 · tiga IMU</h1><p>Simulasi MPU-6050 di bawah dudukan. Panel lokal untuk uji hidup/mati tiap sensor.</p>
<h2 id="summary">Memuat…</h2><p id="detail" class="muted"></p><div id="sensors"></div>
<p class="muted">Jika hanya satu IMU valid, data tetap terbit dalam mode degraded. Sinyal safe action masih diagnostik; belum mengerem kursi secara otomatis.</p>
<script>async function toggle(id,on){await fetch('/api/imu/'+id,{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({enabled:on})});await refresh()}
async function refresh(){try{const s=await(await fetch('/api/state')).json();document.getElementById('summary').innerHTML='Status: <span class="'+s.state+'">'+s.state+'</span>';document.getElementById('detail').textContent='Dipakai: '+(s.accepted.join(', ')||'tidak ada')+' · Safe action: '+(s.safe_action_required?'diminta':'tidak');document.getElementById('sensors').innerHTML=Object.entries(s.sensors).map(([id,x])=>'<div class="card"><div><b>IMU '+id+'</b><br><span class="muted">'+x.status+' · umur '+(x.age_s===null?'—':x.age_s+' s')+' · gyro Z '+(x.gyro_z===null?'—':x.gyro_z+' rad/s')+'</span></div><button class="'+(x.enabled?'on':'off')+'" onclick="toggle('+id+','+(!x.enabled)+')">'+(x.enabled?'ON':'OFF')+'</button></div>').join('')}catch(e){document.getElementById('summary').textContent='Koneksi panel terputus'}}refresh();setInterval(refresh,500)</script></html>"""


def make_handler(node: ImuFusion):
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
                self.respond(200, PAGE, "text/html; charset=utf-8")
            elif self.path == "/api/state":
                self.respond(200, json.dumps(node.snapshot()[1]), "application/json")
            else:
                self.respond(404, "Not found", "text/plain")

        def do_POST(self):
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
            self.respond(200, json.dumps(node.snapshot()[1]), "application/json")

        def log_message(self, *_args):
            pass

    return Handler


def main():
    rclpy.init()
    node = ImuFusion()
    port = int(os.environ.get("KY123_IMU_PANEL_PORT", "8765"))
    server = ThreadingHTTPServer(("127.0.0.1", port), make_handler(node))
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    print(f"IMU panel: http://127.0.0.1:{port}", flush=True)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        server.shutdown()
        server.server_close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
