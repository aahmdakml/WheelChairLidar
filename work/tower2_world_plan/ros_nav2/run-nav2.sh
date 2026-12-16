#!/usr/bin/env bash
set -eo pipefail
script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export ROS_LOG_DIR="${ROS_LOG_DIR:-/tmp/ky123_ros_logs}"
mkdir -p "$ROS_LOG_DIR"
set +u
source /opt/ros/lyrical/setup.bash

python3 - "$script_dir" <<'PY'
import sys
import time
from pathlib import Path

import rclpy
from lifecycle_msgs.srv import GetState
from rcl_interfaces.srv import GetParameters
from rclpy.duration import Duration
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformListener


def check(node):
    expected = Path(sys.argv[1]).resolve().parents[2] / (
        "outputs/tower2_world_v2/maps/20261216_141104_241199_encoder_on"
    )
    if not expected.with_suffix(".yaml").is_file() or not expected.with_suffix(".pgm").is_file():
        raise RuntimeError(f"Peta YAML/PGM baseline tidak tersedia: {expected}")
    encoder = None

    def receive(msg):
        nonlocal encoder
        encoder = msg.data

    node.create_subscription(
        Bool, "/odom/encoder_enabled", receive,
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
    )
    buffer = Buffer(cache_time=Duration(seconds=5))
    listener = TransformListener(buffer, node)
    state = node.create_client(GetState, "/slam_toolbox/get_state")
    params = node.create_client(GetParameters, "/slam_toolbox/get_parameters")
    deadline = time.monotonic() + 15.0
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.2)
        if encoder is not None and state.service_is_ready() and params.service_is_ready():
            if buffer.can_transform("map", "lidar_link", Time()):
                break
    else:
        raise RuntimeError("Localization atau TF belum siap. Cek Gazebo Play, bridge, dan run-localization.sh.")
    if not encoder:
        raise RuntimeError("Encoder OFF. Nyalakan encoder sebelum uji Nav2.")

    def call(client, request):
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=3)
        if not future.done() or future.result() is None:
            raise RuntimeError("SLAM Toolbox tidak merespons pemeriksaan Nav2.")
        return future.result()

    if call(state, GetState.Request()).current_state.label != "active":
        raise RuntimeError("SLAM Toolbox belum active.")
    values = call(params, GetParameters.Request(names=["mode", "map_file_name"])).values
    if len(values) != 2 or values[0].string_value != "localization" or (
        Path(values[1].string_value).resolve() != expected
    ):
        raise RuntimeError("Nav2 memerlukan run-localization.sh dengan pose graph baseline.")
    print("Nav2: localization baseline aktif, encoder ON, TF map → lidar_link siap.", flush=True)


rclpy.init(args=[])
node = rclpy.create_node("ky123_nav2_preflight")
try:
    check(node)
except RuntimeError as exc:
    sys.exit(str(exc))
finally:
    node.destroy_node()
    rclpy.try_shutdown()
PY

exec ros2 launch "$script_dir/ky123_nav2.launch.py"
