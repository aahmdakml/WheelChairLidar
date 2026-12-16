#!/usr/bin/env bash
set -eo pipefail
script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
if [[ $# -ne 0 && $# -ne 1 && $# -ne 4 ]]; then
  echo "Penggunaan: $0 [NAMA_TRIAL_ATAU_PATH_BASIS [X Y YAW_RAD]]" >&2
  exit 2
fi
map_base="${1:-20261216_141104_241199_encoder_on}"
if [[ "$map_base" != */* ]]; then
  map_base="$script_dir/../../../outputs/tower2_world_v2/maps/$map_base"
fi
if [[ ! -s "$map_base.posegraph" || ! -s "$map_base.data" ]]; then
  echo "Pasangan .posegraph dan .data tidak ditemukan: $map_base" >&2
  exit 2
fi

export ROS_LOG_DIR="${ROS_LOG_DIR:-/tmp/ky123_ros_logs}"
mkdir -p "$ROS_LOG_DIR"
set +u
source /opt/ros/lyrical/setup.bash
params_file="$(mktemp --suffix=.yaml)"
trap 'rm -f -- "$params_file"' EXIT

python3 - "$script_dir/slam_params.yaml" "$params_file" "$map_base" "${2:-0}" "${3:-0}" "${4:-0}" <<'PY'
import math
from pathlib import Path
import sys
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_srvs.srv import SetBool
import yaml


def main():
    profile, target, map_base, *pose = sys.argv[1:]
    initial_pose = [float(value) for value in pose]
    if not all(math.isfinite(value) for value in initial_pose):
        raise RuntimeError("Pose awal harus berisi angka terhingga.")
    config = yaml.safe_load(Path(profile).read_text())
    parameters = config["slam_toolbox"]["ros__parameters"]
    parameters.update(
        mode="localization",
        map_file_name=str(Path(map_base).resolve()),
        map_start_pose=initial_pose,
        map_start_at_dock=False,
        use_map_saver=False,
        enable_interactive_mode=False,
        scan_buffer_size=3,
        stack_size_to_use=40000000,
    )

    rclpy.init(args=[])
    node = rclpy.create_node("ky123_localization_preflight")
    try:
        seen = set()

        def receive_scan(msg):
            if msg.ranges and msg.header.frame_id == "lidar_link":
                seen.add("scan")

        node.create_subscription(LaserScan, "/scan", receive_scan, qos_profile_sensor_data)
        client = node.create_client(SetBool, "/odom/set_encoder")
        deadline = time.monotonic() + 12
        while time.monotonic() < deadline and (not seen or not client.service_is_ready()):
            rclpy.spin_once(node, timeout_sec=0.2)
        if not seen or not client.service_is_ready():
            raise RuntimeError("Butuh /scan aktif dan service encoder. Jalankan Gazebo (Play) dan bridge ROS.")
        if (
            ("slam_toolbox", "/") in node.get_node_names_and_namespaces()
        ):
            raise RuntimeError("SLAM Toolbox sudah berjalan. Tutup sesi mapping/localization lama.")
        future = client.call_async(SetBool.Request(data=True))
        rclpy.spin_until_future_complete(node, future, timeout_sec=4)
        if not future.done() or future.result() is None or not future.result().success:
            raise RuntimeError("Encoder ON belum dikonfirmasi oleh node odometri.")
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

    Path(target).write_text(yaml.safe_dump(config, sort_keys=False))
    print(f"Encoder ON · Localization: {parameters['map_file_name']} · Pose awal: {initial_pose}", flush=True)


try:
    main()
except (RuntimeError, ValueError, OSError) as exc:
    sys.exit(str(exc))
PY

ros2 launch slam_toolbox localization_launch.py slam_params_file:="$params_file" use_sim_time:=true
