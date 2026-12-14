#!/usr/bin/env bash
set -eo pipefail
script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
map_dir="$script_dir/../../../outputs/tower2_world_v2/maps"
map_name="${1:-tower2_ky123_$(date +%Y%m%d_%H%M%S)}"
if [[ ! "$map_name" =~ ^[A-Za-z0-9_-]+$ ]]; then
  echo "Nama peta hanya boleh berisi huruf, angka, _ atau -." >&2
  exit 2
fi
export ROS_LOG_DIR="${ROS_LOG_DIR:-/tmp/ky123_ros_logs}"
mkdir -p "$ROS_LOG_DIR" "$map_dir"
set +u
source /opt/ros/lyrical/setup.bash

if [[ -n "$(find "$map_dir" -maxdepth 1 -name "$map_name.*" -print -quit)" ]]; then
  echo "Nama peta sudah ada: $map_name. Gunakan nama lain agar hasil lama tidak tertimpa." >&2
  exit 2
fi

if ! timeout 20s ros2 lifecycle get /slam_toolbox 2>/dev/null | grep -q 'active \[3\]'; then
  echo "SLAM Toolbox belum aktif. Jalankan pemetaan sebelum menyimpan peta." >&2
  exit 1
fi

map_base="$map_dir/$map_name"
python3 - "$map_base" <<'PY'
import sys

import rclpy
from slam_toolbox.srv import SerializePoseGraph


def main():
    rclpy.init()
    node = rclpy.create_node("ky123_save_pose_graph")
    try:
        client = node.create_client(SerializePoseGraph, "/slam_toolbox/serialize_map")
        if not client.wait_for_service(timeout_sec=10.0):
            raise RuntimeError("Service /slam_toolbox/serialize_map tidak tersedia")
        request = SerializePoseGraph.Request()
        request.filename = sys.argv[1]
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=60.0)
        if not future.done() or future.result() is None:
            raise RuntimeError("Penyimpanan pose graph gagal atau melewati batas 60 detik")
        if future.result().result != SerializePoseGraph.Response.RESULT_SUCCESS:
            raise RuntimeError(f"SLAM Toolbox mengembalikan kode {future.result().result}")
        print(f"Pose graph tersimpan: {request.filename}")
    except Exception as exc:
        print(f"Gagal menyimpan pose graph: {exc}", file=sys.stderr)
        return 1
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


sys.exit(main())
PY

ros2 run nav2_map_server map_saver_cli -f "$map_base" \
  --ros-args -p use_sim_time:=true
if [[ ! -s "$map_base.yaml" || ! -s "$map_base.pgm" ]]; then
  echo "Occupancy map tidak lengkap; cek log map_saver_cli." >&2
  exit 1
fi
echo "Occupancy map tersimpan: $map_base.yaml dan $map_base.pgm"
echo "Gunakan pose graph dengan nama dasar $map_base untuk localization SLAM Toolbox."
