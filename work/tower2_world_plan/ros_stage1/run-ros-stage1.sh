#!/usr/bin/env bash
set -eo pipefail
script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export GZ_PARTITION="${GZ_PARTITION:-tower2_ky123}"
export ROS_LOG_DIR="${ROS_LOG_DIR:-/tmp/ky123_ros_logs}"
mkdir -p "$ROS_LOG_DIR"
set +u
source /opt/ros/lyrical/setup.bash

if ! gz service -l | grep -Fxq /world/tower2_floor2_v2_with_ky123/control; then
  echo "Jalankan run-with-ky123.sh dan klik Play lebih dahulu." >&2
  exit 1
fi

ros2 run ros_gz_bridge parameter_bridge --ros-args \
  -p "config_file:=$script_dir/bridge.yaml" &
bridge_pid=$!
ros2 run tf2_ros static_transform_publisher \
  --x 0.39 --y 0 --z 0.70 --roll 0 --pitch 0 --yaw 0 \
  --frame-id base_link --child-frame-id lidar_link &
static_pid=$!
python3 "$script_dir/odom_tf.py" --ros-args -p use_sim_time:=true &
odom_pid=$!

cleanup() {
  kill "$bridge_pid" "$static_pid" "$odom_pid" 2>/dev/null || true
  wait "$bridge_pid" "$static_pid" "$odom_pid" 2>/dev/null || true
}
trap cleanup EXIT INT TERM
echo "ROS tahap 1 aktif: /clock /scan /odom /cmd_vel dan TF odom -> base_link -> lidar_link"
wait -n "$bridge_pid" "$static_pid" "$odom_pid"
