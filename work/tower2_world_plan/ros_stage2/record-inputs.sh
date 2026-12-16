#!/usr/bin/env bash
set -eo pipefail

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
bag_dir="$script_dir/../../../outputs/tower2_world_v2/bags"
bag_name="${1:-tower2_ky123_$(date +%Y%m%d_%H%M%S)}"
if [[ ! "$bag_name" =~ ^[A-Za-z0-9_-]+$ ]]; then
  echo "Nama rekaman hanya boleh berisi huruf, angka, _ atau -." >&2
  exit 2
fi
if [[ -e "$bag_dir/$bag_name" ]]; then
  echo "Rekaman sudah ada: $bag_dir/$bag_name" >&2
  exit 2
fi

export ROS_LOG_DIR="${ROS_LOG_DIR:-/tmp/ky123_ros_logs}"
mkdir -p "$ROS_LOG_DIR" "$bag_dir"
set +u
source /opt/ros/lyrical/setup.bash

if ! ros2 topic list --no-daemon --spin-time 2 | grep -Fxq /scan; then
  echo "Topic /scan belum ada. Jalankan Gazebo dan bridge ROS lebih dahulu." >&2
  exit 1
fi

echo "Merekam input sensor dan TF ke $bag_dir/$bag_name"
echo "Mulai sebelum kursi bergerak; tekan Ctrl+C setelah kembali ke titik awal."
exec ros2 bag record --use-sim-time --include-hidden-topics -o "$bag_dir/$bag_name" \
  --actions /navigate_to_pose \
  --topics /clock /scan /odom /tf /tf_static /cmd_vel /cmd_vel_observed /wheel_states /odom_gazebo /odom/encoder_enabled /map \
  /imu_1/raw /imu_2/raw /imu_3/raw /imu/data_fused \
  /imu/fusion_status /imu/safe_action_required \
  /pose /map_metadata /map_updates /slam_toolbox/graph_visualization /diagnostics \
  /gazebo/ky123_pose /plan
