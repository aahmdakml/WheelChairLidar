#!/usr/bin/env bash
set -eo pipefail
script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
params_file="${1:-$script_dir/slam_params.yaml}"
if [[ ! -f "$params_file" ]]; then
  echo "Parameter SLAM tidak ditemukan: $params_file" >&2
  exit 2
fi
export GZ_PARTITION="${GZ_PARTITION:-tower2_ky123}"
export ROS_LOG_DIR="${ROS_LOG_DIR:-/tmp/ky123_ros_logs}"
mkdir -p "$ROS_LOG_DIR"
set +u
source /opt/ros/lyrical/setup.bash

if ! ros2 topic list | grep -Fxq /scan; then
  echo "Topic /scan belum ada. Jalankan Gazebo dan ros_stage1 terlebih dahulu." >&2
  exit 1
fi

exec ros2 launch slam_toolbox online_async_launch.py \
  slam_params_file:="$params_file" \
  use_sim_time:=true
