#!/usr/bin/env bash
set -eo pipefail
script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
if [[ $# -lt 1 || $# -gt 2 || ( $# == 2 && "$2" != --rviz && "$2" != --info ) ]]; then
  echo "Penggunaan: $0 NAMA_BAG_ATAU_PATH [--rviz|--info]" >&2
  exit 2
fi
bag="$1"
if [[ "$bag" != */* ]]; then
  bag="$script_dir/../../../outputs/tower2_world_v2/bags/$bag"
fi
if [[ ! -s "$bag/metadata.yaml" ]]; then
  echo "Bag belum selesai disimpan atau tidak ditemukan: $bag" >&2
  exit 2
fi
if [[ "${2:-}" == --info ]]; then
  export ROS_LOG_DIR="${ROS_LOG_DIR:-/tmp/ky123_ros_logs}"
  mkdir -p "$ROS_LOG_DIR"
  set +u
  source /opt/ros/lyrical/setup.bash
  exec ros2 bag info "$bag"
fi
replay_domain="${KY123_REPLAY_DOMAIN_ID:-43}"
if [[ ! "$replay_domain" =~ ^(0|[1-9][0-9]{0,2})$ ]] ||
   (( replay_domain > 232 )) || [[ "$replay_domain" == "${ROS_DOMAIN_ID:-0}" ]]; then
  echo "Atur KY123_REPLAY_DOMAIN_ID ke domain ROS (0–232) yang berbeda dari sesi aktif." >&2
  exit 2
fi
export ROS_DOMAIN_ID="$replay_domain"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export KY123_PANEL_REPLAY=1
export KY123_REPLAY_BAG="$bag"
export KY123_IMU_PANEL_PORT="${KY123_REPLAY_PORT:-8766}"
export ROS_LOG_DIR="${ROS_LOG_DIR:-/tmp/ky123_ros_logs}"
mkdir -p "$ROS_LOG_DIR"
set +u
source /opt/ros/lyrical/setup.bash

pids=()
cleanup() {
  if (( ${#pids[@]} )); then
    kill "${pids[@]}" 2>/dev/null || true
    wait "${pids[@]}" 2>/dev/null || true
  fi
}
trap cleanup EXIT
"$script_dir/../ros_stage3/run-imu-panel.sh" &
pids+=("$!")
if [[ "${2:-}" == --rviz ]]; then
  "$script_dir/../run-rviz.sh" --replay &
  pids+=("$!")
fi
echo "Replay ROS domain $ROS_DOMAIN_ID · panel http://127.0.0.1:$KY123_IMU_PANEL_PORT"
echo "Replay mulai dalam keadaan dijeda [P]. Fokus terminal ini dan tekan Spasi untuk mulai [R]."
echo "Spasi untuk jeda, Ctrl+C untuk keluar."
ros2 bag play "$bag" --clock 30 --start-paused \
  --qos-profile-overrides-path "$script_dir/replay-qos.yaml" \
  --remap /cmd_vel:=/replay/cmd_vel
