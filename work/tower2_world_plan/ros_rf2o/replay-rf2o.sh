#!/usr/bin/env bash
set -eo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
workspace="${KY123_RF2O_WS:-$here/../../../outputs/tower2_world_v2/experiments/rf2o_ws}"
domain="${KY123_RF2O_DOMAIN_ID:-44}"
bag_default="$here/../../../outputs/tower2_world_v2/bags/20261216_161925_003936_encoder_on"

if [[ ! "$domain" =~ ^[1-9][0-9]{0,2}$ ]] || (( domain > 232 )); then
  echo "KY123_RF2O_DOMAIN_ID harus di antara 1 dan 232." >&2
  exit 2
fi
export ROS_DOMAIN_ID="$domain"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export ROS_LOG_DIR="${ROS_LOG_DIR:-/tmp/ky123-rf2o-logs}"
mkdir -p "$ROS_LOG_DIR"
source /opt/ros/lyrical/setup.bash

case "${1:-}" in
  node)
    if [[ ! -f "$workspace/install/local_setup.bash" ]]; then
      echo "Jalankan $here/build-rf2o.sh terlebih dahulu." >&2
      exit 1
    fi
    source "$workspace/install/local_setup.bash"
    echo "RF2O · ROS domain $domain · keluaran /odom_rf2o"
    exec "$(ros2 pkg prefix rf2o_laser_odometry)/lib/rf2o_laser_odometry/rf2o_laser_odometry_node" \
      --ros-args -r CLaserOdometry2DNode:__node:=ky123_rf2o --params-file "$here/rf2o.yaml" \
      --log-level ky123_rf2o:=warn --log-level CLaserOdometry2D:=warn
    ;;
  bag|panel)
    mode="$1"
    bag="${2:-$bag_default}"
    if (( $# >= 2 )); then shift 2; else shift; fi
    if [[ ! -s "$bag/metadata.yaml" ]]; then
      echo "Bag tidak ditemukan atau belum selesai: $bag" >&2
      exit 2
    fi
    if [[ "$mode" == panel ]]; then
      export KY123_PANEL_RF2O=1
      export KY123_REPLAY_BAG="$(realpath "$bag")"
      export KY123_IMU_PANEL_PORT="${KY123_RF2O_PANEL_PORT:-8767}"
      echo "Panel RF2O · ROS domain $domain"
      exec "$here/../ros_stage3/run-imu-panel.sh"
    fi
    if (( $# == 0 )); then
      echo "Replay · ROS domain $domain · tekan Spasi untuk mulai atau jeda."
      set -- --start-paused
    fi
    exec ros2 bag play "$bag" --clock 30 --topics /scan /tf_static \
      --qos-profile-overrides-path "$here/../ros_stage2/replay-qos.yaml" "$@"
    ;;
  check)
    shift
    exec python3 "$here/check-rf2o.py" "$@"
    ;;
  *)
    echo "Penggunaan: $0 node | bag [PATH] | panel [PATH] | check [--seconds 60]" >&2
    exit 2
    ;;
esac
