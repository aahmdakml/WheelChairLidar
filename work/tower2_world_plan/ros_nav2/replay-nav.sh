#!/usr/bin/env bash
set -eo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
root="$here/../../../outputs/tower2_world_v2/experiments/ky123_m1_m6"
case "${1:-}" in
  A8)
    batch=$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["batch"])' "$root/M4/A8r6/mission_metrics.json")
    slot=0
    rate=1
    extra=()
    ;;
  D1|D2|D3)
    batch=$(cat "$root/M5/$1/valid-batch.txt")
    slot="${1#D}"
    rate=.5
    extra=(/batch/scan_supervisor /batch/inject_scan_dropout /batch/raw_scan /batch/nav_cmd_vel)
    ;;
  *)
    echo "Penggunaan: $0 A8|D1|D2|D3 panel|gazebo|rviz|play" >&2
    exit 2
    ;;
esac
bag="$batch/ekf-rf2o-imu1-wheel-off/bag"
test -s "$bag/metadata.yaml" || { echo "Rosbag tidak ditemukan: $bag" >&2; exit 1; }
source /opt/ros/lyrical/setup.bash
export ROS_DOMAIN_ID=$((220 + slot)) ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export ROS_LOG_DIR="${ROS_LOG_DIR:-/tmp/ky123-replay-nav}"
mkdir -p "$ROS_LOG_DIR"

case "${2:-}" in
  panel)
    export KY123_PANEL_REPLAY=1 KY123_NAV_REPLAY=1 KY123_REPLAY_BAG="$bag" KY123_NAV_BATCH_DIR="$batch"
    export KY123_IMU_PANEL_PORT="${KY123_IMU_PANEL_PORT:-$((8792 + slot))}" KY123_NAV_REPLAY_RATE="$rate"
    exec "$here/../ros_stage3/run-imu-panel.sh"
    ;;
  gazebo)
    world="$batch/world.sdf"
    test -s "$world" || { echo "World replay tidak ditemukan: $world" >&2; exit 1; }
    export GZ_PARTITION="ky123_recorded_nav_${slot}_$$"
    echo "Gazebo replay $1 · biarkan Gazebo dalam posisi Pause."
    gz sim "$world" &
    simulator=$!
    python3 "$here/replay_gazebo_pose.py" "$world" &
    relay=$!
    cleanup() {
      kill -INT "$relay" "$simulator" 2>/dev/null || true
      wait "$relay" "$simulator" 2>/dev/null || true
    }
    trap cleanup EXIT
    trap 'exit 130' INT
    trap 'exit 143' TERM
    wait -n "$simulator" "$relay"
    ;;
  rviz)
    export QT_ENABLE_HIGHDPI_SCALING=0 QT_AUTO_SCREEN_SCALE_FACTOR=0 QT_QPA_PLATFORM=xcb
    if [[ "${KY123_RVIZ_SOFTWARE:-0}" == 1 ]]; then export LIBGL_ALWAYS_SOFTWARE=1; fi
    exec rviz2 -d "$batch/rf2o-nav.rviz" --ros-args -p use_sim_time:=true
    ;;
  play)
    echo "Replay $1 · domain $ROS_DOMAIN_ID · ${rate}x. Tekan Spasi untuk mulai atau jeda."
    exec ros2 bag play "$bag" --rate "$rate" --clock 30 --start-paused \
      --qos-profile-overrides-path "$here/../ros_stage2/replay-qos.yaml" \
      --topics /tf /tf_static /scan /gazebo/ky123_pose /nav2/baseline_map /plan /local_costmap/costmap \
        /global_costmap/costmap /batch/goal /batch/actual_path /batch/localized_path /pose /odom /odom_rf2o \
        /imu_1/raw /imu_2/raw /imu_3/raw /imu_4/raw /imu/data_fused /imu/fusion_status /wheel_states /cmd_vel \
        /navigate_to_pose/_action/status /navigate_to_pose/_action/feedback "${extra[@]}" \
      --remap /cmd_vel:=/replay/cmd_vel
    ;;
  *)
    echo "Penggunaan: $0 A8|D1|D2|D3 panel|gazebo|rviz|play" >&2
    exit 2
    ;;
esac
