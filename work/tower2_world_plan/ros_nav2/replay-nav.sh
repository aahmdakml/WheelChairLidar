#!/usr/bin/env bash
set -eo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
root="$here/../../../outputs/tower2_world_v2/experiments/ky123_m1_m6"
domain_base=220
variant=ekf-rf2o-imu1-wheel-off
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
  R1-31[1-9]|R9-31[1-9]|R1-320|R9-320|R1-301|R9-301)
    seed="${1#*-}"
    domain_base=36
    slot=$((70 + (seed-301)%10))
    rate="${KY123_RCL_REPLAY_RATE:-4}"
    variant=ekf-rf2o-imu3-wheel-off
    condition=nominal
    if [[ "$1" == R9-* ]]; then condition=A10; slot=$((slot+10)); fi
    suite="${KY123_RCL_SUITE:-}"
    if [[ -z "$suite" ]]; then suite=$(cat "$root/M6-R1-R9/latest.txt"); fi
    batch=$(cat "$suite/$condition-$seed/batch.txt")
    export KY123_NAV_TRIAL_METRICS="$suite/$condition-$seed/metrics.json"
    extra=(/batch/raw_scan /batch/scan_supervisor /batch/nav_cmd_vel /batch/route_events)
    ;;
  R5-*-33[1-9]|R5-*-340)
    trial="${1#R5-}"
    seed="${trial##*-}"
    condition="${trial%-*}"
    case "$condition" in
      baseline) mode=0 ;;
      noise) mode=1 ;;
      pose) mode=2 ;;
      combined) mode=3 ;;
      *) echo "Kondisi R5 tidak dikenal: $condition" >&2; exit 2 ;;
    esac
    domain_base=36
    slot=$((100 + 10*mode + seed - 331))
    rate="${KY123_RCL_REPLAY_RATE:-4}"
    variant=ekf-rf2o-imu3-wheel-off
    suite="${KY123_M6_R5_SUITE:-}"
    if [[ -z "$suite" ]]; then suite=$(cat "$root/M6-R5/latest.txt"); fi
    batch=$(cat "$suite/$trial/batch.txt")
    export KY123_NAV_TRIAL_METRICS="$suite/$trial/metrics.json"
    extra=(/batch/raw_scan /batch/scan_supervisor /batch/nav_cmd_vel /batch/route_events)
    ;;
  R6-*-33[1-9]|R6-*-340)
    trial="${1#R6-}"
    seed="${trial##*-}"
    condition="${trial%-*}"
    case "$condition" in
      baseline) mode=0 ;;
      loaded) mode=1 ;;
      *) echo "Kondisi R6 tidak dikenal: $condition" >&2; exit 2 ;;
    esac
    domain_base=40
    slot=$((140 + 10*mode + seed - 331))
    rate="${KY123_RCL_REPLAY_RATE:-4}"
    variant=ekf-rf2o-imu3-wheel-off
    suite="${KY123_M6_R6_SUITE:-}"
    if [[ -z "$suite" ]]; then suite=$(cat "$root/M6-R6/latest.txt"); fi
    batch=$(cat "$suite/$trial/batch.txt")
    export KY123_NAV_TRIAL_METRICS="$suite/$trial/r6-metrics.json"
    extra=(/batch/raw_scan /batch/scan_supervisor /batch/nav_cmd_vel /batch/route_events)
    ;;
  M6-endurance)
    domain_base=36
    slot=90
    rate="${KY123_M6_ENDURANCE_REPLAY_RATE:-4}"
    variant=ekf-rf2o-imu3-wheel-off
    suite="${KY123_M6_ENDURANCE_SUITE:-}"
    if [[ -z "$suite" ]]; then suite=$(cat "$root/M6-Endurance/latest.txt"); fi
    batch=$(cat "$suite/batch.txt")
    if [[ -s "$suite/metrics.json" ]]; then export KY123_NAV_TRIAL_METRICS="$suite/metrics.json"; fi
    extra=(/batch/raw_scan /batch/scan_supervisor /batch/nav_cmd_vel /batch/route_events)
    ;;
  M6-dropout-20[123]|M6-tf-loss-20[123])
    trial="${1#M6-}"
    seed="${trial##*-}"
    domain_base=90
    slot=$((60 + seed - 201))
    rate=1
    variant=ekf-rf2o-imu3-wheel-off
    suite="${KY123_M6_SUITE:-}"
    if [[ -z "$suite" ]]; then suite=$(cat "$root/M6-R7-R8/latest.txt"); fi
    batch=$(cat "$suite/$trial/batch.txt")
    export KY123_NAV_TRIAL_METRICS="$suite/$trial/metrics.json"
    extra=(/batch/raw_scan /batch/scan_supervisor /batch/nav_cmd_vel /batch/recovery_events /batch/previous_goal_terminal)
    if [[ "$trial" == tf-loss-* ]]; then
      slot=$((slot+3))
      extra+=(/batch/inject_estimator_fault /batch/tf_pristine)
    else
      extra+=(/batch/inject_scan_dropout)
    fi
    ;;
  F[012]-nominal|F[012]-dropout|F[012]-delay-jitter|F[012]-quality|F[012]-imu-loss|F[012]-imu-bias|F[012]-odom-stop|F[012]-odom-freeze|F[012]-tf-loss|F[012]-planner-error|F[012]-controller-error|F[012]-no-progress|F[012]-node-hang|F[012]-command-stale|F[012]-controller-crash)
    mode="${1:1:1}"
    index=latest
    slot=$((4 + 2*mode))
    rate=1
    case "$1" in
      *-dropout) slot=$((slot+1)); rate=.5 ;;
      *-delay-jitter|*-quality)
        index=latest-degradation
        domain_base=190
        slot=$((10 + 2*mode))
        rate=.5
        if [[ "$1" == *-quality ]]; then slot=$((slot+1)); fi
        ;;
      *-imu-loss|*-imu-bias)
        index=latest-imu
        domain_base=170
        slot=$((16 + 2*mode))
        rate=.5
        variant=ekf-rf2o-imu3-wheel-off
        if [[ "$1" == *-imu-bias ]]; then slot=$((slot+1)); fi
        ;;
      *-odom-stop|*-odom-freeze|*-tf-loss)
        index=latest-estimator
        domain_base=150
        slot=$((22 + 3*mode))
        rate=.5
        variant=ekf-rf2o-imu3-wheel-off
        case "$1" in
          *-odom-freeze) slot=$((slot+1)) ;;
          *-tf-loss) slot=$((slot+2)) ;;
        esac
        ;;
      *-planner-error|*-controller-error|*-no-progress)
        index=latest-navigation
        domain_base=130
        slot=$((31 + 3*mode))
        rate=1
        variant=ekf-rf2o-imu3-wheel-off
        case "$1" in
          *-controller-error) slot=$((slot+1)) ;;
          *-no-progress) slot=$((slot+2)) ;;
        esac
        ;;
      *-node-hang|*-command-stale|*-controller-crash)
        index=latest-watchdog
        domain_base=110
        slot=$((40 + 2*mode))
        rate=.5
        variant=ekf-rf2o-imu3-wheel-off
        if [[ "$1" == *-command-stale ]]; then slot=$((slot+1)); fi
        if [[ "$1" == *-controller-crash ]]; then index=latest-crash; domain_base=100; fi
        ;;
    esac
    suite="${KY123_M5_SUITE:-}"
    if [[ -z "$suite" ]]; then suite=$(cat "$root/M5-full/$index.txt"); fi
    if [[ -s "$suite/$1/batch.txt" ]]; then
      batch=$(cat "$suite/$1/batch.txt")
    else
      batch=$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["batch"])' "$suite/$1/result.json")
    fi
    export KY123_NAV_TRIAL_METRICS="$suite/$1/metrics.json"
    extra=(/batch/raw_scan)
    if [[ "$index" == latest-imu ]]; then
      extra+=(/batch/inject_imu_fault /batch/imu_1_pristine /imu/safe_action_required)
    elif [[ "$index" == latest-estimator ]]; then
      extra+=(/batch/inject_estimator_fault)
      if [[ "$1" == *-tf-loss ]]; then extra+=(/batch/tf_pristine); else extra+=(/batch/odom_pristine); fi
    elif [[ "$index" == latest-navigation ]]; then
      extra+=(/batch/nav_fault_result)
      if [[ "$1" == *-no-progress ]]; then extra+=(/batch/inject_motion_stall /batch/bridge_cmd_vel); fi
    elif [[ "$index" == latest-watchdog || "$index" == latest-crash ]]; then
      extra+=(/batch/inject_command_fault /batch/drive_trial_active /batch/controller_cmd /batch/stamped_cmd /batch/nav_fault_result)
      if [[ "$mode" != 0 ]]; then extra+=(/batch/command_guard); fi
      if [[ "$index" == latest-crash ]]; then extra+=(/batch/controller_process_event); fi
    else
      extra+=(/batch/inject_scan_dropout)
    fi
    if [[ "$index" != latest-watchdog && "$index" != latest-crash ]]; then
      if [[ "$mode" != 0 ]]; then extra+=(/batch/scan_supervisor); fi
      if [[ "$mode" == 2 ]]; then extra+=(/batch/nav_cmd_vel); fi
    fi
    ;;
  *)
    echo "Penggunaan: $0 A8|D1|D2|D3|R{1,9}-{311..320}|R5-{baseline,noise,pose,combined}-{331..340}|R6-{baseline,loaded}-{331..340}|M6-endurance|M6-{dropout,tf-loss}-{201,202,203}|F{0,1,2}-{nominal,dropout,delay-jitter,quality,imu-loss,imu-bias,odom-stop,odom-freeze,tf-loss,planner-error,controller-error,no-progress,node-hang,command-stale,controller-crash} panel|gazebo|rviz|play" >&2
    exit 2
    ;;
esac
bag="$batch/$variant/bag"
test -s "$bag/metadata.yaml" || { echo "Rosbag tidak ditemukan: $bag" >&2; exit 1; }
source /opt/ros/lyrical/setup.bash
export ROS_DOMAIN_ID=$((domain_base + slot)) ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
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
    if [[ "${KY123_REPLAY_AUTOPLAY:-0}" == 1 ]]; then
      start=(--disable-keyboard-controls)
    else
      start=(--start-paused)
      echo "Tekan Spasi untuk mulai atau jeda."
    fi
    echo "Replay $1 · domain $ROS_DOMAIN_ID · ${rate}x."
    exec ros2 bag play "$bag" --rate "$rate" --clock 30 "${start[@]}" \
      --qos-profile-overrides-path "$here/../ros_stage2/replay-qos.yaml" \
      --topics /tf /tf_static /scan /gazebo/ky123_pose /nav2/baseline_map /plan /local_costmap/costmap \
        /global_costmap/costmap /batch/goal /batch/actual_path /batch/localized_path /pose /odom /odom_rf2o \
        /imu_1/raw /imu_2/raw /imu_3/raw /imu_4/raw /imu/data_fused /imu/fusion_status /wheel_states /cmd_vel \
        /navigate_to_pose/_action/status /navigate_to_pose/_action/feedback "${extra[@]}" \
      --remap /cmd_vel:=/replay/cmd_vel /batch/bridge_cmd_vel:=/replay/bridge_cmd_vel \
        /batch/controller_cmd:=/replay/controller_cmd /batch/stamped_cmd:=/replay/stamped_cmd
    ;;
  *)
    echo "Penggunaan: $0 A8|D1|D2|D3|R{1,9}-{311..320}|R5-{baseline,noise,pose,combined}-{331..340}|R6-{baseline,loaded}-{331..340}|M6-endurance|M6-{dropout,tf-loss}-{201,202,203}|F{0,1,2}-{nominal,dropout,delay-jitter,quality,imu-loss,imu-bias,odom-stop,odom-freeze,tf-loss,planner-error,controller-error,no-progress,node-hang,command-stale,controller-crash} panel|gazebo|rviz|play" >&2
    exit 2
    ;;
esac
