#!/usr/bin/env bash
set -eo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
default_domain=54
if [[ "${1:-}" == benchmark || " $* " == *" --benchmark "* ]]; then default_domain=66; fi
export KY123_RF2O_DOMAIN_ID="${KY123_TRIAL_DOMAIN_ID:-$default_domain}"
if [[ ! "$KY123_RF2O_DOMAIN_ID" =~ ^[1-9][0-9]{0,2}$ ]] || (( KY123_RF2O_DOMAIN_ID > 232 )); then
  echo "KY123_TRIAL_DOMAIN_ID harus di antara 1 dan 232." >&2
  exit 2
fi
export ROS_DOMAIN_ID="$KY123_RF2O_DOMAIN_ID"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_PARTITION="${KY123_TRIAL_GZ_PARTITION:-tower2_ky123_rf2o}"
export PYTHONDONTWRITEBYTECODE=1
export ROS_LOG_DIR="${ROS_LOG_DIR:-/tmp/ky123-rf2o-logs}"
mkdir -p "$ROS_LOG_DIR"
source /opt/ros/lyrical/setup.bash

action="${1:-}"
if (( $# > 0 )); then shift; fi
case "$action" in
  gazebo)
    if [[ "${1:-}" != --front-wall ]]; then
      exec "$here/../run-with-ky123.sh" -r "$@"
    fi
    shift
    if gz service -l | grep -Fxq /world/tower2_floor2_v2_with_ky123/control; then
      echo "Tutup Gazebo trial sebelumnya sebelum menjalankan skenario dinding depan." >&2
      exit 1
    fi
    export TOWER2_WORLD_VERSION=v2
    output="$here/../../../outputs/tower2_world_v2"
    python3 "$here/../build_combined.py"
    python3 "$here/front-wall.py" "$output/world_with_ky123.sdf" \
      "$output/experiments/rf2o_front_wall.sdf"
    exec gz sim "$output/experiments/rf2o_front_wall.sdf" -r "$@"
    ;;
  ros)
    ros2 run ros_gz_bridge parameter_bridge --ros-args -p "config_file:=$here/trial-bridge.yaml" &
    bridge=$!
    ros2 run tf2_ros static_transform_publisher \
      --x 0.39 --y 0 --z 0.70 --roll 0 --pitch 0 --yaw 0 \
      --frame-id base_link --child-frame-id lidar_link &
    static_tf=$!
    ros2 run tf2_ros static_transform_publisher \
      --frame-id rf2o_trial_view --child-frame-id rf2o_trial_start &
    view_tf=$!
    "$here/replay-rf2o.sh" node &
    rf2o=$!
    children=("$bridge" "$static_tf" "$view_tf" "$rf2o")
    trap 'kill "${children[@]}" 2>/dev/null || true; wait "${children[@]}" 2>/dev/null || true' EXIT
    trap 'exit 130' INT
    trap 'exit 143' TERM
    if [[ "${1:-}" == --fusion ]]; then
      KY123_IMU_FUSION_ONLY=1 KY123_PANEL_REPLAY=0 KY123_PANEL_RF2O=0 KY123_PANEL_RF2O_TRIAL=0 \
        "$here/../ros_stage3/run-imu-panel.sh" &
      children+=("$!")
      python3 "$here/rf2o-ekf-input.py" &
      children+=("$!")
      "$(ros2 pkg prefix robot_localization)/lib/robot_localization/ekf_node" \
        --ros-args -r __node:=ky123_trial_ekf --params-file "$here/ekf.yaml" &
      children+=("$!")
    fi
    wait -n "${children[@]}"
    ;;
  panel)
    export KY123_PANEL_RF2O_TRIAL=1
    port=8768
    if [[ "${1:-}" == --benchmark ]]; then port=8770; fi
    export KY123_IMU_PANEL_PORT="${KY123_TRIAL_PANEL_PORT:-$port}"
    exec "$here/../ros_stage3/run-imu-panel.sh"
    ;;
  rviz)
    export QT_ENABLE_HIGHDPI_SCALING=0 QT_AUTO_SCREEN_SCALE_FACTOR=0 QT_QPA_PLATFORM="${QT_QPA_PLATFORM:-xcb}"
    if [[ "${1:-}" == --software ]]; then export LIBGL_ALWAYS_SOFTWARE=1; shift; fi
    config="$here/trial.rviz"
    if [[ "${1:-}" == --fusion ]]; then
      config="$here/fusion.rviz"
      shift
      if [[ "${1:-}" == --long ]]; then
        config="$here/fusion-long.rviz"
        shift
      fi
    elif [[ "${1:-}" == --benchmark ]]; then
      config="$here/benchmark.rviz"
      shift
      if [[ "${1:-}" == --long ]]; then
        config="$here/benchmark-long.rviz"
        shift
      fi
    fi
    exec /opt/ros/lyrical/bin/rviz2 -d "$config" --ros-args -p use_sim_time:=true "$@"
    ;;
  start)
    exec flock -n "/tmp/ky123-rf2o-trial-$ROS_DOMAIN_ID.lock" python3 "$here/trial.py" "$@"
    ;;
  benchmark)
    exec flock -n "/tmp/ky123-rf2o-benchmark-$ROS_DOMAIN_ID.lock" python3 "$here/benchmark.py" "$@"
    ;;
  review)
    bag="${1:-}"
    if [[ ! -s "$bag/metadata.yaml" ]]; then
      echo "Berikan path rosbag trial yang sudah tersimpan." >&2
      exit 2
    fi
    shift
    if (( $# == 0 )); then set -- --start-paused; fi
    exec ros2 bag play "$bag" --clock 30 --topics /scan /tf_static /odom_rf2o \
      /rf2o_trial/status /rf2o_trial/rf2o_pose /rf2o_trial/actual_pose \
      /rf2o_trial/rf2o_path /rf2o_trial/actual_path /rf2o_trial/ekf_pose /rf2o_trial/ekf_path \
      --qos-profile-overrides-path "$here/../ros_stage2/replay-qos.yaml" "$@"
    ;;
  *)
    echo "Penggunaan: $0 gazebo [--front-wall] | ros [--fusion] | panel [--benchmark] | rviz [--software] [--fusion|--benchmark] | start [--fusion] [--turn both|left|right] [--route short|long] [--seed N] | benchmark PATH_BAG | review PATH_BAG" >&2
    exit 2
    ;;
esac
