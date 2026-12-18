#!/usr/bin/env bash
set -eo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
workspace="${KY123_RF2O_WS:-$here/../../../outputs/tower2_world_v2/experiments/rf2o_ws}"
revision=b38c68e46387b98845ecbfeb6660292f967a00d3
source /opt/ros/lyrical/setup.bash

mkdir -p "$workspace/src"
upstream="$workspace/src/rf2o_laser_odometry"
if [[ ! -e "$upstream" ]]; then
  git clone --branch ros2 --single-branch \
    https://github.com/MAPIRlab/rf2o_laser_odometry.git "$upstream"
  git -C "$upstream" checkout --detach "$revision"
fi
if [[ "$(git -C "$upstream" rev-parse HEAD)" != "$revision" ]]; then
  echo "RF2O harus berada pada commit $revision. Gunakan workspace terpisah." >&2
  exit 1
fi
if git -C "$upstream" apply --reverse --check "$here/lyrical.patch"; then
  echo "Patch untuk Lyrical sudah terpasang."
else
  git -C "$upstream" apply "$here/lyrical.patch"
fi

cd "$workspace"
colcon build --packages-select rf2o_laser_odometry --cmake-args -DCMAKE_BUILD_TYPE=Release
