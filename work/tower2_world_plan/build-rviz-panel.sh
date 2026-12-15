#!/usr/bin/env bash
set -eo pipefail
set +u
source /opt/ros/lyrical/setup.bash
script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd -P)"
workspace="$script_dir/rviz_panel_ws"
mkdir -p "$workspace"
exec colcon --log-base "$workspace/log" build \
  --base-paths "$script_dir/rviz_reset_panel" \
  --build-base "$workspace/build" \
  --install-base "$workspace/install" \
  --event-handlers console_direct+
