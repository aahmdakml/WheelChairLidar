#!/usr/bin/env bash
set -eo pipefail
set +u
source /opt/ros/lyrical/setup.bash
script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd -P)"
panel_setup="$script_dir/rviz_panel_ws/install/setup.bash"
if [[ ! -f "$panel_setup" ]]; then
    "$script_dir/build-rviz-panel.sh"
fi
source "$panel_setup"
export QT_ENABLE_HIGHDPI_SCALING="${QT_ENABLE_HIGHDPI_SCALING:-0}"
export QT_AUTO_SCREEN_SCALE_FACTOR="${QT_AUTO_SCREEN_SCALE_FACTOR:-0}"
export QT_QPA_PLATFORM="${QT_QPA_PLATFORM:-xcb}"
if [[ "${1:-}" == "--software" ]]; then
    export LIBGL_ALWAYS_SOFTWARE=1
    shift
fi
if [[ "$#" -ne 0 ]]; then
    echo "Penggunaan: $0 [--software]" >&2
    exit 2
fi
exec /opt/ros/lyrical/bin/rviz2 -d "$script_dir/ros_stage2/ky123_mapping.rviz" \
    --ros-args -p use_sim_time:=true
