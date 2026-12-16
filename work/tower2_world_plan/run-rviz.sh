#!/usr/bin/env bash
set -eo pipefail
set +u
source /opt/ros/lyrical/setup.bash
script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd -P)"
export QT_ENABLE_HIGHDPI_SCALING="${QT_ENABLE_HIGHDPI_SCALING:-0}"
export QT_AUTO_SCREEN_SCALE_FACTOR="${QT_AUTO_SCREEN_SCALE_FACTOR:-0}"
export QT_QPA_PLATFORM="${QT_QPA_PLATFORM:-xcb}"
mode=mapping
for option in "$@"; do
    case "$option" in
        --software) export LIBGL_ALWAYS_SOFTWARE=1 ;;
        --replay) mode=replay ;;
        --localization) mode=localization ;;
        --nav2) mode=nav2 ;;
        *) echo "Penggunaan: $0 [--software] [--replay|--localization|--nav2]" >&2; exit 2 ;;
    esac
done

if [[ "$mode" == nav2 ]]; then
    config="$script_dir/ros_nav2/ky123_nav2.rviz"
elif [[ "$mode" != mapping ]]; then
    config="$script_dir/ros_stage2/ky123_${mode}.rviz"
else
    config="$script_dir/ros_stage2/ky123_mapping.rviz"
    panel_setup="$script_dir/rviz_panel_ws/install/setup.bash"
    if [[ ! -f "$panel_setup" ]]; then
        "$script_dir/build-rviz-panel.sh"
    fi
    source "$panel_setup"
fi
exec /opt/ros/lyrical/bin/rviz2 -d "$config" --ros-args -p use_sim_time:=true
