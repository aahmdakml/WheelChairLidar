#!/usr/bin/env bash
set -eo pipefail

inspect_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
workspace_dir="$(cd "$inspect_dir/../.." && pwd)"
project_dir="${WHEELCHAIR_SIM_PROJECT:-$workspace_dir/WheelChairSimul}"
output_dir="$(cd "$inspect_dir/../.." && pwd)/outputs/gazebo_inspect"

python3 "$inspect_dir/build_inspect.py"
set +u
source /opt/ros/lyrical/setup.bash
export GZ_SIM_RESOURCE_PATH="$output_dir/models:$project_dir/wheelchair_simul/models${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"

exec gz sim "$output_dir/world.sdf" "$@"
