#!/usr/bin/env bash
set -eo pipefail

project_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
package_dir="$project_dir/wheelchair_simul"

set +u
source /opt/ros/lyrical/setup.bash
export GZ_SIM_RESOURCE_PATH="$package_dir/models${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"

exec gz sim "$package_dir/worlds/WheeChair_map.world.sdf" "$@"
