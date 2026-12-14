#!/usr/bin/env bash
set -eo pipefail

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export TOWER2_WORLD_VERSION=v2
set +u
source /opt/ros/lyrical/setup.bash
python3 "$script_dir/build_world.py"
exec gz sim "$script_dir/../../outputs/tower2_world_v2/world.sdf" "$@"
