#!/usr/bin/env bash
set -eo pipefail

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export TOWER2_WORLD_VERSION=v2
export GZ_PARTITION="${GZ_PARTITION:-tower2_ky123}"
set +u
source /opt/ros/lyrical/setup.bash
world_control_service=/world/tower2_floor2_v2_with_ky123/control
if gz service -l | grep -Fxq "$world_control_service"; then
  echo "World KY123 sudah berjalan pada partition $GZ_PARTITION. Tutup sesi Gazebo sebelumnya sebelum menjalankan lagi." >&2
  exit 1
fi
python3 "$script_dir/build_combined.py"
echo "Gazebo KY123: partition=$GZ_PARTITION, world=tower2_floor2_v2_with_ky123"
exec gz sim "$script_dir/../../outputs/tower2_world_v2/world_with_ky123.sdf" "$@"
