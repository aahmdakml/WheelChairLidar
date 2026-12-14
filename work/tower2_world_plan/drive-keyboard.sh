#!/usr/bin/env bash
set -eo pipefail
if [[ ! -t 0 ]]; then
  echo "Jalankan skrip ini di terminal interaktif." >&2
  exit 1
fi
set +u
source /opt/ros/lyrical/setup.bash
export GZ_PARTITION="${GZ_PARTITION:-tower2_ky123}"
script_dir="$(cd "$(dirname "$0")" && pwd)"
build_dir="$script_dir/keyboard_transport/build"
cmake -S "$script_dir/keyboard_transport" -B "$build_dir" >/dev/null
cmake --build "$build_dir" -j 2 >/dev/null
export TOWER2_KEYBOARD_PUBLISHER="$build_dir/keyboard_transport"
exec python3 "$script_dir/keyboard_gz.py"
