#!/usr/bin/env bash
set -eo pipefail
set +u
source /opt/ros/lyrical/setup.bash
script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
exec python3 "$script_dir/run_stack.py" "$@"
