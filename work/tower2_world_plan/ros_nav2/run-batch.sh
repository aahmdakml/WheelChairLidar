#!/usr/bin/env bash
set -eo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export PYTHONDONTWRITEBYTECODE=1
export ROS_LOG_DIR="${ROS_LOG_DIR:-/tmp/ky123-nav-batch-logs}"
mkdir -p "$ROS_LOG_DIR"
source /opt/ros/lyrical/setup.bash
exec python3 "$here/nav_batch.py" "$@"
