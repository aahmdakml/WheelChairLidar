#!/usr/bin/env bash
set -eo pipefail

if [[ ! -t 0 ]]; then
  echo "Jalankan skrip ini di terminal interaktif, misalnya Terminator." >&2
  exit 1
fi

set +u
source /opt/ros/lyrical/setup.bash

for package in ros_gz_bridge; do
  if ! ros2 pkg prefix "$package" >/dev/null 2>&1; then
    echo "Paket $package belum terpasang." >&2
    exit 1
  fi
done

ros2 run ros_gz_bridge parameter_bridge \
  '/wheelchair/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist' &
bridge_pid=$!

cleanup() {
  if kill -0 "$bridge_pid" 2>/dev/null; then
    timeout 4s ros2 topic pub --once /wheelchair/cmd_vel \
      geometry_msgs/msg/Twist \
      '{linear: {x: 0.0}, angular: {z: 0.0}}' >/dev/null 2>&1 || true
    kill "$bridge_pid" 2>/dev/null || true
    wait "$bridge_pid" 2>/dev/null || true
  fi
}
trap cleanup EXIT

sleep 1
if ! kill -0 "$bridge_pid" 2>/dev/null; then
  echo "Bridge ROS–Gazebo gagal dimulai." >&2
  exit 1
fi

cat <<'EOF'
Kontrol kursi roda di world Gazebo:
  i = maju       , = mundur
  j = putar kiri l = putar kanan
  u/o = maju sambil berbelok
  k atau spasi = berhenti
  q/z = tambah/kurangi kecepatan
  Ctrl+C = keluar

Pastikan Gazebo sudah dibuka dan tombol Play aktif.
Fokuskan keyboard ke terminal ini saat mengemudi.
EOF

project_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
python3 "$project_dir/keyboard_teleop.py"
