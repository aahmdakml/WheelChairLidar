#!/usr/bin/env bash
set -eo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
experiment="$here/../../../outputs/tower2_world_v2/experiments/ky123_m1_m6/M5-full"
experiment="$(realpath -m "$experiment")"
modes=(F0 F1 F2)
case "${1:-}" in
  "") conditions=(nominal dropout); index=latest; variant=ekf-rf2o-imu1-wheel-off ;;
  degradation) conditions=(delay-jitter quality); index=latest-degradation; variant=ekf-rf2o-imu1-wheel-off ;;
  imu) conditions=(imu-loss imu-bias); index=latest-imu; variant=ekf-rf2o-imu3-wheel-off ;;
  estimator) conditions=(odom-stop odom-freeze tf-loss); index=latest-estimator; variant=ekf-rf2o-imu3-wheel-off ;;
  navigation) conditions=(planner-error controller-error no-progress); index=latest-navigation; variant=ekf-rf2o-imu3-wheel-off ;;
  watchdog) conditions=(node-hang command-stale); index=latest-watchdog; variant=ekf-rf2o-imu3-wheel-off ;;
  crash) conditions=(controller-crash); index=latest-crash; variant=ekf-rf2o-imu3-wheel-off ;;
  gaps) conditions=(imu-quorum pose-jump); index=latest-gaps; variant=ekf-rf2o-imu3-wheel-off ;;
  recovery) conditions=(recovery-goal); modes=(F2); index=latest-recovery; variant=ekf-rf2o-imu3-wheel-off ;;
  *) echo "Penggunaan: $0 [degradation|imu|estimator|navigation|watchdog|crash|gaps|recovery]" >&2; exit 2 ;;
esac
suite="$experiment/$(date -u +%Y%m%dT%H%M%S)_$$"
mkdir -p "$suite"
source /opt/ros/lyrical/setup.bash
export PYTHONDONTWRITEBYTECODE=1
echo "M5 full: $suite"

for mode in "${modes[@]}"; do
  for condition in "${conditions[@]}"; do
    case_id="$mode-$condition"
    folder="$suite/$case_id"
    mkdir -p "$folder"
    python3 "$here/evaluate-m5.py" profile "$folder/profile.json" "$case_id"
    read -r gx gy yaw < <(python3 -c 'import json,sys; print(*json.load(open(sys.argv[1]))["goal"])' "$folder/profile.json")
    for attempt in 1 2; do
      log="$folder/attempt-$attempt.log"
      rc=0
      timeout --kill-after=30s -s INT 260 "$here/run-batch.sh" --profile "$folder/profile.json" \
        --variants "$variant" --jobs 1 --domain 210 --port 8888 \
        --goal "$gx" "$gy" "$yaw" --seed 47 --timeout 28 --exit-when-done >"$log" 2>&1 || rc=$?
      batch=$(sed -n 's/^Batch: //p' "$log" | tail -n1)
      if [[ -n "$batch" && -s "$batch/$variant/status.json" ]]; then
        printf '%s\n' "$batch" >"$folder/attempt-$attempt-batch.txt"
        if python3 "$here/evaluate-m5.py" trial "$batch" "$folder" >"$folder/attempt-$attempt-evaluation.log" 2>&1; then
          printf '%s\n' "$batch" >"$folder/batch.txt"
          echo "$case_id: dikuantifikasi · $batch"
          break
        fi
      fi
      echo "$case_id: percobaan $attempt belum valid (launcher=$rc) · $log"
    done
  done
done
rc=0
python3 "$here/evaluate-m5.py" summary "$suite" "${conditions[@]}" || rc=$?
printf '%s\n' "$suite" >"$experiment/$index.tmp.$$"
mv "$experiment/$index.tmp.$$" "$experiment/$index.txt"
exit "$rc"
