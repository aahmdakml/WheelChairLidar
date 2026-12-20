#!/usr/bin/env bash
set -eo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
root="$(realpath "$here/../../..")"
output="$root/outputs/tower2_world_v2/experiments/ky123_m1_m6/M6-R7-R8"
suite="$output/$(date -u +%Y%m%dT%H%M%S)_$$"
variant=ekf-rf2o-imu3-wheel-off
mkdir -p "$suite"
source /opt/ros/lyrical/setup.bash
export PYTHONDONTWRITEBYTECODE=1
echo "M6 R7–R8: $suite"

run_seed() {
  local seed="$1" slot="$2" fault folder gx gy yaw attempt batch
  for fault in dropout tf-loss; do
    folder="$suite/$fault-$seed"
    mkdir -p "$folder"
    python3 "$here/evaluate-m5.py" profile "$folder/profile.json" F2-recovery-goal
    python3 - "$folder/profile.json" "$seed" "$fault" <<'PY'
import json
from pathlib import Path
import random
import sys
path, seed, fault = Path(sys.argv[1]), int(sys.argv[2]), sys.argv[3]
profile = json.loads(path.read_text())
profile["seed"] = seed
rng = random.Random(seed)
profile["spawn"] = [value+rng.uniform(-delta, delta) for value, delta
                    in zip(profile["spawn"], (.025, .035, .02))]
profile["m5_comparison"]["observe_goal_s"] = 26
profile["milestone"] = "M6-R7-R8"
profile["recovery_trial"].update(hold_after_restore_s=3.0, hold_after_rearm_s=1.0,
    gate={"detect_s": 1.0, "zero_after_revoke_s": .15, "stop_s": 1.35,
          "stop_m": .25, "min_recovered_hold_s": 2.4, "min_rearmed_hold_s": 1.0,
          "max_idle_distance_m": .01})
if fault == "tf-loss":
    profile["estimator_fault"] = {"kind": "tf-loss", "jump_m": 0.0}
path.write_text(json.dumps(profile, indent=2)+"\n")
PY
    read -r gx gy yaw < <(python3 -c 'import json,sys; print(*json.load(open(sys.argv[1]))["goal"])' "$folder/profile.json")
    for attempt in 1 2; do
      timeout --kill-after=30s -s INT 260 "$here/run-batch.sh" --profile "$folder/profile.json" \
        --variants "$variant" --jobs 1 --domain "$((202+slot))" --port "$((8894+slot))" \
        --goal "$gx" "$gy" "$yaw" --seed "$seed" --timeout 38 --exit-when-done >"$folder/attempt-$attempt.log" 2>&1 || true
      batch=$(sed -n 's/^Batch: //p' "$folder/attempt-$attempt.log" | tail -n1)
      if [[ -n "$batch" && -s "$batch/$variant/status.json" ]]; then
        printf '%s\n' "$batch" >"$folder/attempt-$attempt-batch.txt"
        if python3 "$here/evaluate-m5.py" trial "$batch" "$folder" >"$folder/attempt-$attempt-evaluation.log" 2>&1; then
          printf '%s\n' "$batch" >"$folder/batch.txt"
          echo "$fault-$seed: $(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["gate_result"])' "$folder/metrics.json")"
          break
        fi
      fi
      echo "$fault-$seed: percobaan $attempt belum valid · $folder"
    done
  done
}

pids=()
for slot in 0 1 2; do
  run_seed "$((201+slot))" "$slot" &
  pids+=("$!")
done
for pid in "${pids[@]}"; do wait "$pid"; done
python3 - "$suite" <<'PY'
import csv
import json
from pathlib import Path
import sys
suite = Path(sys.argv[1])
rows = []
for folder in sorted(suite.glob("*-*")):
    path = folder/"metrics.json"
    if path.is_file():
        rows.append({"trial": folder.name, **json.loads(path.read_text())})
with (suite/"summary.csv").open("w", newline="") as file:
    writer = csv.DictWriter(file, list(dict.fromkeys(k for row in rows for k in row)))
    writer.writeheader()
    writer.writerows(rows)
print(f"{len(rows)}/6 trial sah · {sum(r['gate_result']=='PASS' for r in rows)} PASS · {suite/'summary.csv'}")
if len(rows) != 6:
    raise SystemExit(1)
PY
printf '%s\n' "$suite" >"$output/latest.tmp.$$"
mv "$output/latest.tmp.$$" "$output/latest.txt"
