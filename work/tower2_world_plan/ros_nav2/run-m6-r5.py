#!/usr/bin/env python3
"""Run a paired 2×2 sensor-noise and spawn-pose experiment on the R-CL A10 route."""
import argparse
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime, timezone
import hashlib
import importlib.util
import math
import os
from pathlib import Path
import random

from nav_batch import HERE, OUTPUT

spec = importlib.util.spec_from_file_location("rcl", HERE / "run-m6-rcl.py")
rcl = importlib.util.module_from_spec(spec)
spec.loader.exec_module(rcl)
SEEDS = tuple(range(331, 341))
CONDITIONS = ("baseline", "noise", "pose", "combined")
NOISE = {"lidar_range_stddev_m": .02, "gyro_stddev_rad_s": .02, "accel_stddev_m_s2": .20}
SPAWN_BOUNDS = (.35, .22, math.radians(6))
PARENT = OUTPUT / "experiments/ky123_m1_m6/M6-R5"


def profile(seed, condition):
    cfg = rcl.profile(seed, "A10")
    cfg.update(milestone="M6-R5", scenario=condition)
    if condition in ("noise", "combined"):
        cfg["sensor_noise"] = NOISE
    if condition in ("pose", "combined"):
        rng = random.Random(50_000 + seed)
        offset = [rng.choice((-1, 1)) * rng.uniform(.40 * width, width) for width in SPAWN_BOUNDS]
        cfg["spawn"] = [v + axis for v, axis in zip(cfg["spawn"], offset)]
        cfg["r5_spawn_offset"] = offset
    return cfg


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--jobs", type=int, choices=range(1,5), default=4)
    parser.add_argument("--seed", type=int, action="append", help="Run a subset of the frozen R5 seeds.")
    args = parser.parse_args()
    seeds = tuple(dict.fromkeys(args.seed)) if args.seed else SEEDS
    if set(seeds) - set(SEEDS):
        parser.error("Seed R5 harus di antara 331 dan 340.")
    os.environ.setdefault("KY123_RCL_DOMAIN_BASE","180")
    os.environ.setdefault("KY123_RCL_PORT_BASE","9081")
    suite = PARENT / (("subset-" if args.seed else "final-")
                      +datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S_%f"))
    suite.mkdir(parents=True)
    observe = 4
    frozen = [HERE / name for name in ("run-m6-r5.py","run-m6-rcl.py","nav_batch.py","evaluate-m6-rcl.py",
                                      "nav2_params.yaml","bounded_recovery.xml","rcl_contact_summary.py")]
    archive = PARENT.parent/"M6-R1-R9/final-20261220T212138_539873"
    rcl.write(suite/"protocol.json", {
        "experiment":"M6 R5","seeds":seeds,"conditions":CONDITIONS,"route":"R-CL A10",
        "archived_dijkstra_suite":str(archive),"gates":rcl.GATE,
        "noise":NOISE,"imu_baseline_stddev":{"gyro_rad_s":.01,"accel_m_s2":.10},
        "spawn_offset_limits_m_m_rad":SPAWN_BOUNDS,"spawn_offset_rng":"Python Random(50000 + Gazebo seed)",
        "map_pose_prior":"Exact simulated spawn transformed to fixed map origin",
        "stationary_wall_seconds":observe,
        "source_sha256":{p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in frozen}
    })
    print(f"R5: {suite} · {len(seeds)*len(CONDITIONS)} trial · NavFn Dijkstra",flush=True)
    tasks = [(seed, CONDITIONS[(index+shift)%len(CONDITIONS)])
             for index, seed in enumerate(seeds) for shift in range(len(CONDITIONS))]

    def run_slot(slot):
        for seed,condition in tasks[slot::args.jobs]:
            rcl.run_one(suite,seed,condition,slot,False,trial_profile=profile(seed,condition),observe=observe)

    with ThreadPoolExecutor(max_workers=args.jobs) as pool:
        list(pool.map(run_slot,range(args.jobs)))
    rcl.aggregate(suite,len(seeds),CONDITIONS)
    if not args.seed and (suite/"summary.json").is_file():
        (PARENT/"latest.txt").write_text(str(suite)+"\n")


if __name__=="__main__":
    main()
