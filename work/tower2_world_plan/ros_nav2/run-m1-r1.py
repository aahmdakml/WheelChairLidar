#!/usr/bin/env python3
"""Record ten paired-estimator inputs on the nominal Gazebo R1 route."""
import argparse
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime,timezone
import hashlib
import importlib.util
import os
import json
import re
import time
from pathlib import Path

from nav_batch import HERE,OUTPUT

spec=importlib.util.spec_from_file_location("rcl",HERE/"run-m6-rcl.py")
rcl=importlib.util.module_from_spec(spec)
spec.loader.exec_module(rcl)
SEEDS=tuple(range(351,361))
PARENT=OUTPUT/"experiments/ky123_m1_m6/M1-r1-imu"


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument("--jobs",type=int,choices=range(1,5),default=4)
    parser.add_argument("--resume", type=Path)
    parser.add_argument("--recapture", type=int, choices=SEEDS,
                        help="Ulang seed yang rutenya terputus, dengan arsip terpisah")
    args=parser.parse_args()
    os.environ.setdefault("KY123_RCL_DOMAIN_BASE","172")
    os.environ.setdefault("KY123_RCL_PORT_BASE","9121")
    if args.resume:
        suite=args.resume.resolve()
        if not (suite/"protocol.json").is_file():
            parser.error("Folder sebelumnya tidak memiliki protocol.json")
    else:
        suite=PARENT/("r1-"+datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S_%f"))
        suite.mkdir(parents=True)
        (PARENT/"latest.txt").write_text(str(suite)+"\n")
        frozen=[HERE/name for name in ("run-m1-r1.py","run-m6-rcl.py","nav_batch.py","evaluate-m6-rcl.py",
                                      "nav2_params.yaml","bounded_recovery.xml","rcl_contact_summary.py")]
        protocol={"milestone":"M1","route":"R1 nominal","seeds":SEEDS,"planner":"Dijkstra",
                  "capture_variant":rcl.VARIANT,"lidar_self_returns":False,"stationary_wall_s":14,
                  "calibration_sim_s":10.0,"rpe_interval_sim_s":2.0,
                  "imu_subsets":{
                     str(seed): {"ekf1":[1+(seed-351)%3],
                                 "ekf2":[1+(seed-351)%3,1+(seed-350)%3],
                                 "ekf3":[1,2,3]} for seed in SEEDS},
                  "source_sha256":{p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in frozen}}
        rcl.write(suite/"protocol.json",protocol)
    if args.recapture is not None:
        if not args.resume:
            parser.error("--recapture memerlukan --resume")
        seed=args.recapture
        recovery=suite/f"recapture-{seed}-{datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S_%f')}"
        recovery.mkdir()
        profile=rcl.profile(seed,"nominal","dijkstra")
        profile.update(milestone="M1-R1")
        rcl.run_one(recovery,seed,"nominal",0,False,trial_profile=profile,observe=14)
        return
    print(f"M1 R1: {suite} · {len(SEEDS)} seed",flush=True)

    def run_slot(slot):
        for seed in SEEDS[slot::args.jobs]:
            folder=suite/f"nominal-{seed}"
            if (folder/"batch.txt").is_file():
                continue
            previous=sorted(folder.glob("attempt-*.log"))
            if previous:
                matches=re.findall(r"^Batch: (.*)$",previous[-1].read_text(),re.M)
                if matches:
                    batch=Path(matches[-1])
                    status=batch/rcl.VARIANT/"status.json"
                    deadline=time.monotonic()+1000
                    while time.monotonic()<deadline:
                        state=json.loads(status.read_text()) if status.is_file() else {}
                        if "bag_complete" in state:
                            break
                        time.sleep(5)
                    if rcl.evaluate(folder,batch):
                        print(f"nominal-{seed}: rekaman sebelumnya dipulihkan · {batch}",flush=True)
                        continue
            profile=rcl.profile(seed,"nominal","dijkstra")
            profile.update(milestone="M1-R1")
            rcl.run_one(suite,seed,"nominal",slot,False,trial_profile=profile,observe=14)

    with ThreadPoolExecutor(max_workers=args.jobs) as pool:
        list(pool.map(run_slot,range(args.jobs)))
    rcl.aggregate(suite,len(SEEDS),("nominal",))
    (suite/"capture-complete.txt").write_text("Perekaman batch selesai. Audit rosbag sebelum evaluasi.\n")


if __name__=="__main__":
    main()
