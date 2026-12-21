#!/usr/bin/env python3
"""Run the paired long-route Gazebo trials using Nav2 for each leg."""
import argparse
import concurrent.futures
import csv
from datetime import datetime, timezone
import hashlib
import json
import math
import os
from pathlib import Path
import random
import re
import subprocess
import sys
import time

import psutil

from nav_batch import BASELINE, HERE, OUTPUT, pose_in_map

VARIANT = "ekf-rf2o-imu3-wheel-off"
PARENT = OUTPUT / "experiments/ky123_m1_m6/M6-R1-R9"
POINTS = [
    ("W0", 30.0, 8.75, math.pi), ("W1", 7.75, 8.75, math.pi),
    ("W2", 5.0, 8.75, math.pi), ("W3", 5.0, 4.0, -math.pi/2),
    ("W4", 3.0, 4.0, math.pi), ("W5", 3.0, 8.75, math.pi/2),
    ("W6", 5.0, 8.75, 0.0), ("W7", 7.75, 8.75, 0.0), ("W8", 25.0, 8.75, 0.0),
]
BOXES = [
    ["A10_east", 23.0, 8.33, .55, .48, 1.0],
    ["A10_west", 13.3, 9.17, .50, .50, 1.0],
    ["A10_lobby", 4.65, 6.30, .45, .42, 1.0],
]
GATE = {"xy_m": .10, "yaw_rad": .20, "min_success": .90,
        "wall_clearance_m": .03, "idle_v_m_s": .015, "idle_w_rad_s": .035,
        "idle_hold_s": .5, "max_pose_gap_s": .35, "nav_timeout_s": 620}
SEEDS = tuple(range(311, 321))


def write(path, data):
    path.write_text(json.dumps(data, indent=2, allow_nan=False)+"\n")


def profile(seed, condition, planner="dijkstra"):
    origin = [19.375, 8.985, .005]
    rng = random.Random(seed)
    wander = [rng.uniform(-d,d) for d in (.025,.035,.015)]
    start = [v+d for v,d in zip(POINTS[0][1:], wander)]
    segments = [{"name": name, "world": [x,y,yaw], "map": pose_in_map([x,y,yaw],origin)}
                for name,x,y,yaw in POINTS if name not in ("W0","W1","W7")]
    return {
        "milestone": "M6-R1-R9", "scenario": condition, "seed": seed, "spawn": start,
        "goal": segments[-1]["map"], "map_base": str(BASELINE), "world_map_origin": origin,
        "obstacles": BOXES if condition == "A10" else [], "direct_lifecycle": True, "trace_poses": True,
        "contact_monitor": "summary",
        "global_scan": True, "global_obstacle_range_m": 2.45, "recovery": True,
        "control_axle_x_m": -.25, "controller_xy_tolerance": .04, "controller_yaw_tolerance": .15,
        "view_x": -3, "view_y": -1.6, "view_scale": 34.0,
        "supervisor": {"warn_s": .45, "critical_s": .75},
        "route_trial": {"name": "R-CL", "checkpoints": POINTS, "segments": segments,
                        "gate": GATE, "wall_timeout_s": 820, "bt_server_timeout_ms": 500,
                        "navfn_use_astar": planner=="astar"},
    }


def measure_resources(proc, path):
    previous = {}
    start = before = time.monotonic()
    with path.open("w",newline="",buffering=1) as file:
        writer = csv.writer(file)
        writer.writerow(("wall_elapsed_s","cpu_core_pct","summed_rss_mib","process_count"))
        while proc.poll() is None:
            now = time.monotonic()
            current = {}
            rss = 0
            try:
                processes = psutil.Process(proc.pid).children(recursive=True)
            except psutil.NoSuchProcess:
                break
            for child in processes:
                try:
                    current[(child.pid,child.create_time())] = sum(child.cpu_times()[:2])
                    rss += child.memory_info().rss
                except (psutil.NoSuchProcess,psutil.AccessDenied):
                    continue
            if previous:
                cpu = sum(max(0,v-previous[k]) for k,v in current.items() if k in previous)
                writer.writerow((now-start,100*cpu/(now-before),rss/2**20,len(current)))
            previous,before=current,now
            time.sleep(1)
    proc.wait()


def run_one(suite, seed, condition, slot, smoke, planner="dijkstra", *, trial_profile=None, observe=0):
    folder = suite / f"{condition}-{seed}"
    folder.mkdir(exist_ok=True)
    cfg = profile(seed, condition, planner) if trial_profile is None else trial_profile
    default_domain, default_port = (194, 8920) if smoke else (196, 8940)
    domain_base = int(os.environ.get("KY123_RCL_DOMAIN_BASE", default_domain))
    port_base = int(os.environ.get("KY123_RCL_PORT_BASE", default_port))
    write(folder/"profile.json", cfg)
    for attempt in (1, 2):
        log = folder/f"attempt-{attempt}.log"
        with log.open("w") as out:
            command = ["timeout","--kill-after=35s","-s","INT","950",HERE/"run-batch.sh",
                       "--profile",folder/"profile.json","--variants",VARIANT,"--jobs","1",
                       "--domain",str(domain_base+slot),"--port",str(port_base+slot),
                       "--goal",*map(str,cfg["goal"]),"--seed",str(seed),
                       "--timeout",str(GATE["nav_timeout_s"]),"--observe",str(observe),"--exit-when-done"]
            proc = subprocess.Popen(command,stdout=out,stderr=subprocess.STDOUT)
            measure_resources(proc, folder/f"resources-{attempt}.csv")
        matches = re.findall(r"^Batch: (.*)$", log.read_text(), re.M)
        if matches:
            batch = Path(matches[-1])
            (folder/f"attempt-{attempt}-batch.txt").write_text(str(batch)+"\n")
            result = evaluate(folder,batch)
            if result:
                print(f"{condition}-{seed}: {result['gate_result']} · {batch}",flush=True)
                return
        print(f"{condition}-{seed}: attempt {attempt} belum valid · {folder}",flush=True)


def evaluate(folder,batch):
    program = HERE/"evaluate-m6-rcl.py"
    if not program.exists():
        # The long smoke runs can start while the offline evaluator is prepared.
        status_path = batch/VARIANT/"status.json"
        if status_path.is_file() and json.loads(status_path.read_text()).get("bag_complete"):
            (folder/"batch.txt").write_text(str(batch)+"\n")
            return {"gate_result":"RECORDED"}
        return None
    with (folder/f"eval-{batch.name}.log").open("w") as out:
        evaluated = subprocess.run(
            ["bash", "-c", 'source /opt/ros/lyrical/setup.bash && exec "$@"',
             "rcl-evaluator", sys.executable, program, folder, batch],
            stdout=out, stderr=subprocess.STDOUT)
    if evaluated.returncode == 0:
        (folder/"batch.txt").write_text(str(batch)+"\n")
        return json.loads((folder/"metrics.json").read_text())
    # Keep a valid native Gazebo recording even if its gate requires offline diagnosis.
    status_path = batch/VARIANT/"status.json"
    if status_path.is_file() and json.loads(status_path.read_text()).get("bag_complete"):
        (folder/"batch.txt").write_text(str(batch)+"\n")
        return {"gate_result":"EVALUATION-ERROR"}
    return None


def aggregate(suite, planned, conditions=("nominal","A10")):
    rows = [json.loads(p.read_text()) for p in sorted(suite.glob("*/metrics.json"))]
    if not rows:
        return
    with (suite/"summary.csv").open("w",newline="") as file:
        writer = csv.DictWriter(file, list(dict.fromkeys(k for r in rows for k in r)))
        writer.writeheader()
        writer.writerows(rows)
    comparison = {}
    for condition in conditions:
        selected = [r for r in rows if r["condition"] == condition]
        successes = sum(r["gate_result"]=="PASS" for r in selected)
        comparison[condition] = {"planned":planned, "valid":len(selected), "pass":successes,
                                 "gate_pass":len(selected)==planned and successes/planned >= GATE["min_success"]
                                 and all(r["contact_free"] and r["gate_checks"]["within_timeout"]
                                         and r["gate_checks"]["no_supervisor_critical"] for r in selected)}
    pairs = []
    for seed in sorted({r["seed"] for r in rows}):
        pair = {r["condition"]:r for r in rows if r["seed"]==seed}
        if set(pair) == {"nominal","A10"}:
            deltas = {k+"_delta":pair["A10"][k]-pair["nominal"][k] for k in
                      ("distance_m","sim_elapsed_s","endpoint_xy_m","rmse_xy_m","min_clearance_m")
                      if pair["A10"].get(k) is not None and pair["nominal"].get(k) is not None}
            pairs.append({"seed":seed, "nominal_gate":pair["nominal"]["gate_result"],
                          "a10_gate":pair["A10"]["gate_result"], **deltas})
    if pairs:
        with (suite/"paired.csv").open("w",newline="") as file:
            writer=csv.DictWriter(file,list(dict.fromkeys(k for r in pairs for k in r)))
            writer.writeheader()
            writer.writerows(pairs)
    write(suite/"summary.json", {"conditions":comparison,"pairs":len(pairs)})
    print(json.dumps(comparison),flush=True)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--smoke",action="store_true")
    parser.add_argument("--jobs",type=int,choices=(1,2,3,4),default=4)
    parser.add_argument("--reevaluate",type=Path)
    parser.add_argument("--planner",choices=("dijkstra","astar"),default="dijkstra",
                        help="Propagasi potensial NavFn untuk profil R-CL")
    parser.add_argument("--debug-seed",action="append",type=int,
                        help="Uji A10 pada seed terpilih tanpa menimpa indeks benchmark")
    args = parser.parse_args()
    if args.reevaluate:
        for path in sorted(args.reevaluate.glob("*/batch.txt")):
            evaluate(path.parent, Path(path.read_text().strip()))
        protocol_path=args.reevaluate/"protocol.json"
        protocol=json.loads(protocol_path.read_text()) if protocol_path.is_file() else {}
        conditions=protocol.get("conditions",("nominal","A10"))
        planned=len(protocol["seeds"]) if "seeds" in protocol else len(list(args.reevaluate.glob("nominal-*")))
        aggregate(args.reevaluate,planned,conditions)
        return
    if args.debug_seed and args.smoke:
        parser.error("Pilih --debug-seed atau --smoke.")
    seeds = tuple(dict.fromkeys(args.debug_seed)) if args.debug_seed else (301,) if args.smoke else SEEDS
    conditions = ("A10",) if args.debug_seed else ("nominal","A10")
    suite_prefix = "debug-" if args.debug_seed else "smoke-" if args.smoke else "final-"
    suite = PARENT / (suite_prefix+datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S_%f"))
    suite.mkdir(parents=True)
    sources = [HERE/name for name in ("run-m6-rcl.py", "evaluate-m6-rcl.py", "nav_batch.py",
                                      "nav2_params.yaml", "bounded_recovery.xml", "rcl_contact_summary.py")]
    write(suite/"protocol.json", {"points_world":POINTS,"obstacles_world":BOXES,"gates":GATE,"seeds":seeds,
                                 "conditions":conditions,"navfn_propagation":args.planner,
                                 "resource_scope":"Descendant CPU across one-core shares and summed process RSS on host; samples every 1 s.",
                                 "source_sha256":{p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in sources if p.is_file()}})
    tasks = [(seed,condition) for seed in seeds for condition in conditions]
    print(f"R-CL: {suite} · {len(tasks)} trial · NavFn {args.planner}",flush=True)

    def run_slot(slot):
        for seed,condition in tasks[slot::args.jobs]:
            run_one(suite,seed,condition,slot,args.smoke,args.planner)
    with concurrent.futures.ThreadPoolExecutor(max_workers=args.jobs) as pool:
        list(pool.map(run_slot,range(args.jobs)))
    aggregate(suite,len(seeds),conditions)
    if not args.smoke and not args.debug_seed and (suite/"summary.json").is_file():
        (PARENT/"latest.txt").write_text(str(suite)+"\n")


if __name__ == "__main__":
    main()
