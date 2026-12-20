#!/usr/bin/env python3
"""Run consecutive Nav2 missions in one Gazebo stack and sample its processes."""
import argparse
import csv
from datetime import datetime, timezone
import importlib.util
import json
import os
from pathlib import Path
import subprocess
import time

import psutil

from nav_batch import HERE, OUTPUT, pose_in_map

spec = importlib.util.spec_from_file_location("rcl", HERE / "run-m6-rcl.py")
rcl = importlib.util.module_from_spec(spec)
spec.loader.exec_module(rcl)

def sample(proc, suite):
    previous = {}
    start = before = time.monotonic()
    with (suite/"resources.csv").open("w",newline="",buffering=1) as totals, \
         (suite/"processes.csv").open("w",newline="",buffering=1) as details:
        total = csv.writer(totals)
        detail = csv.writer(details)
        total.writerow(("wall_s","cpu_core_pct","rss_mib","processes","host_cpu_pct","host_available_mib"))
        detail.writerow(("wall_s","pid","started_epoch_s","role","cpu_core_pct","rss_mib"))
        psutil.cpu_percent()
        while proc.poll() is None:
            now = time.monotonic()
            current = {}
            for child in psutil.Process(proc.pid).children(recursive=True):
                try:
                    key = (child.pid, child.create_time())
                    argv = child.cmdline()
                    if not argv:
                        continue
                    current[key] = (sum(child.cpu_times()[:2]), child.memory_info().rss/2**20,
                                    " ".join(argv[:3])[:240])
                except (psutil.NoSuchProcess, psutil.AccessDenied):
                    continue
            if previous:
                cpu = rss = 0
                for key, (ticks, memory, role) in current.items():
                    used = 100 * (ticks - previous.get(key,(ticks,))[0]) / (now-before)
                    detail.writerow((now-start, *key, role, used, memory))
                    cpu += used
                    rss += memory
                total.writerow((now-start,cpu,rss,len(current),psutil.cpu_percent(),
                                psutil.virtual_memory().available/2**20))
            previous,before = current,now
            time.sleep(2)
    return proc.wait()

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--smoke", action="store_true")
    parser.add_argument("--domain", type=int, default=184)
    parser.add_argument("--port", type=int, default=9046)
    args = parser.parse_args()
    count, interval, duration = (2, 30, 90) if args.smoke else (12, 300, 3600)
    seed = 321
    cfg = rcl.profile(seed, "nominal")
    cfg["milestone"] = "M6-R2-R4"
    cfg["endurance"] = {"wall_seconds":duration,"mission_interval_s":interval,"missions":count}
    presets = {
        "barat": [12.0, 8.75, 3.141592653589793],
        "timur": [27.0, 8.75, 0.0],
        "tengah-barat": [17.0, 8.75, 3.141592653589793],
        "tengah-timur": [23.0, 8.75, 0.0],
    }
    cycle = ("barat","timur","tengah-barat","tengah-timur")
    segments = [{"name":f"M{i+1:02d}-{name}", "world":presets[name],
                 "map":pose_in_map(presets[name], cfg["world_map_origin"])}
                for i,name in enumerate((cycle * ((count+3)//4))[:count])]
    cfg["goal"] = segments[-1]["map"]
    cfg["route_trial"].update(name="R2-R4", segments=segments, checkpoints=[],
                              wall_timeout_s=duration+240)
    root = OUTPUT/"experiments/ky123_m1_m6/M6-Endurance"
    suite = root/(("smoke-" if args.smoke else "run-")+datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S_%f"))
    suite.mkdir(parents=True)
    rcl.write(suite/"profile.json", cfg)
    rcl.write(suite/"machine.json", {"logical_cpu_count":psutil.cpu_count(),
              "physical_cpu_count":psutil.cpu_count(logical=False),"memory_mib":psutil.virtual_memory().total/2**20,
              "kernel":os.uname().release,"cpu_affinity":psutil.Process().cpu_affinity(),
              "cpu_model":next((line.split(":",1)[1].strip() for line in Path("/proc/cpuinfo").read_text().splitlines() if line.startswith("model name")),None)})
    (root/("latest-smoke.txt" if args.smoke else "latest.txt")).write_text(str(suite)+"\n")
    print(f"Suite: {suite}",flush=True)
    print(f"Dashboard live: http://127.0.0.1:{args.port}",flush=True)
    with (suite/"launcher.log").open("w") as log:
        proc = subprocess.Popen([HERE/"run-batch.sh","--profile",suite/"profile.json","--variants",rcl.VARIANT,
                                 "--jobs","1","--domain",str(args.domain),"--port",str(args.port),
                                 "--goal",*map(str,cfg["goal"]),"--seed",str(seed),"--timeout",str(duration*30),
                                 "--exit-when-done"],stdout=log,stderr=subprocess.STDOUT)
        try:
            code = sample(proc,suite)
        except KeyboardInterrupt:
            proc.send_signal(2)
            code = proc.wait(timeout=60)
            raise
    for line in (suite/"launcher.log").read_text().splitlines():
        if line.startswith("Batch: "):
            (suite/"batch.txt").write_text(line.removeprefix("Batch: ")+"\n")
    print(f"Sesi keluar dengan kode {code} · {suite}",flush=True)
    return code

if __name__ == "__main__":
    raise SystemExit(main())
