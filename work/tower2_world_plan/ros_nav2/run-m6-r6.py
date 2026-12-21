#!/usr/bin/env python3
"""Paired CPU and RAM load trials on two fixed-affinity Gazebo lanes."""
import argparse
import concurrent.futures
import csv
from datetime import datetime, timezone
import hashlib
import importlib.util
import json
import multiprocessing as mp
import os
from pathlib import Path
import sys
import time

import psutil

from nav_batch import HERE, OUTPUT

spec = importlib.util.spec_from_file_location("rcl", HERE / "run-m6-rcl.py")
rcl = importlib.util.module_from_spec(spec)
spec.loader.exec_module(rcl)

PARENT=OUTPUT/"experiments/ky123_m1_m6/M6-R6"
SEEDS=tuple(range(331,341))
LANES=((0,1,2,3),(4,5,6,7))
LANE_RAM_MIB=1024
CPU_DUTY=.75
CPU_WORKERS=2
MIN_AVAILABLE_MIB=1536


def load_cpu(cpu, stop, ready):
    os.sched_setaffinity(0,{cpu})
    period=.10
    value=1
    ready.set()
    while not stop.is_set():
        began=time.monotonic()
        burn_until=began+period*CPU_DUTY
        while time.monotonic()<burn_until:
            for _ in range(128):
                value=(value*1664525+1013904223)&0xFFFFFFFF
        stop.wait(max(0,began+period-time.monotonic()))


def load_ram(cpu, stop, ready):
    os.sched_setaffinity(0,{cpu})
    pages=bytearray(LANE_RAM_MIB*2**20)
    stride=os.sysconf("SC_PAGESIZE")
    for index in range(0,len(pages),stride):
        pages[index]=1
    ready.set()
    value=2
    while not stop.wait(1):
        for index in range(0,len(pages),stride):
            pages[index]=value
        value=1 if value==2 else 2


def monitor_load(path, workers, stop):
    processes=[psutil.Process(p.pid) for p in workers]
    previous=[p.cpu_times() for p in processes]
    before=time.monotonic()
    with path.open("w",newline="",buffering=1) as f:
        writer=csv.writer(f,lineterminator="\n")
        writer.writerow(("wall_ns","load_cpu_core_pct","load_ram_worker_rss_mib",
                         "host_available_mib","host_swap_used_mib","load_workers_alive"))
        while not stop.wait(1):
            now=time.monotonic()
            try:
                current=[p.cpu_times() for p in processes]
                rss=processes[-1].memory_info().rss/2**20 if processes else 0
            except (psutil.NoSuchProcess,psutil.AccessDenied):
                break
            cpu=sum(a.user+a.system-b.user-b.system for a,b in zip(current,previous))
            writer.writerow((time.time_ns(),100*cpu/(now-before),rss,psutil.virtual_memory().available/2**20,
                             psutil.swap_memory().used/2**20,
                             sum(p.status()!=psutil.STATUS_ZOMBIE for p in processes)))
            previous,before=current,now


def trial(suite, seed, condition, lane, cpus):
    original=os.sched_getaffinity(0)
    os.sched_setaffinity(0,cpus)
    ctx=mp.get_context("spawn")
    load_stop=ctx.Event()
    sampler_stop=ctx.Event()
    workers=[]
    sampler=None
    folder=suite/f"{condition}-{seed}"
    folder.mkdir(exist_ok=True)
    try:
        desired=[]
        if condition=="loaded":
            desired=[(load_cpu,cpu) for cpu in cpus[:CPU_WORKERS]]+[(load_ram,cpus[0])]
        for job,cpu in desired:
            ready=ctx.Event()
            child=ctx.Process(target=job,args=(cpu,load_stop,ready))
            child.start()
            workers.append(child)
            if not ready.wait(25) or not child.is_alive():
                raise RuntimeError(f"Beban {job.__name__} belum aktif pada seed {seed}.")
        import threading
        sampler=threading.Thread(target=monitor_load,args=(folder/"load.csv",workers,sampler_stop))
        sampler.start()
        cfg=rcl.profile(seed,"A10")
        cfg.update(milestone="M6-R6",scenario=condition,r6_timing=True,
                   r6_load={"cpus":list(cpus),"workers":len(workers),
                            "cpu_workers":CPU_WORKERS if workers else 0,
                            "cpu_worker_duty":CPU_DUTY if workers else 0,
                            "ram_working_set_mib":LANE_RAM_MIB if workers else 0})
        rcl.run_one(suite,seed,condition,lane,False,trial_profile=cfg,observe=3)
    finally:
        sampler_stop.set()
        if sampler:
            sampler.join()
        load_stop.set()
        for p in workers:
            p.join(5)
            if p.is_alive():
                p.terminate()
                p.join(5)
        os.sched_setaffinity(0,original)


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument("--seed", type=int, action="append")
    args=parser.parse_args()
    seeds=tuple(dict.fromkeys(args.seed)) if args.seed else SEEDS
    if set(seeds)-set(SEEDS):
        parser.error("Seed R6 harus di antara 331 dan 340.")
    if not all(set(cpus)<=os.sched_getaffinity(0) for cpus in LANES):
        parser.error("Host ini memerlukan dua grup CPU 0–3 dan 4–7 yang dapat digunakan.")
    if psutil.virtual_memory().available/2**20 < 6500:
        parser.error("RAM tersedia kurang dari 6500 MiB untuk dua lane Gazebo dan dua working set.")
    suite=PARENT/(("subset-" if args.seed else "final-")+
                  datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S_%f"))
    suite.mkdir(parents=True)
    os.environ.setdefault("KY123_RCL_DOMAIN_BASE","176")
    os.environ.setdefault("KY123_RCL_PORT_BASE","9101")
    frozen=[HERE/f for f in ("run-m6-r6.py","r6_timing_probe.py","run-m6-rcl.py","nav_batch.py",
                             "evaluate-m6-rcl.py","nav2_params.yaml","bounded_recovery.xml")]
    rcl.write(suite/"protocol.json",{
        "experiment":"M6 R6","seeds":seeds,"conditions":["baseline","loaded"],"route":"R-CL A10",
        "gates":rcl.GATE,"deadline_ms":100,"max_deadline_miss_fraction":.01,
        "lanes":LANES,"cpu_workers_per_loaded_lane":CPU_WORKERS,"cpu_duty":CPU_DUTY,
        "ram_working_set_mib_per_loaded_lane":LANE_RAM_MIB,
        "min_host_available_mib":MIN_AVAILABLE_MIB,
        "source_sha256":{p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in frozen},
    })
    print(f"R6: {suite} · {len(seeds)*2} trial",flush=True)
    with concurrent.futures.ThreadPoolExecutor(max_workers=len(LANES)) as pool:
        for offset in range(0,len(seeds),len(LANES)):
            group=seeds[offset:offset+len(LANES)]
            order=("baseline","loaded") if (offset//len(LANES))%2==0 else ("loaded","baseline")
            for condition in order:
                if psutil.virtual_memory().available/2**20 < (6500 if condition=="loaded" else 4500):
                    raise RuntimeError("RAM tersedia turun di bawah batas awal gelombang; trial sebelumnya tersimpan.")
                tasks=[pool.submit(trial,suite,seed,condition,lane,LANES[lane])
                       for lane,seed in enumerate(group)]
                for task in tasks:
                    task.result()
    rcl.aggregate(suite,len(seeds),("baseline","loaded"))
    if not args.seed and (suite/"summary.json").is_file():
        (PARENT/"latest.txt").write_text(str(suite)+"\n")


if __name__=="__main__":
    main()
