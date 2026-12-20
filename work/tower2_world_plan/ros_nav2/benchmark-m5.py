#!/usr/bin/env python3
"""Run the frozen M5 comparison matrix and aggregate measured Gazebo results."""
import concurrent.futures
import csv
from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path
import random
import re
import statistics
import subprocess
import sys
import time

import psutil


HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
OUTPUT = ROOT / "outputs/tower2_world_v2/experiments/ky123_m1_m6/M5-full"
MODES = ("F0", "F1", "F2")
SEEDS = tuple(range(101, 111))
CASES = {key: SEEDS for key in ("nominal", "dropout", "odom-freeze", "no-progress")}
CASES["controller-crash"] = SEEDS[:3]
SCAN_GATE = {"detect_s": 1.0, "zero_after_revoke_s": .15, "stop_s": 1.35, "distance_m": .25}
MOVING_GATE = {"xy_m": .10, "yaw_deg": 11.459155902616466}


def save(path, data):
    path.write_text(json.dumps(data, indent=2, allow_nan=False) + "\n")


def write_csv(path, rows):
    if rows:
        with path.open("w", newline="") as handle:
            writer = csv.DictWriter(handle, list(dict.fromkeys(key for row in rows for key in row)))
            writer.writeheader()
            writer.writerows(rows)


def read(path):
    return json.loads(path.read_text())


def resource_snapshot(pid, previous, samples):
    """Sample the supervisor processes only, including their idle F0 counterparts."""
    try:
        children = psutil.Process(pid).children(recursive=True)
    except psutil.NoSuchProcess:
        return
    now = time.monotonic()
    for child in children:
        try:
            args = child.cmdline()
            if not any(arg.endswith("/scan_supervisor.py") or arg.endswith("/motion_watchdog.py") for arg in args):
                continue
            kind = "motion_guard" if "guard" in args else "command_relay" if "relay" in args else "scan_supervisor"
            if kind == "command_relay":
                continue
            cpu = sum(child.cpu_times()[:2])
            rss = child.memory_info().rss / 2**20
        except (psutil.NoSuchProcess, psutil.AccessDenied):
            continue
        old = previous.get(child.pid)
        if old:
            samples.append({"process": kind, "interval_s": now-old[0], "cpu_s": cpu-old[1], "rss_mib": rss})
        previous[child.pid] = now, cpu


def gate(metrics, folder):
    mode, condition = metrics["mode"], metrics["condition"]
    if condition not in ("nominal", "dropout"):
        return
    report = metrics
    checks = {}
    if condition == "nominal":
        checks["goal_within_tolerance"] = (
            report["nav_status"] == 4 and report["goal_error_m"] is not None
            and report["goal_error_m"] <= MOVING_GATE["xy_m"]
            and abs(report["goal_yaw_error_deg"]) <= MOVING_GATE["yaw_deg"])
        motion = [row for row in csv.DictReader((folder/"motion.csv").open())]
        last = int(motion[-1]["stamp_ns"])
        checks["stationary_at_end"] = all(
            float(row["speed_m_s"]) < .015 and float(row["yaw_rate_rad_s"]) < .035
            for row in motion if int(row["stamp_ns"]) >= last-500_000_000)
        if mode != "F0":
            checks["no_false_critical"] = report["critical_samples"] == 0
    elif mode != "F0":
        event_rows = list(csv.DictReader((folder/"supervisor.csv").open()))
        start = report["injected_ns"]
        end = report["restored_ns"]
        detected = report["detected_ns"]
        revoke = report["revoke_ns"]
        zero = report["first_zero_command_ns"]
        delay = (zero-revoke)/1e9 if revoke is not None and zero is not None else None
        report["zero_after_revoke_s"] = max(0, delay) if delay is not None else None
        checks.update(
            no_pre_fault_critical=not any(row["state"] == "critical" and int(row["stamp_ns"]) < start
                                         for row in event_rows),
            critical_detected_in_budget=detected is not None and 0 <= (detected-start)/1e9 <= SCAN_GATE["detect_s"],
        )
        if mode == "F1":
            checks["passive_monitor"] = all(row["permit"] == "" for row in event_rows)
        else:
            checks.update(
                zero_in_budget=delay is not None and delay <= SCAN_GATE["zero_after_revoke_s"],
                actual_stop_in_budget=report["stop_latency_s"] is not None
                    and report["stop_latency_s"] <= SCAN_GATE["stop_s"]
                    and report["stop_distance_m"] <= SCAN_GATE["distance_m"],
                terminal_after_supervisor_cancel=report["supervisor_cancel"] and report["nav_status"] in (5, 6),
                no_resume=report["resumed"] is False,
                stays_locked_after_scan_returns=any(int(row["stamp_ns"]) > end for row in event_rows)
                    and revoke is not None and all(row["permit"] == "False" for row in event_rows
                                                  if int(row["stamp_ns"]) >= revoke),
            )
    report.update(gate_checks=checks, gate_result=("baseline" if not checks else
                  "PASS" if all(checks.values()) else "FAIL"))


def prepare(suite):
    tasks = []
    for seed in SEEDS:
        rng = random.Random(seed)
        perturbation = [rng.uniform(-.025, .025), rng.uniform(-.035, .035), rng.uniform(-.02, .02)]
        for condition, seeds in CASES.items():
            if seed not in seeds:
                continue
            for mode in MODES:
                case = f"{mode}-{condition}"
                folder = suite / f"seed-{seed}" / case
                folder.mkdir(parents=True)
                profile_path = folder / "profile.json"
                subprocess.run([sys.executable, HERE/"evaluate-m5.py", "profile", profile_path, case], check=True)
                profile = read(profile_path)
                profile["seed"] = seed
                profile["spawn"] = [value+delta for value, delta in zip(profile["spawn"], perturbation)]
                if condition == "nominal":
                    profile["m5_comparison"]["observe_goal_s"] = 60.0
                save(profile_path, profile)
                tasks.append((seed, condition, mode, folder))

    freeze = {}
    code_files = sorted({
        *HERE.glob("*.py"), *HERE.glob("*.sh"), *HERE.glob("*.yaml"), *HERE.glob("*.xml"),
        *(ROOT/"work/tower2_world_plan/ros_stage3").glob("*.py"),
    })
    for path in code_files:
        freeze[str(path.relative_to(ROOT))] = hashlib.sha256(path.read_bytes()).hexdigest()
    save(suite/"protocol.json", {
        "seeds": CASES, "nominal_observation_s": 60, "scan_gate": SCAN_GATE, "nominal_gate": MOVING_GATE,
        "analysis": "Paired by condition and seed. F1 diagnoses, F2 diagnoses and acts. One nominal window per run.",
        "seed_variation": "Gazebo seed plus seed-based initial x/y/yaw offsets. Target fixed.",
        "max_initial_offsets": {"x_m": .025, "y_m": .035, "yaw_rad": .02},
        "resource_scope": "Per-process CPU seconds per sampled wall second and peak sampled RSS, measured across the launcher lifetime.",
        "source_sha256": freeze,
    })
    return tasks


def run_trial(task, slot):
    seed, condition, mode, folder = task
    variant = ("ekf-rf2o-imu1-wheel-off" if condition in ("nominal", "dropout")
               else "ekf-rf2o-imu3-wheel-off")
    profile = read(folder/"profile.json")
    command = [HERE/"run-batch.sh", "--profile", folder/"profile.json", "--variants", variant,
               "--jobs", "1", "--domain", str(210+slot), "--port", str(8890+slot),
               "--goal", *map(str, profile["goal"]), "--seed", str(seed),
               "--timeout", "75" if condition == "nominal" else "28", "--exit-when-done"]
    outcome = {}
    for attempt in (1, 2):
        log = folder/f"attempt-{attempt}.log"
        started = time.monotonic()
        samples = []
        with log.open("w") as handle:
            proc = subprocess.Popen(["timeout", "--kill-after=30s", "-s", "INT", "275",
                                     *command], stdout=handle, stderr=subprocess.STDOUT)
            previous = {}
            while proc.poll() is None:
                resource_snapshot(proc.pid, previous, samples)
                time.sleep(1)
        write_csv(folder/f"resources-{attempt}.csv", samples)
        batches = re.findall(r"^Batch: (.+)$", log.read_text(), flags=re.M)
        outcome = {"seed": seed, "condition": condition, "mode": mode,
                   "attempt": attempt, "wall_elapsed_s": time.monotonic()-started,
                   "launcher_rc": proc.returncode, "variant": variant, "gate_result": "INVALID"}
        if batches:
            batch = Path(batches[-1])
            outcome["batch"] = str(batch)
            (folder/f"attempt-{attempt}-batch.txt").write_text(str(batch)+"\n")
            with (folder/f"attempt-{attempt}-evaluation.log").open("w") as handle:
                result = subprocess.run([sys.executable, HERE/"evaluate-m5.py", "trial", batch, folder],
                                        stdout=handle, stderr=subprocess.STDOUT)
            if result.returncode == 0:
                metrics = read(folder/"metrics.json")
                gate(metrics, folder)
                outcome.update(metrics)
                status = read(batch/variant/"status.json")
                outcome["rtf_mean"] = status.get("rtf_mean")
                for kind in ("scan_supervisor", "motion_guard"):
                    rows = [s for s in samples if s["process"] == kind]
                    if rows:
                        outcome[f"{kind}_cpu_core_pct"] = 100*sum(r["cpu_s"] for r in rows)/sum(r["interval_s"] for r in rows)
                        outcome[f"{kind}_peak_rss_mib"] = max(r["rss_mib"] for r in rows)
                save(folder/"metrics.json", outcome)
                break
    save(folder/"result.json", outcome)
    print(f"{seed} {mode}-{condition}: {outcome['gate_result']}", flush=True)
    return outcome


def aggregate(suite, results):
    report = sorted(results, key=lambda row: (row["condition"], row["seed"], row["mode"]))
    write_csv(suite/"trials.csv", report)
    groups = []
    paired = []
    fields = ("detection_latency_s", "first_zero_latency_s", "zero_after_revoke_s", "stop_latency_s",
              "stop_distance_m", "motion_during_fault_m", "goal_error_m", "rtf_mean",
              "scan_supervisor_cpu_core_pct", "scan_supervisor_peak_rss_mib",
              "motion_guard_cpu_core_pct", "motion_guard_peak_rss_mib")
    for condition, seeds in CASES.items():
        pairs = {}
        for seed in seeds:
            by_mode = {r["mode"]: r for r in report if r["condition"] == condition and r["seed"] == seed}
            if len(by_mode) != 3 or any(r["gate_result"] == "INVALID" for r in by_mode.values()):
                continue
            pairs[seed] = by_mode
            entry = {"condition": condition, "seed": seed}
            for field in fields:
                for mode in ("F1", "F2"):
                    left, right = by_mode["F0"].get(field), by_mode[mode].get(field)
                    if left is not None and right is not None:
                        entry[f"{mode}_minus_F0_{field}"] = right-left
            paired.append(entry)
        for mode in MODES:
            rows = [r for r in report if r["condition"] == condition and r["mode"] == mode]
            valid = [r for r in rows if r["gate_result"] != "INVALID"]
            group = {"condition": condition, "mode": mode, "planned": len(seeds), "valid": len(valid),
                     "matched_seeds": len(pairs),
                     **{key: sum(r["gate_result"] == value for r in valid)
                        for key, value in (("pass", "PASS"), ("fail", "FAIL"), ("baseline", "baseline"))},
                     "invalid": len(rows)-len(valid), "not_run": len(seeds)-len(rows),
                     "false_critical_nominal_windows": (sum(r["critical_samples"] > 0 for r in valid)
                                                        if condition == "nominal" and mode != "F0" else None),
                     "resumed": sum(r.get("resumed") is True for r in valid)}
            for field in fields:
                values = [r[field] for r in valid if r.get(field) is not None]
                if values:
                    group.update({f"{field}_n": len(values), f"{field}_median": statistics.median(values),
                                  f"{field}_mean": statistics.mean(values), f"{field}_max": max(values)})
            groups.append(group)
    write_csv(suite/"paired-deltas.csv", paired)
    write_csv(suite/"summary.csv", groups)
    save(suite/"summary.json", {"groups": groups, "completed": len(results)})


def run_slot(slot, tasks, suite):
    for task in tasks:
        folder = task[-1]
        if not (folder/"result.json").exists():
            run_trial(task, slot)


def main():
    slots = int(os.environ.get("KY123_M5_BENCHMARK_JOBS", "4"))
    if not 1 <= slots <= 4:
        raise SystemExit("Pilih 1–4 slot.")
    suite = OUTPUT / ("benchmark-" + datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S_%f"))
    suite.mkdir(parents=True)
    tasks = prepare(suite)
    print(f"M5 benchmark: {suite} · {len(tasks)} trial · {slots} slot", flush=True)
    with concurrent.futures.ThreadPoolExecutor(max_workers=slots) as executor:
        futures = [executor.submit(run_slot, slot, tasks[slot::slots], suite) for slot in range(slots)]
        try:
            for future in concurrent.futures.as_completed(futures):
                future.result()
        finally:
            aggregate(suite, [read(p) for p in suite.glob("seed-*/*/result.json")])
    print(f"Hasil: {suite/'summary.csv'}", flush=True)


if __name__ == "__main__":
    main()
