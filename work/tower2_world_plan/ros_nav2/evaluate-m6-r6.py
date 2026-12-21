#!/usr/bin/env python3
"""Evaluate wall-time and simulation-time timing on the same R6 route windows."""
import argparse
from collections import defaultdict
import csv
import json
from pathlib import Path
import re
from statistics import mean, median, quantiles

from rosbag2_py import ConverterOptions, SequentialReader, StorageFilter, StorageOptions
import yaml

CMD="/batch/nav_cmd_vel"
TOPICS=(CMD,"/scan","/odom")
VARIANT="ekf-rf2o-imu3-wheel-off"


def load(path):
    return json.loads(path.read_text())


def stats(xs):
    return {"count":len(xs),"mean":mean(xs),
            "p95":quantiles(xs,n=100,method="inclusive")[94] if len(xs)>1 else xs[0],
            "max":max(xs)} if xs else {"count":0,"mean":None,"p95":None,"max":None}


def gaps(stamps):
    return [(b-a)/1e6 for a,b in zip(stamps,stamps[1:]) if b>a]


def controller_times(bag):
    reader=SequentialReader()
    reader.open(StorageOptions(uri=str(bag),storage_id="mcap"),ConverterOptions("",""))
    reader.set_filter(StorageFilter(topics=[CMD]))
    stamps=[]
    while reader.has_next():
        topic,_,stamp,*_=reader.read_next_ext()
        if topic==CMD:
            stamps.append(stamp)
    return sorted(set(stamps))


def read_windows(folder):
    events=load(folder/"route-events.json")
    segments=defaultdict(dict)
    for e in events:
        segments[e["name"]][e["event"]]=e
    windows=[]
    for segment in segments.values():
        if {"requested","accepted","terminal"}<=segment.keys():
            requested,accepted,terminal=(segment[k] for k in ("requested","accepted","terminal"))
            windows.append((requested,accepted,terminal))
    return windows


def sample_timing(run, windows, bag, budget_ms, nominal_ms):
    samples=defaultdict(list)
    with (run/"timing.csv").open() as f:
        for rec in csv.DictReader(f):
            samples[rec["topic"]].append({k:int(v) if v else None for k,v in rec.items() if k!="topic"})
    bag_stamps=controller_times(bag)
    values={}
    for topic in TOPICS:
        selected=[r for r in samples[topic] if any(
            a["wall_ns"]<=r["callback_wall_ns"]<=z["wall_ns"] for _,a,z in windows)]
        latency=[(r["callback_wall_ns"]-r["source_wall_ns"])/1e6 for r in selected
                 if 0<r["source_wall_ns"]<=r["callback_wall_ns"]]
        sim_age=[(r["sim_now_ns"]-r["header_sim_ns"])/1e6 for r in selected
                 if r["header_sim_ns"] and r["sim_now_ns"]>=r["header_sim_ns"]]
        values[topic]={"samples":len(selected),"dds_source_to_callback_ms":stats(latency),
                       "sensor_header_age_sim_ms":stats(sim_age)}
    periods={"callback_wall":[],"publisher_wall":[],"recorded_sim":[]}
    for _,a,z in windows:
        selected=[r for r in samples[CMD] if a["monotonic_ns"]<=r["callback_monotonic_ns"]<=z["monotonic_ns"]]
        periods["callback_wall"].extend(gaps([r["callback_monotonic_ns"] for r in selected]))
        periods["publisher_wall"].extend(gaps(sorted({r["source_wall_ns"] for r in selected
                                                     if r["source_wall_ns"]>0})))
        periods["recorded_sim"].extend(gaps([t for t in bag_stamps if a["stamp_ns"]<=t<=z["stamp_ns"]]))
    result={}
    for key,data in periods.items():
        misses=sum(d>budget_ms for d in data)
        result[key]={"period_ms":stats(data),
                     "jitter_abs_ms":stats([abs(d-nominal_ms) for d in data]),
                     "misses":misses,"intervals":len(data),
                     "miss_fraction":misses/len(data) if data else None}
    acceptance=[(a["monotonic_ns"]-r["monotonic_ns"])/1e6 for r,a,_ in windows]
    return {"topics":values,"controller":result,"goal_request_to_accept_wall_ms":stats(acceptance)}


def load_stats(folder, windows, expected_workers):
    with (folder/"load.csv").open() as f:
        readings=[row for row in csv.DictReader(f) if any(
            a["wall_ns"]<=int(row["wall_ns"])<=z["wall_ns"] for _,a,z in windows)]
    cpu=stats([float(r["load_cpu_core_pct"]) for r in readings])
    ram=stats([float(r["load_ram_worker_rss_mib"]) for r in readings])
    counts={int(r["load_workers_alive"]) for r in readings}
    available=min((float(r["host_available_mib"]) for r in readings),default=None)
    swap=[float(r["host_swap_used_mib"]) for r in readings]
    return {"sample_count":len(readings),"cpu_core_pct":cpu,"ram_worker_rss_mib":ram,
            "host_available_mib_min":available,
            "host_swap_used_mib_change":swap[-1]-swap[0] if swap else None,
            "all_load_workers_observed":bool(readings) and counts=={expected_workers}}


def stack_resources(folder, batch):
    attempt=next((p for p in folder.glob("attempt-*-batch.txt") if Path(p.read_text().strip())==batch),None)
    resources=folder/f"resources-{attempt.name.split('-')[1]}.csv" if attempt else None
    if not resources or not resources.is_file():
        return {"cpu_core_pct":stats([]),"rss_mib":stats([])}
    with resources.open() as f:
        rows=list(csv.DictReader(f))
    return {"cpu_core_pct":stats([float(row["cpu_core_pct"]) for row in rows]),
            "rss_mib":stats([float(row["summed_rss_mib"]) for row in rows])}


def audit(folder, protocol):
    row=load(folder/"metrics.json")
    batch,bag=Path(row["batch"]),Path(row["bag"])
    profile=load(batch/"profile.json")
    meta=yaml.safe_load((bag/"metadata.yaml").read_text())["rosbag2_bagfile_information"]
    topic_names={t["topic_metadata"]["name"] for t in meta["topics_with_message_count"] if t["message_count"]}
    required={CMD,"/scan","/odom","/tf","/tf_static","/batch/goal","/batch/route_events",
              "/gazebo/ky123_pose","/nav2/baseline_map","/plan"}
    assert required<=topic_names,(bag,required-topic_names)
    files=[bag/name for name in meta["relative_file_paths"]]
    magic=b"\x89MCAP0\r\n"
    for part in files:
        with part.open("rb") as f:
            head=f.read(8)
            f.seek(-8,2)
            assert head==f.read(8)==magic,part
    windows=read_windows(folder)
    frequency=yaml.safe_load((batch/"nav.yaml").read_text())["controller_server"]["ros__parameters"]["controller_frequency"]
    timing=sample_timing(batch/VARIANT,windows,bag,protocol["deadline_ms"],1000/frequency)
    load_summary=load_stats(folder,windows,profile["r6_load"]["workers"])
    cpu=load_summary["cpu_core_pct"]["mean"]
    ram=load_summary["ram_worker_rss_mib"]["mean"]
    load_delivered=bool(
        load_summary["all_load_workers_observed"] and load_summary["host_available_mib_min"] is not None
        and load_summary["host_available_mib_min"]>=protocol["min_host_available_mib"]
        and (cpu>=100 and ram>=protocol["ram_working_set_mib_per_loaded_lane"]*.95
             if row["condition"]=="loaded" else cpu==ram==0)
    )
    complete_timing=all(t["samples"]>0 and
                        t["dds_source_to_callback_ms"]["count"]/t["samples"]>=.98
                        for t in timing["topics"].values())
    gates={
        "navigation":row["gate_result"]=="PASS",
        "recording_complete":bool(files),
        "load_delivered":load_delivered,
        "timing_coverage":complete_timing,
    }
    for key in ("callback_wall","recorded_sim"):
        value=timing["controller"][key]["miss_fraction"]
        gates[key+"_deadline"]=value is not None and value<=protocol["max_deadline_miss_fraction"]
    native=(batch/VARIANT/"controller_server.log").read_text(errors="replace")
    load_summary["stack"]=stack_resources(folder,batch)
    row.update(navigation_gate=row["gate_result"],gate_result="PASS" if all(gates.values()) else "FAIL",
               r6_gates=gates,r6_timing=timing,r6_resources=load_summary,spawn_world=profile["spawn"],
               r6_load=profile["r6_load"],native_controller_rate_warnings=
               len(re.findall(r"missed its desired rate",native,re.I)),
               recording_bytes=sum(p.stat().st_size for p in files))
    return row


def flatten(row):
    timing=row["r6_timing"]
    out={k:row[k] for k in ("seed","condition","navigation_gate","gate_result","rtf_mean","sim_elapsed_s",
                           "external_contact_pairs","endpoint_xy_m","endpoint_yaw_rad","native_controller_rate_warnings","bag")}
    out["gate_failures"]=",".join(k for k,v in row["r6_gates"].items() if not v)
    for topic,label in ((CMD,"controller"),("/scan","scan"),("/odom","odom")):
        out[f"{label}_dds_callback_p95_ms"]=timing["topics"][topic]["dds_source_to_callback_ms"]["p95"]
    out["goal_accept_wall_p95_ms"]=timing["goal_request_to_accept_wall_ms"]["p95"]
    for key,periods in timing["controller"].items():
        out[f"{key}_jitter_p95_ms"]=periods["jitter_abs_ms"]["p95"]
        out[f"{key}_misses"]=periods["misses"]
        out[f"{key}_intervals"]=periods["intervals"]
        out[f"{key}_miss_pct"]=None if periods["miss_fraction"] is None else 100*periods["miss_fraction"]
    out.update(load_cpu_core_pct_mean=row["r6_resources"]["cpu_core_pct"]["mean"],
               load_ram_worker_rss_mib_mean=row["r6_resources"]["ram_worker_rss_mib"]["mean"],
               host_available_mib_min=row["r6_resources"]["host_available_mib_min"],
               stack_cpu_core_pct_p95=row["r6_resources"]["stack"]["cpu_core_pct"]["p95"],
               stack_rss_mib_p95=row["r6_resources"]["stack"]["rss_mib"]["p95"])
    return out


def dump_csv(path,rows):
    if rows:
        with path.open("w",newline="") as f:
            writer=csv.DictWriter(f,fieldnames=list(rows[0]),lineterminator="\n")
            writer.writeheader()
            writer.writerows(rows)


def validate_pair(a,b):
    assert a["spawn_world"]==b["spawn_world"] and a["r6_load"]["cpus"]==b["r6_load"]["cpus"]
    left,right=Path(a["batch"]),Path(b["batch"])
    for file in ("world.sdf","nav.yaml","bridge.yaml","slam.yaml","bounded_recovery.xml"):
        assert (left/file).read_bytes().replace(str(left).encode(),b"BATCH")==(
            (right/file).read_bytes().replace(str(right).encode(),b"BATCH")),(a["seed"],file)


def main(suite):
    protocol=load(suite/"protocol.json")
    seeds=protocol["seeds"]
    audit_rows=[audit(path.parent,protocol) for path in sorted(suite.glob("*/metrics.json"))]
    paired_map={(r["seed"],r["condition"]):r for r in audit_rows}
    assert len(paired_map)==len(audit_rows)==len({r["bag"] for r in audit_rows})
    flat=[flatten(r) for r in audit_rows]
    by_key={(r["seed"],r["condition"]):r for r in flat}
    fields=("controller_dds_callback_p95_ms","scan_dds_callback_p95_ms","odom_dds_callback_p95_ms",
            "goal_accept_wall_p95_ms","callback_wall_jitter_p95_ms","recorded_sim_jitter_p95_ms",
            "callback_wall_miss_pct","recorded_sim_miss_pct","rtf_mean",
            "stack_cpu_core_pct_p95","stack_rss_mib_p95")
    paired=[]
    for seed in seeds:
        if not all((seed,k) in paired_map for k in ("baseline","loaded")):
            continue
        a,b=(paired_map[seed,k] for k in ("baseline","loaded"))
        validate_pair(a,b)
        x,y=(by_key[seed,k] for k in ("baseline","loaded"))
        paired.append({"seed":seed,"baseline_gate":x["gate_result"],"loaded_gate":y["gate_result"],
                       "baseline_bag":x["bag"],"loaded_bag":y["bag"],
                       **{f"loaded_minus_baseline_{k}":y[k]-x[k] if None not in (x[k],y[k]) else None for k in fields}})
    groups={}
    for key in ("baseline","loaded"):
        r=[a for a in audit_rows if a["condition"]==key]
        cols=[a for a in flat if a["condition"]==key]
        successes=sum(a["gate_result"]=="PASS" for a in r)
        conditions=bool(r) and all(a["contact_free"] and a["gate_checks"]["no_supervisor_critical"]
                                  and a["gate_checks"]["within_timeout"] and a["r6_gates"]["load_delivered"] for a in r)
        group={"valid":len(r),"mission_pass":sum(a["navigation_gate"]=="PASS" for a in r),
               "full_pass":successes,"gate":len(r)==len(seeds) and successes/len(seeds)>=.9 and conditions,
               "external_contact_pairs":sum(a["external_contact_pairs"] for a in r),
               "gate_failures":{g:[a["seed"] for a in r if not a["r6_gates"][g]]
                                for g in (r[0]["r6_gates"] if r else ())},
               "medians":{k:median(v) if (v:=[a[k] for a in cols if a[k] is not None]) else None for k in fields}}
        for timing in ("callback_wall","recorded_sim"):
            misses=sum(a[f"{timing}_misses"] for a in cols)
            intervals=sum(a[f"{timing}_intervals"] for a in cols)
            group[timing+"_pooled"]={"misses":misses,"intervals":intervals,
                                    "pct":100*misses/intervals if intervals else None}
        groups[key]=group
    report={"status":"PASS" if len(paired)==len(seeds) and all(v["gate"] for v in groups.values()) else "FAIL",
            "seeds":seeds,"conditions":groups,"recordings":len(audit_rows),"matched_pairs":len(paired),
            "recorded_bytes":sum(r["recording_bytes"] for r in audit_rows),
            "paired_median_delta":{k:median(v) if (v:=[p[f"loaded_minus_baseline_{k}"] for p in paired
                                                      if p[f"loaded_minus_baseline_{k}"] is not None]) else None for k in fields}}
    dump_csv(suite/"r6-trials.csv",flat)
    dump_csv(suite/"r6-paired.csv",paired)
    (suite/"r6-audit.json").write_text(json.dumps(audit_rows,indent=2,allow_nan=False)+"\n")
    (suite/"r6-comparison.json").write_text(json.dumps(report,indent=2,allow_nan=False)+"\n")
    for row in audit_rows:
        folder=suite/f"{row['condition']}-{row['seed']}"
        (folder/"r6-metrics.json").write_text(json.dumps(row,indent=2,allow_nan=False)+"\n")
    print(json.dumps(report,indent=2))


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("suite",type=Path)
    main(parser.parse_args().suite)
