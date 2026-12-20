#!/usr/bin/env python3
"""Evaluate sequential KY123 missions, full-run telemetry, and resource stability."""
from collections import defaultdict
import csv
import json
import math
from pathlib import Path
import re
from statistics import mean, median, quantiles
import sys

from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageFilter, StorageOptions
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
import yaml

VARIANT = "ekf-rf2o-imu3-wheel-off"
NS = 1_000_000_000


def load(path):
    return json.loads(path.read_text())


def save(path, obj):
    path.write_text(json.dumps(obj, indent=2, allow_nan=False) + "\n")


def stats(values):
    return {"n":len(values), "mean":mean(values),
            "p95":quantiles(values,n=100,method="inclusive")[94] if len(values)>1 else values[0],
            "max":max(values)} if values else {"n":0,"mean":None,"p95":None,"max":None}


def records(bag):
    types = {"/batch/route_events":String,"/batch/scan_supervisor":String,
             "/batch/contact_summary":String,"/gazebo/ky123_pose":TFMessage,
             "/scan":LaserScan,"/odom":Odometry}
    topics = [*types, "/batch/nav_cmd_vel"]
    reader = SequentialReader()
    reader.open(StorageOptions(uri=str(bag),storage_id="mcap"),ConverterOptions("",""))
    reader.set_filter(StorageFilter(topics=topics))
    values = defaultdict(list)
    while reader.has_next():
        topic,data,receipt,*_ = reader.read_next_ext()
        if topic not in topics:
            continue
        if topic == "/batch/nav_cmd_vel":
            values[topic].append(receipt)
            continue
        msg = deserialize_message(data,types[topic])
        if topic == "/gazebo/ky123_pose":
            model=next((t for t in msg.transforms if t.child_frame_id=="mysella_ky123"),None)
            if model is not None:
                p,q,t=model.transform.translation,model.transform.rotation,model.header.stamp
                values[topic].append((t.sec*NS+t.nanosec,p.x,p.y,
                    math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))))
        elif topic in ("/scan","/odom"):
            t=msg.header.stamp
            values[topic].append((receipt,t.sec*NS+t.nanosec))
        else:
            decoded=json.loads(msg.data)
            if topic != "/batch/contact_summary" or not values[topic]:
                values[topic].append(decoded)
            else:
                # Contact messages carry cumulative counters. Preserve first and last.
                values[topic][1:]=[decoded]
    return values


def assess_missions(profile, events, poses, commands, frequency):
    missions=[]
    for segment in profile["route_trial"]["segments"]:
        related=[e for e in events if e["name"]==segment["name"]]
        sequence=[e for e in related if e["event"] in ("requested","accepted","terminal")]
        mission={"name":segment["name"],"target_world":segment["world"],
                 "lifecycle":[e["event"] for e in related],"passed":False}
        if [e["event"] for e in sequence]==["requested","accepted","terminal"]:
            request,accepted,terminal=sequence
            asked,done=request["stamp_ns"],terminal["stamp_ns"]
            actual=next((p for p in reversed(poses) if p[0]<=done),None)
            ordered = asked <= accepted["stamp_ns"] <= done
            same_goal = terminal["goal_id"]==accepted["goal_id"]
            mission.update(goal_id=accepted["goal_id"],status=terminal["nav_status"],
                           error_code=terminal["error_code"],error=terminal["error_msg"],
                           wall_terminal_s=terminal["wall_elapsed_s"],requested_sim_ns=asked,
                           finished_sim_ns=done,sim_duration_s=(done-asked)/NS,
                           Nav2_accept_ms=(accepted["stamp_ns"]-asked)/1e6,
                           ordered_matching_goal=ordered and same_goal)
            motion=sorted(set(t for t in commands if accepted["stamp_ns"]<=t<=done))
            gaps=[(b-a)/NS for a,b in zip(motion,motion[1:])]
            nominal=1/frequency
            mission.update(controller_intervals=len(gaps),
                           controller_misses=sum(g > 1.5*nominal for g in gaps),
                           controller_abs_jitter_ms=stats([abs(g-nominal)*1000 for g in gaps]))
            if actual and done-actual[0] <= profile["route_trial"]["gate"]["max_pose_gap_s"]*NS:
                target=segment["world"]
                xy=math.dist(actual[1:3],target[:2])
                yaw=abs(math.remainder(actual[3]-target[2],math.tau))
                gate=profile["route_trial"]["gate"]
                # Measure stopping against Gazebo poses during the inter-mission dwell.
                stop_samples=[p for p in poses if done<=p[0]<=done+2*NS]
                speed=[]
                turn=[]
                for a,b in zip(stop_samples,stop_samples[1:]):
                    dt=(b[0]-a[0])/NS
                    if dt>0:
                        speed.append(math.dist(a[1:3],b[1:3])/dt)
                        turn.append(abs(math.remainder(b[3]-a[3],math.tau))/dt)
                idle=(bool(speed) and (stop_samples[-1][0]-stop_samples[0][0])/NS>=gate["idle_hold_s"]
                      and max(speed)<=gate["idle_v_m_s"] and max(turn)<=gate["idle_w_rad_s"])
                mission.update(actual_world=actual[1:],xy_error_m=xy,yaw_error_rad=yaw,
                               idle_after_terminal=idle,
                               max_idle_v_m_s=max(speed,default=None),max_idle_w_rad_s=max(turn,default=None),
                               passed=ordered and same_goal and terminal["nav_status"]==4
                                      and xy<=gate["xy_m"] and yaw<=gate["yaw_rad"])
        missions.append(mission)
    return missions


def process_resources(suite, duration):
    with (suite/"resources.csv").open() as file:
        rows=list(csv.DictReader(file))
    rs=[float(r["rss_mib"]) for r in rows]
    ts=[float(r["wall_s"]) for r in rows]
    window = min(300, duration / 5)
    warmup = min(120, duration / 6)
    blocks = [median(xs) for start in range(math.ceil(warmup),math.floor(duration-window)+1,
              max(1,math.floor(window))) if (xs:=[v for t,v in zip(ts,rs) if start<=t<start+window])]
    groups = defaultdict(list)
    with (suite/"processes.csv").open() as file:
        for row in csv.DictReader(file):
            groups[(row["pid"],row["started_epoch_s"],row["role"])].append(row)
    change=blocks[-1]-blocks[0] if len(blocks)>=2 else None
    slope=median([(b-a)/(window*(j-i)/60) for i,a in enumerate(blocks)
                  for j,b in enumerate(blocks) if j>i]) if len(blocks)>=2 else None
    # Warm-up excluded. Flag sustained rises that exceed 2% of the warm RSS.
    limit=max(32.0,.02*blocks[0]) if blocks else None
    persistent = ([{"pid":p,"start_epoch_s":a,"role":label} for (p,a,label), rs in groups.items()
                  if float(rs[0]["wall_s"])<warmup and float(rs[-1]["wall_s"])>=duration-5])
    return {"cpu_core_pct":stats([float(r["cpu_core_pct"]) for r in rows]),"rss_mib":stats(rs),
            "host_cpu_pct":stats([float(r["host_cpu_pct"]) for r in rows]),
            "rss_block_medians_mib":blocks,"rss_trend_mib_min":slope,"rss_change_mib":change,
            "rss_growth_limit_mib":limit,"sampling_wall_s":ts[-1]-ts[0] if ts else 0,
            "persistent_processes":persistent,
            "per_process":[{"pid":p,"start_epoch_s":a,"role":label,
                            "cpu_core_pct":stats([float(x["cpu_core_pct"]) for x in rs]),
                            "rss_mib":stats([float(x["rss_mib"]) for x in rs])}
                           for (p,a,label),rs in groups.items()]}


def main(suite):
    batch=Path((suite/"batch.txt").read_text().strip())
    run=batch/VARIANT
    status=load(run/"status.json")
    profile=load(batch/"profile.json")
    target=profile["endurance"]
    if not status.get("bag_complete"):
        save(suite/"metrics.json", {"gate_result":"INVALID","reason":status.get("error"),
                                    "missing_bag_topics":status.get("missing_bag_topics"),"batch":str(batch)})
        raise SystemExit("Bag endurance belum lengkap. Cek status.json.")
    bag=Path(status["bag"])
    metadata=yaml.safe_load((bag/"metadata.yaml").read_text())["rosbag2_bagfile_information"]
    topics={t["topic_metadata"]["name"]:t["message_count"] for t in metadata["topics_with_message_count"]}
    required=("/scan","/odom","/batch/nav_cmd_vel","/batch/scan_supervisor","/tf","/tf_static",
              "/batch/goal","/batch/route_events","/plan","/nav2/baseline_map","/gazebo/ky123_pose",
              "/batch/actual_path","/batch/localized_path","/batch/contact_summary",
              "/imu/data_fused",*(f"/imu_{i}/raw" for i in range(1,5)))
    files=[bag/name for name in metadata["relative_file_paths"]]
    magic=b"\x89MCAP0\r\n"
    def closed(path):
        with path.open("rb") as file:
            head=file.read(8)
            file.seek(-8,2)
            return head==file.read(8)==magic
    full_bag=all(topics.get(t,0)>0 for t in required) and bool(files) and all(map(closed,files))
    values=records(bag)
    events=values["/batch/route_events"]
    poses=sorted(set(values["/gazebo/ky123_pose"]))
    commands=values["/batch/nav_cmd_vel"]
    frequency=yaml.safe_load((batch/"nav.yaml").read_text())["controller_server"]["ros__parameters"]["controller_frequency"]
    missions=assess_missions(profile,events,poses,commands,frequency)
    passed=sum(m["passed"] for m in missions)
    ids=[m["goal_id"] for m in missions if "goal_id" in m]
    lifecycle=all(m.get("ordered_matching_goal") for m in missions) and len(set(ids))==len(missions)
    nonoverlap=all(a.get("finished_sim_ns",math.inf)<b.get("requested_sim_ns",0)
                   for a,b in zip(missions,missions[1:]))
    first=status["goal_stamp_ns"]
    end=first+round(status["sim_elapsed_s"]*NS)
    contacts=values["/batch/contact_summary"]
    pairs=contacts[-1]["pairs"] if contacts else []
    external=[p for p in pairs if any("tower2_walls_and_columns" in n or "A10_" in n for n in p["names"])]
    critical=[e for e in values["/batch/scan_supervisor"] if e["state"]=="critical" and first<=e["stamp_ns"]<=end]
    pose_stamps=sorted({p[0] for p in poses if first<=p[0]<=end})
    max_pose_gap=max(((b-a)/NS for a,b in zip(pose_stamps,pose_stamps[1:])),default=None)
    resources=process_resources(suite,target["wall_seconds"])
    observed=sum(m.get("controller_intervals",0) for m in missions)
    misses=sum(m.get("controller_misses",0) for m in missions)
    timing={}
    for topic in ("/scan","/odom"):
        samples=[(r,t) for r,t in values[topic] if first<=r<=end]
        stamps=sorted({t for _,t in samples})
        timing[topic]={"sample_intervals_ms":stats([(b-a)/1e6 for a,b in zip(stamps,stamps[1:])]),
                       "record_receipt_minus_header_ms":stats([(r-t)/1e6 for r,t in samples]),
                       "negative_receipt_minus_header":sum(r<t for r,t in samples)}
    controller_log=(run/"controller_server.log").read_text(errors="replace")
    native_misses=len(re.findall(r"missed its desired rate",controller_log,re.I))
    recorded_current=bool(contacts) and contacts[-1]["stamp_ns"]>=end-NS
    gate={
        "sequential_count":10<=len(ids)<=20 and len(ids)==target["missions"],
        "unique_ordered_lifecycle":lifecycle and nonoverlap,
        "mission_success_ge_90_pct":passed/len(missions)>=.9,
        "wall_time_ge_60_min":status["wall_elapsed_s"]>=3600,
        "no_external_contact":recorded_current and not external,
        "stop_after_each_terminal":all(m.get("idle_after_terminal") for m in missions),
        "no_supervisor_critical":bool(values["/batch/scan_supervisor"]) and not critical,
        "no_unexpected_process_exit":status["phase"] in ("succeeded","goal_failed"),
        "pose_stream_continuous":max_pose_gap is not None and max_pose_gap<=profile["route_trial"]["gate"]["max_pose_gap_s"],
        "recording_complete":full_bag and events==load(run/"mission-events.json"),
        "controller_deadline_miss_le_1_pct":observed>0 and misses/observed<=.01,
        "rss_stable_after_warmup":resources["rss_change_mib"] is not None
                                 and resources["rss_change_mib"]<=resources["rss_growth_limit_mib"],
    }
    result={"gate_result":"PASS" if all(gate.values()) else "FAIL","gates":gate,
            "batch":str(batch),"bag":str(bag),"missions_passed":passed,"missions_planned":len(missions),
            "wall_s":status["wall_elapsed_s"],"sim_s":status["sim_elapsed_s"],"rtf":status["rtf_mean"],
            "controller_frequency_hz":frequency,"deadline_misses":misses,"controller_intervals":observed,
            "deadline_limit_ms":1500/frequency,"controller_native_rate_warnings":native_misses,
            "max_pose_gap_s":max_pose_gap,"external_contacts":external,"supervisor_critical":critical,
            "resource":resources,"timing":timing,"topics":topics,"mcap_files":[f.name for f in files],
            "recorded_mib":sum(f.stat().st_size for f in files)/2**20,"missions":missions}
    save(suite/"metrics.json",result)
    save(suite/"mission-events.json",events)
    with (suite/"missions.csv").open("w",newline="") as file:
        keys=("name","passed","status","error_code","xy_error_m","yaw_error_rad","wall_terminal_s",
              "sim_duration_s","Nav2_accept_ms","controller_intervals","controller_misses","idle_after_terminal",
              "max_idle_v_m_s","max_idle_w_rad_s","error","goal_id")
        writer=csv.DictWriter(file,fieldnames=keys,extrasaction="ignore")
        writer.writeheader()
        writer.writerows(missions)
    print(f"{result['gate_result']} · {passed}/{len(missions)} · wall {result['wall_s']:.1f} s · RTF {result['rtf']:.3f}")
    print(json.dumps(gate,indent=2))


if __name__=="__main__":
    main(Path(sys.argv[1]))
