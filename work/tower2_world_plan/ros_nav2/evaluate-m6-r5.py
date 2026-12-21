#!/usr/bin/env python3
"""Audit paired R5 trials and summarize sensor evidence and held-out outcomes."""
import argparse
from collections import Counter, defaultdict
import csv
import hashlib
import json
from pathlib import Path
from statistics import median, stdev
from xml.etree import ElementTree as ET

import numpy as np
from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageFilter, StorageOptions
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
import yaml

BASELINE = "baseline"
CONDITIONS = (BASELINE, "noise", "pose", "combined")
FIELDS = ("sim_elapsed_s", "distance_m", "min_clearance_m", "endpoint_xy_m",
          "endpoint_yaw_rad", "rmse_xy_m", "rmse_yaw_deg")


def load(path):
    return json.loads(path.read_text())


def save(path, data):
    path.write_text(json.dumps(data,indent=2,allow_nan=False)+"\n")


def stationary_inputs(bag):
    gyros = [f"/imu_{index}/raw" for index in range(1,5)]
    topics = ["/batch/route_events","/batch/raw_scan","/gazebo/ky123_pose",*gyros]
    reader = SequentialReader()
    reader.open(StorageOptions(uri=str(bag),storage_id="mcap"),ConverterOptions("",""))
    reader.set_filter(StorageFilter(topics=topics))
    gyro, accel, scans, poses = defaultdict(list), defaultdict(list), [], []
    while reader.has_next():
        topic, data, *_ = reader.read_next_ext()
        if topic == "/batch/route_events":
            if json.loads(deserialize_message(data,String).data)["event"]=="requested":
                break
        elif topic == "/batch/raw_scan":
            msg=deserialize_message(data,LaserScan)
            scans.append(np.array(msg.ranges))
        elif topic in gyros:
            reading=deserialize_message(data,Imu)
            gyro[topic].append(reading.angular_velocity.z)
            accel[topic].append(reading.linear_acceleration.x)
        elif topic == "/gazebo/ky123_pose":
            msg=deserialize_message(data,TFMessage)
            poses.extend((t.transform.translation.x,t.transform.translation.y) for t in msg.transforms
                         if t.child_frame_id=="mysella_ky123")
    ranges=np.asarray(scans)[-16:]
    valid=np.all(np.isfinite(ranges)&(ranges>.2)&(ranges<11.7),axis=0) if len(ranges)>1 else []
    lidar = float(np.median(np.std(ranges[:,valid],axis=0,ddof=1))) if np.any(valid) else None
    gyro_std={topic:stdev(values[-140:]) for topic,values in gyro.items() if len(values)>1}
    accel_std={topic:stdev(values[-140:]) for topic,values in accel.items() if len(values)>1}
    return {"scan_messages_before_goal":len(scans),"lidar_valid_beams_all_scans":int(np.sum(valid)),
            "lidar_beam_temporal_stddev_median_m":lidar,"gyro_z_stddev_rad_s":gyro_std,
            "accel_x_stddev_m_s2":accel_std,
            "imu_messages_before_goal":{key:len(val) for key,val in gyro.items()},
            "pre_goal_xy_span_m":float(np.max(np.linalg.norm(np.asarray(poses)-poses[-1],axis=1))) if poses else None}


def fusion_samples(bag, begin, end):
    topic="/imu/fusion_status"
    reader=SequentialReader()
    reader.open(StorageOptions(uri=str(bag),storage_id="mcap"),ConverterOptions("",""))
    reader.set_filter(StorageFilter(topics=[topic]))
    accepted=Counter()
    advisory=0
    while reader.has_next():
        name,data,stamp,*_=reader.read_next_ext()
        if stamp>end:
            break
        if name!=topic or stamp<begin:
            continue
        status=json.loads(deserialize_message(data,String).data)
        accepted[len(status["accepted"])]+=1
        advisory+=bool(status["safe_action_required"])
    return {"accepted_channel_counts":dict(sorted(accepted.items())),
            "samples":sum(accepted.values()),"safe_action_advisory_samples":advisory}


def normalized_config(batch):
    world=ET.parse(batch/"world.sdf")
    chair=world.find(".//model[@name='mysella_ky123']")
    chair.find("pose").text="POSE"
    ray=chair.find(".//sensor[@name='front_lidar']/ray")
    if (noise:=ray.find("noise")) is not None:
        ray.remove(noise)
    for sensor in chair.findall(".//sensor[@type='imu']/imu"):
        for value in sensor.findall(".//noise/stddev"):
            value.text="VARIANCE"
    nav=yaml.safe_load((batch/"nav.yaml").read_text())
    default=nav["bt_navigator"]["ros__parameters"]
    default["default_nav_to_pose_bt_xml"]=Path(default["default_nav_to_pose_bt_xml"]).name
    slam=yaml.safe_load((batch/"slam.yaml").read_text())
    slam["slam_toolbox"]["ros__parameters"].pop("map_start_pose")
    return (ET.tostring(world.getroot()),nav,slam,
            (batch/"bridge.yaml").read_bytes(),(batch/"bounded_recovery.xml").read_bytes())


def audit_trial(folder):
    row=load(folder/"metrics.json")
    bag,batch=Path(row["bag"]),Path(row["batch"])
    metadata=yaml.safe_load((bag/"metadata.yaml").read_text())["rosbag2_bagfile_information"]
    topics={t["topic_metadata"]["name"] for t in metadata["topics_with_message_count"] if t["message_count"]}
    required={"/batch/route_events","/batch/raw_scan","/scan","/gazebo/ky123_pose","/tf","/tf_static",
              "/nav2/baseline_map","/plan","/odom","/imu/data_fused","/batch/contact_summary",
              *(f"/imu_{index}/raw" for index in range(1,5))}
    files=[bag/part for part in metadata["relative_file_paths"]]
    for path in files:
        with path.open("rb") as f:
            magic=f.read(8)
            f.seek(-8,2)
            assert magic==f.read(8)==b"\x89MCAP0\r\n",path
    assert required<=topics and files,(bag,sorted(required-topics))
    row["pose_spawn_world"] = load(batch/"profile.json")["spawn"]
    row["sensor_evidence"] = stationary_inputs(bag)
    events=load(folder/"route-events.json")
    row["imu_fusion"] = (fusion_samples(bag,events[0]["stamp_ns"],events[-1]["stamp_ns"]) if events else None)
    row["mcap_files"] = len(files)
    row["recording_bytes"] = sum(f.stat().st_size for f in files)
    return row


def difference(pairs, key):
    values=[changed[key]-reference[key] for reference,changed in pairs
            if reference.get(key) is not None and changed.get(key) is not None]
    return median(values) if values else None


def main(suite):
    protocol=load(suite/"protocol.json")
    seeds=protocol["seeds"]
    archives=Path(protocol["archived_dijkstra_suite"])
    historical=[load(p) for p in sorted(archives.glob("A10-*/metrics.json"))]
    expected_config=normalized_config(Path(historical[0]["batch"]))
    pairs={}
    for seed in seeds:
        group={}
        for condition in CONDITIONS:
            folder=suite/f"{condition}-{seed}"
            if not (folder/"metrics.json").exists():
                continue
            row=audit_trial(folder)
            assert row["seed"]==seed and row["condition"]==condition,folder
            batch=Path(row["batch"])
            cfg=load(batch/"profile.json")
            assert normalized_config(batch)==expected_config,folder
            assert cfg.get("sensor_noise")==(
                protocol["noise"] if condition in ("noise","combined") else None),folder
            offset=cfg.get("r5_spawn_offset")
            assert bool(offset)==(condition in ("pose","combined")),folder
            if offset:
                assert all(abs(value)<=limit for value,limit in
                           zip(offset,protocol["spawn_offset_limits_m_m_rad"],strict=True)),folder
            group[condition]=row
        for a,b in ((BASELINE,"noise"),("pose","combined")):
            if {a,b}<=group.keys():
                assert group[a]["pose_spawn_world"]==group[b]["pose_spawn_world"],(seed,a,b)
        pairs[seed]=group
    rows=[r for group in pairs.values() for r in group.values()]
    assert len({row["bag"] for row in rows})==len(rows)
    baseline_gate=load(suite/"summary.json")["conditions"]
    summary={}
    matched=[]
    for condition in CONDITIONS:
        current=[group[condition] for group in pairs.values() if condition in group]
        good=[r for r in current if r["gate_result"]=="PASS"]
        comparison=[(group[BASELINE],group[condition]) for group in pairs.values()
                    if {BASELINE,condition}<=group.keys()]
        both=[(a,b) for a,b in comparison if a["gate_result"]==b["gate_result"]=="PASS"]
        for a,b in comparison:
            pair={"seed":a["seed"],"variant":condition,"baseline_gate":a["gate_result"],
                  "variant_gate":b["gate_result"],"baseline_bag":a["bag"],"variant_bag":b["bag"]}
            for key in FIELDS:
                pair["delta_"+key]=b[key]-a[key] if (a,b) in both and None not in (a.get(key),b.get(key)) else None
            if condition!=BASELINE:
                matched.append(pair)
        gyro=[value for r in current for key,value in r["sensor_evidence"]["gyro_z_stddev_rad_s"].items()
              if key!="/imu_4/raw"]
        lidar=[r["sensor_evidence"]["lidar_beam_temporal_stddev_median_m"] for r in current
               if r["sensor_evidence"]["lidar_beam_temporal_stddev_median_m"] is not None]
        accel=[value for r in current for key,value in r["sensor_evidence"]["accel_x_stddev_m_s2"].items()
               if key!="/imu_4/raw"]
        fusion=[r["imu_fusion"] for r in current if r["imu_fusion"]]
        summary[condition]={"valid":len(current),"pass":len(good),"gate":baseline_gate[condition]["gate_pass"],
                            "paired_success_count":len(both),
                            "success_to_fail":[a["seed"] for a,b in comparison if a["gate_result"]=="PASS" and b["gate_result"]!="PASS"],
                            "fail_to_success":[a["seed"] for a,b in comparison if a["gate_result"]!="PASS" and b["gate_result"]=="PASS"],
                            "contact_pairs":sum(r["external_contact_pairs"] for r in current),
                            "failed_checks":dict(Counter(k for r in current for k,v in r["gate_checks"].items() if not v)),
                            "paired_median_delta":{k:difference(both,k) for k in FIELDS},
                            "success_median":{k:median([r[k] for r in good if r.get(k) is not None])
                                              if any(r.get(k) is not None for r in good) else None for k in FIELDS},
                            "lidar_beam_temporal_stddev_median_m":median(lidar) if lidar else None,
                            "gyro_z_temporal_stddev_median_rad_s":median(gyro) if gyro else None,
                            "accel_x_temporal_stddev_median_m_s2":median(accel) if accel else None,
                            "imu_fusion_samples":sum(f["samples"] for f in fusion),
                            "imu_safe_action_advisory_samples":sum(f["safe_action_advisory_samples"] for f in fusion)}
    reference=summary[BASELINE]
    signal_gate=all(
        summary[condition]["lidar_beam_temporal_stddev_median_m"] is not None and
        summary[condition]["lidar_beam_temporal_stddev_median_m"] > .01 and
        summary[condition]["gyro_z_temporal_stddev_median_rad_s"] is not None and
        reference["gyro_z_temporal_stddev_median_rad_s"] is not None and
        summary[condition]["gyro_z_temporal_stddev_median_rad_s"] >= 1.5*reference["gyro_z_temporal_stddev_median_rad_s"]
        for condition in ("noise","combined")
    )
    report={"status":"PASS" if len(rows)==len(seeds)*4 and signal_gate and all(v["gate"] for v in summary.values()) else "FAIL",
            "seeds":seeds,"conditions":summary,"recordings":len(rows),"recordings_expected":len(seeds)*4,
            "sensor_stress_observed":signal_gate,
            "archived_A10_dijkstra":{"pass":sum(r["gate_result"]=="PASS" for r in historical),
                                     "valid":len(historical),"seeds":sorted(r["seed"] for r in historical)},
            "fixed_config_matches_archived_dijkstra":True,
            "recording_bytes":sum(r["recording_bytes"] for r in rows),
            "protocol_sha256":hashlib.sha256((suite/"protocol.json").read_bytes()).hexdigest()}
    save(suite/"r5-comparison.json",report)
    save(suite/"r5-audit.json",rows)
    with (suite/"r5-paired.csv").open("w",newline="") as f:
        if matched:
            writer=csv.DictWriter(f,fieldnames=list(matched[0]),lineterminator="\n")
            writer.writeheader()
            writer.writerows(matched)
    print(json.dumps(report,indent=2))


if __name__=="__main__":
    cli=argparse.ArgumentParser()
    cli.add_argument("suite",type=Path)
    main(cli.parse_args().suite)
