#!/usr/bin/env python3
"""Build matched M5 profiles and measure the scan fault from each recorded bag."""
import csv
import json
import math
import statistics
import sys
from pathlib import Path

VARIANT = "ekf-rf2o-imu1-wheel-off"
MODES = ("F0", "F1", "F2")
CONDITIONS = ("nominal", "dropout")


def save_json(path, data):
    path.write_text(json.dumps(data, indent=2, allow_nan=False) + "\n")


def profile(path, case_id):
    mode, condition = case_id.split("-", 1)
    root = Path(__file__).resolve().parents[3]
    baseline = root / "outputs/tower2_world_v2/maps/20261216_141104_241199_encoder_on"
    monitor = {"warn_s": 0.45, "critical_s": 0.75}
    imu_fault = condition in ("imu-loss", "imu-bias")
    estimator_fault = condition in ("odom-stop", "odom-freeze", "tf-loss")
    nav_codes = {"planner-error": 1, "controller-error": 1, "no-progress": 105}
    navigation_fault = condition in nav_codes
    watchdog_fault = condition in ("node-hang", "command-stale")
    if watchdog_fault:
        monitor.update(drop_at_s=3.5, duration_s=2.2, fault="dropout")
    elif condition == "no-progress":
        monitor.update(drop_at_s=3.5, duration_s=8.0, fault="dropout")
    elif condition != "nominal" and not navigation_fault:
        monitor.update(drop_at_s=3.5, duration_s=2.2, fault="dropout" if imu_fault or estimator_fault else condition)
    save_json(path, {
        "map_base": str(baseline), "world_map_origin": [19.375, 8.985, 0.005],
        "spawn": [19.8, 9.0, 0.0], "goal": [1.9250509372376279, 0.005374852604513066, -0.005],
        "scenario": case_id, "direct_lifecycle": True, "trace_poses": True,
        "global_scan": True, "global_obstacle_range_m": 2.45, "recovery": True,
        "control_axle_x_m": -0.25, "controller_xy_tolerance": 0.04, "controller_yaw_tolerance": 0.15,
        "seed": 47, "supervisor": monitor,
        **({"watchdog_fault": {"kind": condition, "deadman_s": .35, "critical_s": .60,
            "gate": {"detect_s": .85, "first_zero_s": .50, "stop_s": .85, "distance_m": .16,
                     "terminal_after_restore_s": 2.5}}} if watchdog_fault else {}),
        **({"navigation_fault": {"kind": condition, "expected_code": nav_codes[condition],
            "progress_allowance_s": 3.0, **({"progress_bt": "sequential"} if condition == "no-progress" else {}),
            "gate": {"max_abort_s": 8.0 if condition == "no-progress" else 5.0,
            "max_monitor_s": .20, "max_zero_after_revoke_s": .15, "max_stop_s": .45, "max_stop_m": .08}}}
           if navigation_fault else {}),
        **({"estimator_fault": {"kind": condition, "gate": {"max_detect_s": 1.0,
            "max_zero_after_revoke_s": .15, "max_stop_s": 1.35, "max_stop_m": .25}}}
           if estimator_fault else {}),
        **({"imu_fault": {"kind": condition, "channel": 1, "bias_rad_s": 0.55 if condition == "imu-bias" else 0.0}}
           if imu_fault else {}),
        "m5_comparison": {"mode": mode, "condition": condition,
                          "observe_goal_s": 14.0 if condition == "no-progress" else 12.0},
    })


def read_trace(bag):
    from geometry_msgs.msg import Twist, TwistStamped
    from nav_msgs.msg import Odometry
    from estimator_health import planar_pose
    from rclpy.serialization import deserialize_message
    from rosbag2_py import ConverterOptions, SequentialReader, StorageFilter, StorageOptions
    from sensor_msgs.msg import Imu, LaserScan
    from std_msgs.msg import Bool, String
    from tf2_msgs.msg import TFMessage

    types = {
        "/batch/inject_scan_dropout": Bool, "/batch/scan_supervisor": String,
        "/gazebo/ky123_pose": TFMessage, "/cmd_vel": Twist,
        "/scan": LaserScan, "/batch/raw_scan": LaserScan,
        "/batch/inject_imu_fault": Bool, "/batch/imu_1_pristine": Imu,
        "/imu_1/raw": Imu, "/imu_2/raw": Imu, "/imu_3/raw": Imu, "/imu/data_fused": Imu,
        "/imu/fusion_status": String, "/imu/safe_action_required": Bool,
        "/batch/nav_fault_result": String, "/batch/inject_motion_stall": Bool,
        "/batch/inject_command_fault": Bool, "/batch/controller_cmd": Twist, "/batch/stamped_cmd": TwistStamped,
        "/batch/command_guard": String, "/batch/drive_trial_active": Bool,
        "/batch/bridge_cmd_vel": Twist, "/batch/inject_estimator_fault": Bool, "/odom": Odometry, "/batch/odom_pristine": Odometry,
        "/tf": TFMessage, "/batch/tf_pristine": TFMessage,
    }
    reader = SequentialReader()
    reader.open(StorageOptions(uri=bag), ConverterOptions("", ""))
    reader.set_filter(StorageFilter(topics=list(types)))
    trace = {topic: [] for topic in types}
    while reader.has_next():
        topic, raw, received, *_ = reader.read_next_ext()
        if topic not in types:
            continue
        msg = deserialize_message(raw, types[topic])
        if topic.endswith("/scan_supervisor"):
            trace[topic].append(json.loads(msg.data))
        elif topic == "/batch/command_guard":
            trace[topic].append(json.loads(msg.data))
        elif isinstance(msg, TwistStamped):
            stamp = msg.header.stamp
            trace[topic].append((received, stamp.sec*10**9+stamp.nanosec, msg.twist.linear.x, msg.twist.angular.z))
        elif topic == "/batch/nav_fault_result":
            trace[topic].append(json.loads(msg.data))
        elif topic == "/imu/fusion_status":
            trace[topic].append((received, json.loads(msg.data)))
        elif isinstance(msg, Imu):
            stamp = msg.header.stamp
            trace[topic].append((received, stamp.sec*10**9 + stamp.nanosec, msg.angular_velocity.z))
        elif isinstance(msg, Bool):
            trace[topic].append((received, msg.data))
        elif isinstance(msg, Twist):
            trace[topic].append((received, msg.linear.x, msg.angular.z))
        elif isinstance(msg, Odometry):
            t, pose = msg.header.stamp, msg.pose.pose
            trace[topic].append((received, t.sec*10**9+t.nanosec, *planar_pose(pose.position, pose.orientation)))
        elif topic in ("/tf", "/batch/tf_pristine"):
            trace[topic].extend((received, v.header.frame_id, v.child_frame_id) for v in msg.transforms)
        elif topic == "/gazebo/ky123_pose":
            for item in msg.transforms:
                if item.child_frame_id == "mysella_ky123":
                    t, p, q = item.header.stamp, item.transform.translation, item.transform.rotation
                    yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))
                    trace[topic].append((t.sec*10**9 + t.nanosec, p.x, p.y, yaw))
                    break
        else:
            stamp = msg.header.stamp
            ratio = (sum(math.isfinite(r) and msg.range_min <= r < msg.range_max for r in msg.ranges)
                     / len(msg.ranges)) if msg.ranges else 0.0
            trace[topic].append((received, stamp.sec*10**9 + stamp.nanosec, ratio))
    return trace


def write_csv(path, fields, rows):
    with path.open("w", newline="") as fp:
        writer = csv.DictWriter(fp, fieldnames=fields, extrasaction="ignore", lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def scan_measurements(trace, condition, start, restore):
    # Match by sensor stamp, and derive added delivery delay in the recorder's sim clock.
    raw = {stamp: (received, ratio) for received, stamp, ratio in trace["/batch/raw_scan"]}
    rows = []
    for received, stamp, ratio in trace["/scan"]:
        if stamp not in raw:
            continue
        raw_time, raw_ratio = raw[stamp]
        rows.append({
            "stamp_ns": stamp, "received_ns": received,
            "added_delay_s": (received-raw_time)/1e9,
            "valid_ratio": ratio, "raw_valid_ratio": raw_ratio,
        })
    during = [r for r in rows if start + 100_000_000 <= r["stamp_ns"] < restore - 100_000_000
              and r["received_ns"] < restore]
    recovered = [r for r in rows if r["stamp_ns"] >= restore + 300_000_000]
    raw_during = sum(start + 100_000_000 <= t < restore for t, _, _ in trace["/batch/raw_scan"])
    forwarded = sum(start + 100_000_000 <= t < restore for t, _, _ in trace["/scan"])
    if not raw_during or not recovered:
        raise SystemExit("Scan mentah atau pemulihan tidak terverifikasi.")
    if condition == "dropout":
        if forwarded:
            raise SystemExit(f"Celah scan tidak terverifikasi: forwarded={forwarded}")
        return {"raw_during_dropout": raw_during, "forwarded_during_dropout": forwarded}, rows
    if len(during) < 3:
        raise SystemExit("Tidak cukup pasangan scan selama injeksi.")
    delays = [r["added_delay_s"] for r in during]
    qualities = [r["valid_ratio"] for r in during]
    raw_quality = [r["raw_valid_ratio"] for r in during]
    if condition == "delay-jitter":
        if max(delays) < .40 or max(delays)-min(delays) < .15:
            raise SystemExit(f"Delay/jitter tidak terverifikasi: {delays}")
        if any(abs(r["valid_ratio"]-r["raw_valid_ratio"]) > 1e-8 for r in during):
            raise SystemExit("Injeksi delay mengubah isi scan.")
    elif not any(.35 <= q < .65 for q in qualities) or min(qualities) >= .35 or min(raw_quality) < .65:
        raise SystemExit(f"Dua tingkat kualitas tidak terverifikasi: {qualities}")
    return {
        "raw_during_fault": raw_during, "forwarded_during_fault": forwarded,
        "matched_during_fault": len(during),
        "mean_added_delay_s": statistics.mean(delays), "max_added_delay_s": max(delays),
        "sd_added_delay_s": statistics.pstdev(delays),
        "min_valid_ratio": min(qualities), "min_raw_valid_ratio": min(raw_quality),
        "recovered_valid_ratio": statistics.median(r["valid_ratio"] for r in recovered),
    }, rows


def imu_measurements(trace, fault, start, restore):
    # Omit event-edge races and allow the fusion timeout to settle before evaluating the pair.
    pristine = {stamp: z for _, stamp, z in trace["/batch/imu_1_pristine"]}
    rows = [{"stamp_ns": stamp, "pristine_z_rad_s": pristine[stamp], "input_z_rad_s": z,
             "delta_z_rad_s": z-pristine[stamp]}
            for _, stamp, z in trace["/imu_1/raw"] if stamp in pristine]
    if not rows:
        raise SystemExit("Tidak ada pasangan sampel IMU 1.")
    center = [r for r in rows if start+100_000_000 <= r["stamp_ns"] < restore-100_000_000]
    raw_during = sum(start+100_000_000 <= stamp < restore-100_000_000 for stamp in pristine)
    upstream_recovered = [r for r in rows if restore+300_000_000 <= r["stamp_ns"]]
    if raw_during < 30 or not upstream_recovered or any(abs(r["delta_z_rad_s"]) > 1e-6 for r in upstream_recovered):
        raise SystemExit("IMU mentah atau pemulihan kanal tidak terverifikasi.")
    if fault["kind"] == "imu-loss" and center:
        raise SystemExit("IMU 1 masih diteruskan di interior injeksi putus.")
    if fault["kind"] == "imu-bias" and (len(center) < 30 or
            any(abs(r["delta_z_rad_s"]-fault["bias_rad_s"]) > 1e-6 for r in center)):
        raise SystemExit("Bias gyro tidak terverifikasi.")
    fusion = trace["/imu/fusion_status"]
    settled = [(t, v) for t, v in fusion if start+700_000_000 <= t < restore-100_000_000]
    post = [(t, v) for t, v in fusion if t >= restore+300_000_000]
    if not settled or not post:
        raise SystemExit("Status fusion saat injeksi atau pemulihan belum terekam.")
    expected = "stale" if fault["kind"] == "imu-loss" else "outlier_or_disagreement"
    first_excluded = next((t for t, value in fusion if start <= t < restore
                           and value["accepted"] == [2, 3]), None)
    first_diagnosed = next((t for t, value in fusion if start <= t < restore
                            and value["sensors"]["1"]["status"] == expected
                            and 1 not in value["accepted"]), None)
    retained = sum(v["accepted"] == [2, 3] for _,v in settled)
    fused_count = sum(start+700_000_000 <= t < restore for t, _, _ in trace["/imu/data_fused"])
    recovered = any(v["accepted"] == [1, 2, 3] for _,v in post)
    return {
        "imu_raw_during_fault": raw_during, "imu_forwarded_during_fault": len(center),
        "measured_bias_rad_s": statistics.median(r["delta_z_rad_s"] for r in center) if center else None,
        "imu_1_excluded_latency_s": (first_excluded-start)/1e9 if first_excluded else None,
        "imu_1_diagnosed_latency_s": (first_diagnosed-start)/1e9 if first_diagnosed else None,
        "fusion_pair_samples": retained, "fusion_evaluated_samples": len(settled),
        "fused_messages_during_fault": fused_count, "fusion_all_recovered": recovered,
        "fusion_safe_action_samples": sum(flag for t, flag in trace["/imu/safe_action_required"]
                                          if start+100_000_000 <= t < restore),
    }, rows


def estimator_measurements(trace, kind, start, restore):
    # Exclude relay/recorder ordering races near the event boundaries.
    inside = lambda t: start+150_000_000 <= t < restore-100_000_000
    if kind == "tf-loss":
        frame = ("map", "odom")
        upstream = [t for t,a,b in trace["/batch/tf_pristine"] if (a,b) == frame]
        output = [t for t,a,b in trace["/tf"] if (a,b) == frame]
        local = sum(inside(t) and (a,b) == ("odom", "base_link") for t,a,b in trace["/tf"])
        if not local:
            raise SystemExit("TF odom->base_link juga hilang.")
        rows = [{"received_ns": t, "channel": label}
                for label, ts in (("pristine", upstream), ("public", output)) for t in ts]
    else:
        baseline, public = trace["/batch/odom_pristine"], trace["/odom"]
        upstream, output = [x[0] for x in baseline], [x[0] for x in public]
        rows = [dict(received_ns=t, stamp_ns=stamp, x=x, y=y, yaw_rad=yaw, channel=label)
                for label, readings in (("pristine", baseline), ("public", public))
                for t, stamp, x, y, yaw in readings]
    valid_raw = sum(inside(t) for t in upstream)
    valid_output = sum(inside(t) for t in output)
    if valid_raw < 5 or not any(t > restore+200_000_000 for t in output):
        raise SystemExit("Sumber sebelum injeksi atau aliran setelah pulih tidak terverifikasi.")
    pose_delta = upstream_delta = None
    if kind == "odom-freeze":
        frozen = [r for r in public if inside(r[0])]
        source = [r for r in baseline if inside(r[0])]
        if len(frozen) < 5 or len({r[1] for r in frozen}) <= 1:
            raise SystemExit("Odom freeze perlu stamp berjalan.")
        pose_delta = max(math.dist(x[2:4], frozen[0][2:4]) for x in frozen)
        upstream_delta = max(math.dist(x[2:4], source[0][2:4]) for x in source)
        if pose_delta > 1e-8 or upstream_delta < .02 or len({r[4] for r in frozen}) != 1:
            raise SystemExit("Pose publik tidak beku atau odom asli tidak bergerak.")
    elif valid_output:
        raise SystemExit(f"Topik publik masih berisi {valid_output} pesan selama fault.")
    return {"upstream_during_fault": valid_raw, "public_during_fault": valid_output,
            "frozen_pose_delta_m": pose_delta, "upstream_pose_delta_m": upstream_delta}, rows


def estimator_gate(report, cfg, trace, events, start, restore):
    expected = cfg["kind"].replace("-", "_")
    if cfg["kind"] == "tf-loss":
        expected = "tf_loss"
    relevant = [e for e in events if start <= e["stamp_ns"] < restore and
                (e.get("estimator") or {}).get("reason") == expected]
    critical = next((e for e in relevant if e["estimator"]["level"] == "critical"), None)
    warning = next((e for e in relevant if e["estimator"]["level"] == "warning"), None)
    detect = (critical["stamp_ns"]-start)/1e9 if critical else None
    revoke = next((e["stamp_ns"] for e in relevant if e["permit"] is False), None)
    cmds = [sample for sample in trace["/cmd_vel"] if revoke is not None and sample[0] >= revoke]
    zero = next((t for t,v,w in cmds if abs(v)<1e-8 and abs(w)<1e-8), None)
    false_critical = sum(e["state"] == "critical" for e in events if e["stamp_ns"] < start)
    report.update(warning_latency_s=(warning["stamp_ns"]-start)/1e9 if warning else None,
                  detection_latency_s=detect, detected_ns=critical["stamp_ns"] if critical else None,
                  revoke_ns=revoke, zero_after_revoke_s=(zero-revoke)/1e9 if zero is not None else None,
                  pre_fault_critical_samples=false_critical)
    gate = cfg["gate"]
    checks = {
        "no_pre_fault_critical": not false_critical,
        "correct_critical_in_budget": detect is not None and detect <= gate["max_detect_s"],
    }
    if report["mode"] == "F2":
        checks.update({
            "zero_within_budget": zero is not None and 0 <= report["zero_after_revoke_s"] <= gate["max_zero_after_revoke_s"],
            "no_nonzero_after_revoke": bool(cmds) and not any(abs(v)>1e-8 or abs(w)>1e-8 for _,v,w in cmds),
            "permit_remains_revoked": revoke is not None
                and any(e["stamp_ns"] >= restore for e in events)
                and all(e["permit"] is False for e in events if e["stamp_ns"] >= revoke),
            "actual_stop_within_budget": report["stop_latency_s"] is not None and report["stop_latency_s"] <= gate["max_stop_s"]
                                         and report["stop_distance_m"] <= gate["max_stop_m"],
            "mission_terminated": report["nav_status"] in (5, 6) and report["supervisor_cancel"],
            "no_auto_resume": report["resumed"] is False,
        })
    report["gate_checks"] = checks if report["mode"] != "F0" else None
    report["gate_result"] = ("baseline" if report["mode"] == "F0" else "PASS" if all(checks.values()) else "FAIL")


def stall_measurements(trace, start, restore):
    requested = trace["/cmd_vel"]
    bridge = trace["/batch/bridge_cmd_vel"]
    inside = lambda t: start+100_000_000 <= t < restore-100_000_000
    nonzero = sum(inside(t) and (abs(v)>.015 or abs(w)>.035) for t,v,w in requested)
    blocked = [(t,v,w) for t,v,w in bridge if inside(t)]
    if not nonzero or not blocked or any(abs(v)>1e-8 or abs(w)>1e-8 for _,v,w in blocked):
        raise SystemExit("Command Nav2 nonzero atau pemblokiran bridge tidak terbukti.")
    rows = [{"stamp_ns":t, "linear_m_s":v, "angular_rad_s":w, "channel":channel}
            for channel, values in (("requested",requested),("bridge",bridge)) for t,v,w in values]
    return {"nonzero_commands_during_stall":nonzero, "zero_bridge_commands_during_stall":len(blocked)}, rows


def navigation_gate(report, cfg, trace, events, motion, started, batch, variant):
    import re

    results = trace["/batch/nav_fault_result"]
    if len(results) != 1:
        raise SystemExit(f"Hasil action Nav2 yang terekam berjumlah {len(results)}.")
    result = results[0]
    stamp, error = result["stamp_ns"], result["error_code"]
    if report["mode"] != "F0" and not any(stamp-300_000_000 <= e["stamp_ns"] < stamp
            for e in trace["/batch/scan_supervisor"]):
        raise SystemExit("Rekaman supervisor dimulai setelah hasil action; latency belum bisa dinilai.")
    stall = cfg["kind"] == "no-progress"
    origin = report["injected_ns"] if stall else started
    deadline = cfg["gate"]
    abort_s = (stamp-origin)/1e9
    relevant = [e for e in events if e.get("navigation_error") == error and e["stamp_ns"] >= stamp]
    detected = next((e["stamp_ns"] for e in relevant if e["state"] == "critical"), None)
    revoke = next((e["stamp_ns"] for e in relevant if e["permit"] is False), None)
    commands = [(t,v,w) for t,v,w in trace["/cmd_vel"] if revoke is not None and t >= revoke]
    zero = next((t for t,v,w in commands if abs(v)<1e-8 and abs(w)<1e-8), None)
    post_end = max(stamp+500_000_000, report["restored_ns"] or 0)
    moved = any(r["stamp_ns"] >= post_end and
                (r["speed_m_s"] >= .015 or r["yaw_rate_rad_s"] >= .035) for r in motion)
    log = "planner_server.log" if cfg["kind"] == "planner-error" else "controller_server.log"
    reason = {
        "planner-error": r"Action called with planner name missing_planner_for_trial, which does not exist",
        "controller-error": r"FollowPath called with controller name missing_controller_for_trial, which does not exist",
        "no-progress": r"Aborting handle\. error_code:105(?!\d)",
    }[cfg["kind"]]
    rejections = len(re.findall(reason, (batch / variant / log).read_text()))
    expected_code = 105 if stall else 1
    report.update(
        nav_error_code=error, nav_error_msg=result["error_msg"], nav_abort_latency_s=abort_s,
        server_rejections=rejections,
        monitor_latency_s=(detected-stamp)/1e9 if detected is not None else None,
        detection_latency_s=(detected-origin)/1e9 if detected is not None else None,
        detected_ns=detected, revoke_ns=revoke,
        zero_after_revoke_s=(zero-revoke)/1e9 if zero is not None else None,
        resumed=moved,
    )
    checks = {
        "native_expected_error": result["nav_status"] == 6 and error == expected_code and rejections > 0,
        "bounded_abort": 0 <= abort_s <= deadline["max_abort_s"] and 1 <= rejections <= 2,
        "no_motion_after_abort_and_restore": not moved,
    }
    if stall:
        checks["actual_stop_within_budget"] = (
            report["stop_latency_s"] is not None and report["stop_latency_s"] <= deadline["max_stop_s"]
            and report["stop_distance_m"] <= deadline["max_stop_m"])
    else:
        checks["actual_stationary"] = sum(r["distance_m"] for r in motion) <= .02
    if report["mode"] != "F0":
        checks.update(
            classified_after_native_result=report["monitor_latency_s"] is not None
                and 0 <= report["monitor_latency_s"] <= deadline["max_monitor_s"],
            no_critical_before_native_result=not any(e["state"] == "critical" for e in events if e["stamp_ns"] < stamp),
            no_sensor_false_classification=not any(e["state"] == "critical" and e.get("navigation_error") != error for e in events if e["stamp_ns"] >= stamp),
        )
    if report["mode"] == "F2":
        checks.update(
            zero_within_budget=zero is not None and 0 <= report["zero_after_revoke_s"] <= deadline["max_zero_after_revoke_s"],
            no_nonzero_after_revoke=bool(commands) and not any(abs(v)>1e-8 or abs(w)>1e-8 for _,v,w in commands),
            permit_stays_revoked=revoke is not None and any(e["stamp_ns"] >= post_end for e in events)
                and all(e["permit"] is False for e in events if e["stamp_ns"] >= revoke),
        )
    report["gate_checks"] = checks
    report["gate_result"] = "PASS" if all(checks.values()) else "FAIL"


def watchdog_measurements(trace, kind, start, restore):
    middle = lambda t: start+100_000_000 <= t < restore-100_000_000
    raw = trace["/batch/controller_cmd"]
    issued = trace["/batch/stamped_cmd"]
    outgoing = trace["/cmd_vel"]
    raw_mid = [item for item in raw if middle(item[0])]
    issued_mid = [item for item in issued if middle(item[0])]
    if kind == "node-hang":
        if raw_mid or issued_mid or not any(t > restore for t,_,_ in raw):
            raise SystemExit("Controller tidak menunjukkan hilang keluaran dan pulih.")
    else:
        canceled_early = any(e["nav_status"] == 5 and e["stamp_ns"] < restore
                             for e in trace["/batch/nav_fault_result"])
        fresh_after = any(t > restore and stamp > restore for t,stamp,_,_ in issued)
        stopped_repeating = not any(t > restore+100_000_000 and stamp <= start
                                    for t,stamp,_,_ in issued)
        if (len(issued_mid) < 12 or len({i[1] for i in issued_mid}) != 1
                or issued_mid[0][1] > start or not any(abs(i[2])>.05 for i in issued_mid)
                or sum(t < start+570_000_000 for t,_,_ in raw_mid) < 3
                or not stopped_repeating or not (fresh_after or canceled_early)):
            raise SystemExit("Command stale tidak terbukti: stream ulang atau kontrol asli kurang.")
    rows = [{"received_ns":t,"source_stamp_ns":stamp,"linear_m_s":v,"angular_rad_s":w,"channel":"stamped"}
            for t,stamp,v,w in issued]
    rows += [{"received_ns":t,"source_stamp_ns":None,"linear_m_s":v,"angular_rad_s":w,"channel":channel}
             for channel, items in (("controller",raw),("gazebo",outgoing)) for t,v,w in items]
    rows.sort(key=lambda item: item["received_ns"])
    return {
        "controller_commands_in_fault":len(raw_mid), "stamped_commands_in_fault":len(issued_mid),
        "distinct_source_stamps_in_fault":len({item[1] for item in issued_mid}),
        "nonzero_gazebo_commands_in_fault":sum(middle(t) and (abs(v)>1e-8 or abs(w)>1e-8)
                                              for t,v,w in outgoing),
    }, rows


def watchdog_gate(report, cfg, trace, started):
    start, restore = report["injected_ns"], report["restored_ns"]
    mode, expected = report["mode"], ("controller_task_stale" if cfg["kind"]=="node-hang" else "command_stale")
    events = trace["/batch/command_guard"]
    outcome = next(iter(trace["/batch/nav_fault_result"]), None)
    if outcome is None:
        raise SystemExit("Hasil action Nav2 tidak terekam.")
    first = next((e for e in events if start <= e["stamp_ns"] < restore and
                  e["state"] == "critical" and e["reason"] == expected), None)
    detect = (first["stamp_ns"]-start)/1e9 if first else None
    revoke = first["stamp_ns"] if first and first["permit"] is False else None
    outgoing = trace["/cmd_vel"]
    zero = next((t for t,v,w in outgoing if t >= start and abs(v)<1e-8 and abs(w)<1e-8), None)
    zero_s = (zero-start)/1e9 if zero is not None else None
    after_revoke = [item for item in outgoing if revoke is not None and item[0] >= revoke]
    report.update(reason=first["reason"] if first else None, detection_latency_s=detect,
                  revoke_ns=revoke, first_zero_command_ns=zero, first_zero_latency_s=zero_s,
                  terminal_from_restore_s=(outcome["stamp_ns"]-restore)/1e9,
                  nav_error_code=outcome["error_code"], nav_error_msg=outcome["error_msg"])
    limit=cfg["gate"]
    checks={
        "no_pre_fault_critical": not any(e["state"]=="critical" for e in events if started <= e["stamp_ns"] < start),
        "correct_diagnosis_in_budget": detect is not None and detect <= limit["detect_s"],
    }
    if mode=="F1":
        checks["passive_monitor"] = bool(events) and all(e["permit"] is None for e in events)
    if mode=="F2":
        checks.update(
            deadman_zero_in_budget=zero_s is not None and zero_s <= limit["first_zero_s"],
            no_nonzero_after_deadman=zero is not None and not any(
                zero <= t < restore and (abs(v)>1e-8 or abs(w)>1e-8) for t,v,w in outgoing),
            no_nonzero_after_revoke=bool(after_revoke) and not any(abs(v)>1e-8 or abs(w)>1e-8 for _,v,w in after_revoke),
            actual_stop_in_budget=report["stop_latency_s"] is not None and report["stop_latency_s"] <= limit["stop_s"]
                                  and report["stop_distance_m"] <= limit["distance_m"],
            canceled_without_resume=report["supervisor_cancel"] and outcome["nav_status"] == 5
                                    and report["terminal_from_restore_s"] <= limit["terminal_after_restore_s"]
                                    and report["resumed"] is False,
            permit_stays_revoked=revoke is not None and any(e["stamp_ns"] > restore for e in events)
                and all(e["permit"] is False for e in events if e["stamp_ns"] >= revoke),
        )
    report["gate_checks"] = checks if mode!="F0" else None
    report["gate_result"] = "baseline" if mode=="F0" else "PASS" if all(checks.values()) else "FAIL"


def trial(batch, folder):
    config = json.loads((batch / "profile.json").read_text())
    case = config["m5_comparison"]
    navigation_fault = config.get("navigation_fault")
    watchdog_fault = config.get("watchdog_fault")
    variant = "ekf-rf2o-imu3-wheel-off" if config.get("imu_fault") or config.get("estimator_fault") or navigation_fault or watchdog_fault else VARIANT
    status = json.loads((batch / variant / "status.json").read_text())
    if not status.get("bag_complete") or not status.get("goal_stamp_ns") or status["phase"] == "failed":
        raise SystemExit(f"Run tidak valid: {status.get('error', status.get('missing_bag_topics'))}")
    import yaml
    metadata = yaml.safe_load((Path(status["bag"]) / "metadata.yaml").read_text())
    topics = {item["topic_metadata"]["name"] for item in
              metadata["rosbag2_bagfile_information"]["topics_with_message_count"] if item["message_count"]}
    required = {"/plan", "/tf", "/tf_static", "/nav2/baseline_map", "/pose", "/wheel_states",
                "/odom", "/odom_rf2o", "/imu/data_fused", "/imu/fusion_status",
                *(f"/imu_{i}/raw" for i in range(1, 5))}
    imu_fault = config.get("imu_fault")
    estimator_fault = config.get("estimator_fault")
    if estimator_fault:
        required |= {"/batch/inject_estimator_fault", "/batch/tf_pristine" if estimator_fault["kind"] == "tf-loss" else "/batch/odom_pristine"}
    if imu_fault:
        required |= {"/batch/inject_imu_fault", "/batch/imu_1_pristine", "/imu/safe_action_required"}
    if navigation_fault:
        required.add("/batch/nav_fault_result")
        if navigation_fault["kind"] != "no-progress":
            required.discard("/pose")
        if navigation_fault["kind"] == "planner-error":
            required.discard("/plan")
        if navigation_fault["kind"] == "no-progress":
            required |= {"/batch/inject_motion_stall", "/batch/bridge_cmd_vel"}
    if watchdog_fault:
        required |= {"/batch/inject_command_fault", "/batch/controller_cmd", "/batch/stamped_cmd",
                     "/batch/nav_fault_result", "/batch/drive_trial_active"}
        if case["mode"] != "F0":
            required.add("/batch/command_guard")
    if missing := required - topics:
        raise SystemExit("Topik replay kosong: " + ", ".join(sorted(missing)))
    trace = read_trace(status["bag"])
    started = status["goal_stamp_ns"]
    start, restore = status.get("injected_ns"), status.get("restored_ns")
    events = [e for e in trace["/batch/scan_supervisor"] if e["stamp_ns"] >= started]
    poses = trace["/gazebo/ky123_pose"]
    motion = []
    for a, b in zip(poses, poses[1:]):
        dt = (b[0]-a[0])/1e9
        if b[0] >= started and dt > 0:
            d = math.dist(a[1:3], b[1:3])
            dyaw = abs(math.remainder(b[3]-a[3], math.tau))
            motion.append({"stamp_ns": b[0], "distance_m": d, "speed_m_s": d/dt, "yaw_rate_rad_s": dyaw/dt})
    if not motion:
        raise SystemExit("Pose aktual tidak tersedia.")
    if watchdog_fault:
        events = [e for e in trace["/batch/command_guard"] if e["stamp_ns"] >= started]
    injection_topic = ("/batch/inject_command_fault" if watchdog_fault else
                       "/batch/inject_motion_stall" if navigation_fault else
                       "/batch/inject_estimator_fault" if estimator_fault else
                       "/batch/inject_imu_fault" if imu_fault else "/batch/inject_scan_dropout")
    injection = [flag for _, flag in trace[injection_topic]]
    scheduled = case["condition"] not in ("nominal", "planner-error", "controller-error")
    if scheduled and not (start and restore and injection == [False, True, False]):
        raise SystemExit(f"Siklus injeksi belum lengkap: {injection}")
    if case["condition"] == "nominal" and injection != [False]:
        raise SystemExit(f"Injeksi tak terduga pada nominal: {injection}")
    span = (motion[-1]["stamp_ns"] - started)/1e9
    if span < case["observe_goal_s"] - 0.2:
        raise SystemExit(f"Jendela observasi kurang: {span:.2f} s")

    still_ns = None
    warn_ns = next((e["stamp_ns"] for e in events if start and start <= e["stamp_ns"] <= restore
                    and e["state"] == "warning"), None)
    critical_ns = next((e["stamp_ns"] for e in events if start and e["stamp_ns"] >= start
                        and e["state"] == "critical"), None)
    revoked_ns = next((e["stamp_ns"] for e in events if start and e["stamp_ns"] >= start
                       and e["state"] == "critical" and e["permit"] is False), None)
    zero_ns = next((t for t, v, w in trace["/cmd_vel"] if start and t >= start
                    and abs(v) < 1e-8 and abs(w) < 1e-8), None)
    stop_m = detect_s = stop_s = None
    scan_metrics, scan_rows = {}, []
    resumed = None
    speed_before = None
    if start:
        if watchdog_fault:
            scan_metrics, scan_rows = watchdog_measurements(trace, watchdog_fault["kind"], start, restore)
        elif navigation_fault:
            scan_metrics, scan_rows = stall_measurements(trace, start, restore)
        elif estimator_fault:
            scan_metrics, scan_rows = estimator_measurements(trace, estimator_fault["kind"], start, restore)
        elif imu_fault:
            scan_metrics, scan_rows = imu_measurements(trace, imu_fault, start, restore)
        else:
            scan_metrics, scan_rows = scan_measurements(trace, case["condition"], start, restore)
        still_from = None
        for sample in motion:
            t = sample["stamp_ns"]
            if t < start or sample["speed_m_s"] >= 0.015 or sample["yaw_rate_rad_s"] >= 0.035:
                still_from = None
            elif still_from is None:
                still_from = t
            elif t - still_from >= 500_000_000:
                still_ns = still_from
                break
        speed_before = max((m["speed_m_s"] for m in motion if start-350_000_000 <= m["stamp_ns"] <= start),
                           default=0.0)
        if speed_before < 0.05:
            raise SystemExit(f"Kursi belum bergerak saat injeksi: {speed_before:.3f} m/s")
        if status["phase"] == "succeeded" and still_ns and still_ns >= restore:
            still_ns = None
        if still_ns:
            stop_s = (still_ns-start)/1e9
            stop_m = sum(m["distance_m"] for m in motion if start <= m["stamp_ns"] <= still_ns)
        if critical_ns:
            detect_s = (critical_ns-start)/1e9
        # Motion after a verified stop and after the scan is restored.
        resumed = (any(m["stamp_ns"] > max(restore, still_ns + 500_000_000) and
                       (m["speed_m_s"] >= 0.015 or m["yaw_rate_rad_s"] >= 0.035) for m in motion)
                   if still_ns and still_ns < restore else None)

    report = {
        "case": config["scenario"], "mode": case["mode"], "condition": case["condition"],
        "status": status["phase"], "nav_status": status.get("nav_status"), "observation_s": span,
        "warning_samples": sum(e["state"] == "warning" for e in events) if case["mode"] != "F0" else None,
        "critical_samples": sum(e["state"] == "critical" for e in events) if case["mode"] != "F0" else None,
        **scan_metrics,
        "fault_duration_s": (restore-start)/1e9 if start else None, "speed_before_m_s": speed_before,
        "warning_latency_s": (warn_ns-start)/1e9 if warn_ns else None,
        "detection_latency_s": detect_s, "stop_latency_s": stop_s, "stop_distance_m": stop_m,
        "goal_error_m": status.get("actual_goal_error_m"), "goal_yaw_error_deg": status.get("actual_goal_yaw_error_deg"),
        "rmse_xy_m": status.get("rmse_xy_m"), "rmse_yaw_deg": status.get("rmse_yaw_deg"),
        "resumed": resumed, "supervisor_cancel": "cancel_requested_ns" in status,
        "injected_ns": start, "restored_ns": restore, "detected_ns": critical_ns, "revoke_ns": revoked_ns,
        "first_zero_command_ns": zero_ns, "still_ns": still_ns, "bag_complete": True, "bag": status["bag"],
    }
    if estimator_fault:
        estimator_gate(report, estimator_fault, trace, events, start, restore)
    if navigation_fault:
        navigation_gate(report, navigation_fault, trace, events, motion, started, batch, variant)
    if watchdog_fault:
        report["motion_during_fault_m"] = sum(r["distance_m"] for r in motion if start <= r["stamp_ns"] < restore)
        report["moving_after_restore"] = any(r["stamp_ns"] >= restore + 100_000_000 and
            (r["speed_m_s"] >= .015 or r["yaw_rate_rad_s"] >= .035) for r in motion)
        watchdog_gate(report, watchdog_fault, trace, started)
    save_json(folder / "metrics.json", report)
    write_csv(folder / "motion.csv", list(motion[0]), motion)
    if scan_rows:
        write_csv(folder / ("commands.csv" if navigation_fault or watchdog_fault else "estimator.csv" if estimator_fault else "imu.csv" if imu_fault else "scan.csv"), list(scan_rows[0]), scan_rows)
    if imu_fault:
        fusion_rows = [{"received_ns": t, "accepted": " ".join(map(str, value["accepted"])),
                        "imu_1_status": value["sensors"]["1"]["status"],
                        "safe_action": value["safe_action_required"]}
                       for t, value in trace["/imu/fusion_status"]]
        write_csv(folder / "fusion.csv", list(fusion_rows[0]), fusion_rows)
    if events:
        write_csv(folder / "supervisor.csv", list(events[0]), events)


def summary(suite, conditions):
    reports = []
    missing = []
    for mode in MODES:
        for condition in conditions:
            case = mode + "-" + condition
            path = suite / case / "metrics.json"
            if path.is_file():
                reports.append(json.loads(path.read_text()))
            else:
                missing.append(case)
    save_json(suite / "summary.json", {"runs": reports, "missing": missing})
    if reports:
        fields = list(dict.fromkeys(key for report in reports for key in report))
        write_csv(suite / "summary.csv", fields, reports)
    print(f"{len(reports)}/{len(MODES)*len(conditions)} trial valid · {suite / 'summary.csv'}")
    if missing:
        print("Belum valid: " + ", ".join(missing))
        raise SystemExit(1)


if __name__ == "__main__":
    command, *args = sys.argv[1:]
    if command == "profile":
        profile(Path(args[0]), args[1])
    elif command == "trial":
        trial(*map(Path, args))
    elif command == "summary":
        summary(Path(args[0]), args[1:] or CONDITIONS)
    else:
        raise SystemExit(f"Perintah tidak dikenal: {command}")
