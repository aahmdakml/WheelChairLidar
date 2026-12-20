"""Gate R-CL missions using recorded Gazebo poses and actual Nav2 action events."""
import ast
import csv
import json
import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

from geometry_msgs.msg import Twist
from rclpy.serialization import deserialize_message
from ros_gz_interfaces.msg import Contacts
from rosbag2_py import ConverterOptions, SequentialReader, StorageFilter, StorageOptions
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
import yaml

VARIANT = "ekf-rf2o-imu3-wheel-off"


def read_json(path):
    return json.loads(path.read_text())


def read_bag(bag):
    types = {"/gazebo/ky123_pose": TFMessage, "/batch/route_events": String, "/cmd_vel": Twist,
             "/batch/scan_supervisor": String, "/batch/physical_contacts": Contacts,
             "/batch/contact_summary": String}
    reader = SequentialReader()
    reader.open(StorageOptions(uri=str(bag)),ConverterOptions("",""))
    reader.set_filter(StorageFilter(topics=list(types)))
    poses, route, supervisor, commands = [], [], [], []
    contact_pairs = {}
    while reader.has_next():
        topic, data, stamp, *_ = reader.read_next_ext()
        if topic not in types:
            continue
        msg = deserialize_message(data,types[topic])
        if topic == "/gazebo/ky123_pose":
            model = next((t for t in msg.transforms if t.child_frame_id == "mysella_ky123"),None)
            if model is not None:
                p,q,t = model.transform.translation,model.transform.rotation,model.header.stamp
                yaw = math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
                if not poses or t.sec*10**9+t.nanosec > poses[-1][0]:
                    poses.append((t.sec*10**9+t.nanosec,p.x,p.y,yaw))
        elif topic == "/batch/route_events":
            route.append(json.loads(msg.data))
        elif topic == "/batch/scan_supervisor":
            supervisor.append(json.loads(msg.data))
        elif topic == "/cmd_vel":
            commands.append((stamp,msg.linear.x,msg.angular.z))
        elif topic == "/batch/contact_summary":
            for pair in json.loads(msg.data)["pairs"]:
                key = tuple(pair["names"])
                contact_pairs[key] = max(contact_pairs.get(key,0),pair["count"])
        elif topic == "/batch/physical_contacts":
            for contact in msg.contacts:
                pair = tuple(sorted((contact.collision1.name,contact.collision2.name)))
                contact_pairs[pair] = contact_pairs.get(pair,0)+1
    return poses,route,supervisor,commands,contact_pairs


def load_rectangles(world):
    rects = []
    for model in ET.parse(world).findall("world/model"):
        name = model.get("name")
        if name != "tower2_walls_and_columns" and not name.startswith("A10_"):
            continue
        mx,my,_,mr,mp,myaw = map(float,(model.findtext("pose") or "0 0 0 0 0 0").split())
        assert mr == mp == myaw == 0
        for link in model.findall("link"):
            assert link.find("pose") is None
            for collision in link.findall("collision"):
                x,y,_,r,p,yaw = map(float,(collision.findtext("pose") or "0 0 0 0 0 0").split())
                assert r == p == 0
                w,d,_ = map(float,collision.findtext("geometry/box/size").split())
                rects.append((name, x+mx,y+my,w/2,d/2,math.cos(yaw),math.sin(yaw)))
    return rects


def swept_clearance(poses, rectangles, footprint):
    # Exact overlap test for two planar oriented boxes. Positive separating-axis distances
    # are conservative lower bounds on Euclidean clearance.
    cx, half_length, half_width = footprint
    closest_wall, closest_obstacle = math.inf, math.inf
    for _, x, y, yaw in poses:
        c,s = math.cos(yaw),math.sin(yaw)
        bx,by = x+cx*c,y+cx*s
        for name,wx,wy,hl,hw,wc,ws in rectangles:
            dx,dy = wx-bx,wy-by
            rel_cos = abs(c*wc+s*ws)
            rel_sin = abs(s*wc-c*ws)
            bounds = (
                abs(dx*c+dy*s)-half_length-hl*rel_cos-hw*rel_sin,
                abs(-dx*s+dy*c)-half_width-hl*rel_sin-hw*rel_cos,
                abs(dx*wc+dy*ws)-hl-half_length*rel_cos-half_width*rel_sin,
                abs(-dx*ws+dy*wc)-hw-half_length*rel_sin-half_width*rel_cos,
            )
            gap = max(bounds)
            if name.startswith("A10_"):
                closest_obstacle = min(closest_obstacle,gap)
            else:
                closest_wall = min(closest_wall,gap)
    return closest_wall, closest_obstacle


def crossings_at(poses, coordinate, axis=1):
    other = 3-axis
    crossings = []
    for a,b in zip(poses,poses[1:]):
        if not (a[axis]<coordinate<=b[axis] or b[axis]<coordinate<=a[axis]):
            continue
        ratio = (coordinate-a[axis])/(b[axis]-a[axis])
        crossings.append((b[axis]>a[axis],a[other]+ratio*(b[other]-a[other]),
                          int(a[0]+ratio*(b[0]-a[0]))))
    return crossings


def evaluate(folder,batch):
    cfg=read_json(batch/"profile.json")
    gate=cfg["route_trial"]["gate"]
    run=batch/VARIANT
    status=read_json(run/"status.json")
    if not status.get("bag_complete"):
        raise SystemExit(f"Bag belum sah: {status.get('missing_bag_topics')}")
    bag=Path(status["bag"])
    meta=yaml.safe_load((bag/"metadata.yaml").read_text())["rosbag2_bagfile_information"]
    topics={t["topic_metadata"]["name"]:t["message_count"] for t in meta["topics_with_message_count"]}
    required=("/batch/route_events","/batch/goal","/gazebo/ky123_pose","/scan","/nav2/baseline_map","/tf_static",
              "/tf","/batch/actual_path","/batch/localized_path","/plan","/imu/data_fused","/cmd_vel")
    if not all(topics.get(topic,0) for topic in required):
        raise SystemExit(f"Topik kosong: {[topic for topic in required if not topics.get(topic,0)]}")
    poses,events,supervisor,commands,contact_pairs=read_bag(bag)
    start=status["goal_stamp_ns"]
    terminal=[event for event in events if event["event"]=="terminal"]
    end=terminal[-1]["stamp_ns"] if terminal and terminal[-1]["name"]=="W8" else poses[-1][0]
    mission=[p for p in poses if p[0]>=start]
    rects=load_rectangles(batch/"world.sdf")
    assert len(rects)==101+len(cfg["obstacles"])
    costmap=yaml.safe_load((batch/"nav.yaml").read_text())["local_costmap"]["local_costmap"]["ros__parameters"]
    points=ast.literal_eval(costmap["footprint"])
    xmin,xmax=min(p[0] for p in points),max(p[0] for p in points)
    pad=costmap["footprint_padding"]
    footprint=((xmin+xmax)/2+cfg["control_axle_x_m"],(xmax-xmin)/2+pad,max(abs(p[1]) for p in points)+pad)
    wall,obstacle=swept_clearance(mission,rects,footprint)
    gt=[{"stamp_ns":b[0],"v_m_s":math.dist(a[1:3],b[1:3])/dt,
         "w_rad_s":abs(math.remainder(b[3]-a[3],math.tau))/dt,"gap_s":dt}
        for a,b in zip(mission,mission[1:]) if (dt:=(b[0]-a[0])/1e9)>0]
    route_duration=(end-start)/1e9
    last=mission[-1]
    target=cfg["route_trial"]["segments"][-1]["world"]
    endpoint_xy=math.dist(last[1:3],target[:2])
    endpoint_yaw=abs(math.remainder(last[3]-target[2],math.tau))
    finish=[sample for sample in gt if sample["stamp_ns"]>=last[0]-int(gate["idle_hold_s"]*1e9)]
    crossings=[{"direction":"east" if positive else "west","world_y":y,"stamp_ns":t}
               for positive,y,t in crossings_at(mission,7.75)]
    obstacle_passages={}
    for name,x,y,_,_,_ in cfg["obstacles"]:
        if name=="A10_lobby":
            observed=crossings_at(mission,y,axis=2)
            obstacle_passages[name]=[{"direction":"south","world_x":cross_track,"stamp_ns":t}
                                     for positive,cross_track,t in observed if not positive and cross_track<7.75]
        else:
            obstacle_passages[name]=[{"direction":"east" if positive else "west","world_y":cross_track,"stamp_ns":t}
                                     for positive,cross_track,t in crossings_at(mission,x)]
    expected=cfg["route_trial"]["segments"]
    checkpoints=[]
    for event in terminal:
        if event["name"] not in {p["name"] for p in expected}:
            continue
        sample=min(mission,key=lambda p:abs(p[0]-event["stamp_ns"]))
        point=next(p["world"] for p in expected if p["name"]==event["name"])
        checkpoints.append({**event,"actual_xy_error_m":math.dist(sample[1:3],point[:2])})
    accepted=[event for event in events if event["event"]=="accepted"]
    floor=[pair for pair in contact_pairs if any("tower2_floor" in name for name in pair)]
    external=[pair for pair in contact_pairs if any("tower2_walls_and_columns" in n or "A10_" in n for n in pair)]
    unidentified=[pair for pair in contact_pairs if any(not name for name in pair)]
    physical_ok=not external and not unidentified and (bool(floor) if cfg.get("contact_monitor") else True)
    contact_free=wall>0 and obstacle>0 and physical_ok
    checks={
        "nav2_success":status.get("phase")=="succeeded" and status.get("nav_status")==4,
        "waypoints_completed":[r["name"] for r in checkpoints if r["nav_status"]==4]==[p["name"] for p in expected]
            and all(r["actual_xy_error_m"]<=.30 for r in checkpoints),
        "unique_nav_goals":len({r["goal_id"] for r in accepted})==len(expected),
        "door_both_directions_in_opening":[r["direction"] for r in crossings]==["west","east"]
            and all(8.075<r["world_y"]<9.425 for r in crossings),
        "actual_endpoint":endpoint_xy<=gate["xy_m"] and endpoint_yaw<=gate["yaw_rad"],
        "stopped_at_endpoint":len(finish)>=5 and all(p["v_m_s"]<gate["idle_v_m_s"] and
                                                     p["w_rad_s"]<gate["idle_w_rad_s"] for p in finish),
        "pose_coverage":bool(gt) and max(p["gap_s"] for p in gt)<=gate["max_pose_gap_s"],
        "no_obstacle_clearance_violation":min(wall,obstacle)>=gate["wall_clearance_m"],
        "contact_free":contact_free,
        "no_supervisor_critical":not any(s["state"]=="critical" for s in supervisor if start<=s["stamp_ns"]<=end),
        "within_timeout":route_duration<=gate["nav_timeout_s"] and status["phase"]!="timeout",
    }
    if cfg["obstacles"]:
        checks["all_obstacle_segments_traversed"] = all(
            {row["direction"] for row in passes} >= ({"south"} if key=="A10_lobby" else {"west","east"})
            for key,passes in obstacle_passages.items())
    report={"condition":cfg["scenario"],"seed":cfg["seed"],"bag":str(bag),"batch":str(batch),
            "gate_result":"PASS" if all(checks.values()) else "FAIL","gate_checks":checks,
            "contact_free":contact_free,"external_contact_pairs":len(external),
            "floor_contact_pairs":len(floor),"physical_monitor_enabled":bool(cfg.get("contact_monitor")),
            "sim_elapsed_s":route_duration,"distance_m":sum(math.dist(a[1:3],b[1:3]) for a,b in zip(mission,mission[1:])),
            "min_clearance_m":min(wall,obstacle),"wall_clearance_m":wall,
            "a10_clearance_m":obstacle if math.isfinite(obstacle) else None,
            "endpoint_xy_m":endpoint_xy,"endpoint_yaw_rad":endpoint_yaw,
            "rmse_xy_m":status.get("rmse_xy_m"),"rmse_yaw_deg":status.get("rmse_yaw_deg"),
            "rtf_mean":status.get("rtf_mean"),"segments_done":sum(e["nav_status"]==4 for e in terminal),
            "door_crossings":crossings,"obstacle_passages":obstacle_passages,
            "nav_status":status.get("nav_status"),"phase":status["phase"],
            "max_pose_gap_s":max((r["gap_s"] for r in gt),default=None),
            "max_command_v_m_s":max((abs(v) for _,v,_ in commands),default=None)}
    (folder/"metrics.json").write_text(json.dumps(report,indent=2,allow_nan=False)+"\n")
    (folder/"route-events.json").write_text(json.dumps(events,indent=2)+"\n")
    (folder/"checkpoints.json").write_text(json.dumps(checkpoints,indent=2)+"\n")
    (folder/"contacts.json").write_text(json.dumps([{"entities":pair,"samples":count} for pair,count in contact_pairs.items()],indent=2)+"\n")
    with (folder/"ground-truth.csv").open("w",newline="") as file:
        writer=csv.writer(file)
        writer.writerow(("stamp_ns","world_x_m","world_y_m","world_yaw_rad"))
        writer.writerows(mission)
    print(report["gate_result"], {key:value for key,value in checks.items() if not value})


if __name__=="__main__":
    evaluate(*map(Path,sys.argv[1:]))
