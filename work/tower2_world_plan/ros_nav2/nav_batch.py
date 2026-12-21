#!/usr/bin/env python3
"""Run an isolated Nav2 stack per variant and aggregate results for the sensor panel."""
import argparse
import ast
import copy
import csv
import json
import math
import os
import signal
import subprocess
import sys
import fcntl
import time
import xml.etree.ElementTree as ET
from collections import deque
from datetime import datetime, timezone
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
WORLD_PLAN = HERE.parent
ROOT = HERE.parents[2]
OUTPUT = ROOT / "outputs/tower2_world_v2"
BASELINE = OUTPUT / "maps/20261216_141104_241199_encoder_on"
VARIANTS = {
    "wheel-baseline": ("wheel", 0, True, False),
    "rf2o-baseline": ("rf2o", 0, False, True),
    **{f"{f}-rf2o-imu{n}-wheel-on": (f, n, True, True)
       for f in ("ekf", "ukf") for n in range(1, 5)},
    "ekf-rf2o-imu1-wheel-off": ("ekf", 1, False, True),
    **{f"{f}-rf2o-imu3-wheel-off": (f, 3, False, True) for f in ("ekf", "ukf")},
    **{f"{f}-imu3-wheel-on": (f, 3, True, False) for f in ("ekf", "ukf")},
}
PENDING = {"kiss-icp": "Perlu validasi scan planar A1M8",
           "eskf": "Perlu implementasi dan validasi filter",
           "slam-toolbox-odom": "Perlu profil odometri lokal terpisah",
           "cartographer": "Perlu integrasi localization terpisah"}


def write_json(path, data):
    temporary = path.with_suffix(".tmp")
    temporary.write_text(json.dumps(data, indent=2, allow_nan=False) + "\n")
    temporary.replace(path)


def yaml_write(path, data):
    path.write_text(yaml.safe_dump(data))
    return path


def stop(processes, grace=10):
    live = [process for process in processes if process.poll() is None]
    for sig, delay in ((signal.SIGINT, grace), (signal.SIGTERM, 3), (signal.SIGKILL, 1)):
        for proc in live:
            try:
                os.killpg(proc.pid, sig)
            except ProcessLookupError:
                pass
        end = time.monotonic() + delay
        while live and time.monotonic() < end:
            live = [p for p in live if p.poll() is None]
            if live:
                time.sleep(0.15)
        if not live:
            break


def pose_in_map(pose, origin):
    x, y, yaw = pose
    origin_x, origin_y, origin_yaw = origin
    c, s = math.cos(origin_yaw), math.sin(origin_yaw)
    dx, dy = x - origin_x, y - origin_y
    return [c * dx + s * dy, -s * dx + c * dy, math.remainder(yaw - origin_yaw, math.tau)]


def prepare(directory, show_self_returns, profile=None):
    profile = profile or {}
    baseline = Path(profile.get("map_base", BASELINE)).resolve()
    environment = dict(os.environ, TOWER2_WORLD_VERSION="v2", PYTHONDONTWRITEBYTECODE="1")
    with (OUTPUT / ".nav-batch-build.lock").open("a") as build_lock:
        fcntl.flock(build_lock, fcntl.LOCK_EX)
        subprocess.run([sys.executable, str(WORLD_PLAN / "build_combined.py")], env=environment, check=True)
        tree = ET.parse(OUTPUT / "world_with_ky123.sdf")
    chair = tree.find(".//model[@name='mysella_ky123']")
    if not show_self_returns:
        # The GPU LiDAR sees the environment while Gazebo cameras still see the chair.
        for visual in chair.findall(".//visual"):
            ET.SubElement(visual, "visibility_flags").text = "1"
        ray = chair.find(".//sensor[@name='front_lidar']/ray")
        ET.SubElement(ray, "visibility_mask").text = "2"
    base = chair.find("link[@name='base_link']")
    fourth = copy.deepcopy(base.find("sensor[@name='imu_3']"))
    fourth.set("name", "imu_4")
    fourth.find("pose").text = "-0.14 0.0 0.34 0 0 0"
    fourth.find("topic").text = "/wheelchair/imu/4"
    base.append(fourth)
    if sensor_noise := profile.get("sensor_noise"):
        ray = chair.find(".//sensor[@name='front_lidar']/ray")
        noise = ET.SubElement(ray, "noise")
        ET.SubElement(noise, "type").text = "gaussian"
        ET.SubElement(noise, "mean").text = "0"
        ET.SubElement(noise, "stddev").text = str(sensor_noise["lidar_range_stddev_m"])
        for imu in base.findall("sensor[@type='imu']/imu"):
            for quantity, field in (("angular_velocity", "gyro_stddev_rad_s"),
                                    ("linear_acceleration", "accel_stddev_m_s2")):
                for axis in ("x", "y", "z"):
                    imu.find(f"{quantity}/{axis}/noise/stddev").text = str(sensor_noise[field])
    spawn = list(map(float, chair.findtext("pose").split()))
    if "spawn" in profile:
        spawn[0], spawn[1], spawn[-1] = profile["spawn"]
        chair.find("pose").text = " ".join(map(str, spawn))
    map_origin = profile.get("world_map_origin", [spawn[0], spawn[1], spawn[-1]])
    profile.update(spawn=spawn, world_map_origin=map_origin, map_base=str(baseline))
    write_json(directory / "profile.json", profile)
    for name, x, y, width, depth, height in profile.get("obstacles", []):
        obstacle = ET.SubElement(tree.find("world"), "model", name=name)
        ET.SubElement(obstacle, "static").text = "true"
        ET.SubElement(obstacle, "pose").text = f"{x} {y} {height / 2} 0 0 0"
        body = ET.SubElement(obstacle, "link", name="body")
        for tag in ("collision", "visual"):
            surface = ET.SubElement(body, tag, name=tag)
            box = ET.SubElement(ET.SubElement(surface, "geometry"), "box")
            ET.SubElement(box, "size").text = f"{width} {depth} {height}"
            if tag == "visual":
                ET.SubElement(ET.SubElement(surface, "material"), "diffuse").text = "0.82 0.31 0.1 1"
    if profile.get("contact_monitor"):
        ET.SubElement(tree.find("world"), "plugin", filename="gz-sim-contact-system",
                      name="gz::sim::systems::Contact")
        for link in chair.findall("link"):
            for index, collision in enumerate(link.findall("collision")):
                sensor = ET.SubElement(link, "sensor", name=f"rcl_contact_{index}", type="contact")
                contact = ET.SubElement(sensor, "contact")
                ET.SubElement(contact, "collision").text = collision.get("name")
                ET.SubElement(contact, "topic").text = "/wheelchair/rcl_contacts"
                ET.SubElement(sensor, "always_on").text = "true"
                ET.SubElement(sensor, "update_rate").text = "50"
    tree.write(directory / "world.sdf", encoding="utf-8", xml_declaration=True)
    bridge = yaml.safe_load((WORLD_PLAN / "ros_rf2o/trial-bridge.yaml").read_text())
    extra = next(entry.copy() for entry in bridge if entry["ros_topic_name"] == "/imu_3/raw")
    extra.update(ros_topic_name="/imu_4/raw", gz_topic_name="/wheelchair/imu/4", frame_id="imu_4_link")
    if profile.get("supervisor"):
        next(entry for entry in bridge if entry["ros_topic_name"] == "/scan")["ros_topic_name"] = "/batch/raw_scan"
    if imu_fault := profile.get("imu_fault"):
        for channel in imu_fault.get("channels", [1]):
            next(entry for entry in bridge if entry["ros_topic_name"] == f"/imu_{channel}/raw")["ros_topic_name"] = f"/batch/imu_{channel}_pristine"
    nav_fault = profile.get("navigation_fault")
    if nav_fault and nav_fault["kind"] == "no-progress":
        next(entry for entry in bridge if entry["ros_topic_name"] == "/cmd_vel")["ros_topic_name"] = "/batch/bridge_cmd_vel"
    if profile.get("contact_monitor") is True:
        bridge.append({"ros_topic_name": "/batch/physical_contacts", "gz_topic_name": "/wheelchair/rcl_contacts",
                       "ros_type_name": "ros_gz_interfaces/msg/Contacts", "gz_type_name": "gz.msgs.Contacts",
                       "direction": "GZ_TO_ROS"})
    yaml_write(directory / "bridge.yaml", bridge + [extra])
    slam = yaml.safe_load((WORLD_PLAN / "ros_stage2/slam_params.yaml").read_text())
    slam["slam_toolbox"]["ros__parameters"].update(
        mode="localization", map_file_name=str(baseline),
        map_start_pose=pose_in_map([spawn[0], spawn[1], spawn[-1]], map_origin),
        map_start_at_dock=False, use_map_saver=False, enable_interactive_mode=False,
        scan_buffer_size=3, stack_size_to_use=40000000,
    )
    yaml_write(directory / "slam.yaml", slam)
    nav = yaml.safe_load((HERE / "nav2_params.yaml").read_text())
    for key in ("bt_navigator", "planner_server", "controller_server"):
        nav[key]["ros__parameters"]["use_sim_time"] = True
    nav["bt_navigator"]["ros__parameters"]["default_nav_to_pose_bt_xml"] = str(HERE / "first_goal.xml")
    if route_trial := profile.get("route_trial"):
        nav["bt_navigator"]["ros__parameters"]["default_server_timeout"] = route_trial["bt_server_timeout_ms"]
        if "navfn_use_astar" in route_trial:
            nav["planner_server"]["ros__parameters"]["GridBased"]["use_astar"] = route_trial["navfn_use_astar"]
    controller = nav["controller_server"]["ros__parameters"]
    if "controller_xy_tolerance" in profile:
        controller["goal"]["xy_goal_tolerance"] = profile["controller_xy_tolerance"]
    if "goal_checker_stateful" in profile:
        controller["goal"]["stateful"] = profile["goal_checker_stateful"]
    if "controller_yaw_tolerance" in profile:
        controller["goal"]["yaw_goal_tolerance"] = profile["controller_yaw_tolerance"]
    if "control_axle_x_m" in profile:
        axle_x = profile["control_axle_x_m"]
        nav["bt_navigator"]["ros__parameters"]["robot_base_frame"] = "drive_axle"
        for key in ("local_costmap", "global_costmap"):
            costmap = nav[key][key]["ros__parameters"]
            costmap["robot_base_frame"] = "drive_axle"
            costmap["footprint"] = json.dumps([[x-axle_x, y] for x,y in ast.literal_eval(costmap["footprint"])])
    if profile.get("global_scan"):
        global_costmap = nav["global_costmap"]["global_costmap"]["ros__parameters"]
        local_costmap = nav["local_costmap"]["local_costmap"]["ros__parameters"]
        global_costmap["plugins"].insert(1, "obstacle_layer")
        global_costmap["obstacle_layer"] = copy.deepcopy(local_costmap["obstacle_layer"])
        if "global_obstacle_range_m" in profile:
            global_costmap["obstacle_layer"]["scan"]["obstacle_max_range"] = profile["global_obstacle_range_m"]
    if profile.get("recovery"):
        tree_path = HERE / "bounded_recovery.xml"
        nav["bt_navigator"]["ros__parameters"]["default_nav_to_pose_bt_xml"] = str(tree_path)
        if nav_fault:
            behavior = ET.parse(tree_path)
            planner, follower = behavior.find(".//ComputePathToPose"), behavior.find(".//FollowPath")
            planner.attrib.update(error_code_id="{compute_path_error_code}", error_msg="{compute_path_error_msg}")
            follower.attrib.update(error_code_id="{follow_path_error_code}", error_msg="{follow_path_error_msg}")
            nav["bt_navigator"]["ros__parameters"]["error_code_name_prefixes"] = ["compute_path", "follow_path"]
            if nav_fault["kind"] == "planner-error":
                planner.set("planner_id", "missing_planner_for_trial")
            elif nav_fault["kind"] == "controller-error":
                follower.set("controller_id", "missing_controller_for_trial")
            if nav_fault["kind"] == "no-progress":
                controller["progress"]["movement_time_allowance"] = nav_fault["progress_allowance_s"]
                if nav_fault.get("progress_bt") == "sequential":
                    # A pending periodic replan can replace FollowPath at the instant it aborts.
                    # Isolate forward-progress behavior with one plan per bounded attempt.
                    pipeline = behavior.find(".//PipelineSequence")
                    pipeline.tag = "Sequence"
                    tick = pipeline.find("RateController")
                    tick.remove(planner)
                    pipeline.remove(tick)
                    pipeline.insert(0, planner)
            behavior.write(directory / tree_path.name, encoding="utf-8")
        else:
            (directory / tree_path.name).write_bytes(tree_path.read_bytes())
        nav["bt_navigator"]["ros__parameters"]["default_nav_to_pose_bt_xml"] = str(directory / tree_path.name)
    nav["map_server"] = {"ros__parameters": {
        "use_sim_time": True, "yaml_filename": str(baseline.with_suffix(".yaml")),
        "topic_name": "/nav2/baseline_map", "frame_id": "map",
    }}
    nav["lifecycle_manager_navigation"] = {"ros__parameters": {
        "use_sim_time": True, "autostart": False,
        "node_names": ["map_server", "planner_server", "controller_server", "bt_navigator"],
    }}
    yaml_write(directory / "nav.yaml", nav)
    rviz = yaml.safe_load((HERE / "ky123_nav2.rviz").read_text())
    for topic, name, color in (
        ("actual", "Gazebo aktual", "255; 181; 86"),
        ("rf2o", "RF2O mentah", "56; 215; 242"),
        ("localized", "Pose Nav2", "153; 229; 134"),
    ):
        rviz["Visualization Manager"]["Displays"].append({
            "Class": "rviz_default_plugins/Path", "Name": name, "Enabled": True, "Value": True,
            "Color": color, "Line Style": "Billboards", "Line Width": 0.025,
            "Topic": {"Value": f"/batch/{topic}_path", "Reliability Policy": "Reliable"},
        })
    if profile.get("trace_poses"):
        display = rviz["Visualization Manager"]
        display["Displays"] = [entry for entry in display["Displays"]
                               if entry.get("Name") != "RF2O mentah"]
        view = display["Views"]["Current"]
        view.update(Scale=profile.get("view_scale", 90), X=profile.get("view_x", 2.0), Y=profile.get("view_y", -0.2))
    yaml_write(directory / "rf2o-nav.rviz", rviz)


def worker(args):
    import rclpy
    from action_msgs.msg import GoalStatus
    from ament_index_python.packages import get_package_prefix
    from geometry_msgs.msg import PoseStamped, Twist, TwistStamped, TwistWithCovarianceStamped
    from lifecycle_msgs.msg import State, Transition, TransitionEvent
    from lifecycle_msgs.srv import ChangeState, GetState
    from nav2_msgs.action import NavigateToPose
    from nav2_msgs.srv import ManageLifecycleNodes
    from nav_msgs.msg import Path as PathMsg
    from rclpy.action import ActionClient
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from rclpy.time import Time
    from rclpy.signals import SignalHandlerOptions
    from sensor_msgs.msg import JointState, LaserScan
    from std_msgs.msg import Bool, String
    from std_srvs.srv import Trigger
    from tf2_msgs.msg import TFMessage
    from tf2_ros import Buffer, TransformException, TransformListener

    root = args.worker
    folder = root / args.variant
    state_path = folder / "status.json"
    kind, imu_count, encoder, rf2o = VARIANTS[args.variant]
    profile = json.loads((root / "profile.json").read_text())
    map_origin = profile["world_map_origin"]
    processes, logfiles = [], []
    bag_process = None
    bag_path = folder / "bag"
    state = dict(variant=args.variant, filter=kind, imu_count=imu_count, encoder=encoder,
                 ros_domain=int(os.environ["ROS_DOMAIN_ID"]), gz_partition=os.environ["GZ_PARTITION"],
                 goal=args.goal, phase="startup", paired=0)
    write_json(state_path, state)

    def start(label, command, **overrides):
        logfile = (folder / f"{label}.log").open("w")
        logfiles.append(logfile)
        child = subprocess.Popen([str(x) for x in command], stdout=logfile, stderr=subprocess.STDOUT,
                                 env=dict(os.environ, **overrides), start_new_session=True)
        processes.append((label, child))
        return child

    def timestamp(stamp):
        return stamp.sec * 10**9 + stamp.nanosec

    def yaw(q):
        return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))

    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = Node("ky123_batch_worker", parameter_overrides=[Parameter("use_sim_time", value=True)])
    tf = Buffer()
    listener = TransformListener(tf, node)
    action = ActionClient(node, NavigateToPose, "/navigate_to_pose")
    goal_record = node.create_publisher(
        PoseStamped, "/batch/goal", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    )
    required_topics = {
        "/clock": "rosgraph_msgs/msg/Clock", "/scan": "sensor_msgs/msg/LaserScan",
        "/odom": "nav_msgs/msg/Odometry", "/gazebo/ky123_pose": "tf2_msgs/msg/TFMessage",
        "/batch/goal": "geometry_msgs/msg/PoseStamped",
    }
    if profile.get("contact_monitor") == "summary":
        required_topics["/batch/contact_summary"] = "std_msgs/msg/String"
    elif profile.get("contact_monitor"):
        required_topics["/batch/physical_contacts"] = "ros_gz_interfaces/msg/Contacts"
    monitor = profile.get("supervisor")
    comparison = profile.get("m5_comparison")
    route = profile.get("route_trial")
    endurance = profile.get("endurance")
    mission_events = []
    if route:
        route_segments = route["segments"]
        route_index = 0
        route_event = node.create_publisher(String, "/batch/route_events", 10)
        required_topics["/batch/route_events"] = "std_msgs/msg/String"

        def record_segment(event, **details):
            point = route_segments[route_index]
            payload = {
                "event": event, "name": point["name"], "target": point["map"],
                "stamp_ns": node.get_clock().now().nanoseconds, **details,
            }
            if profile.get("r6_timing"):
                payload["wall_ns"] = time.time_ns()
                payload["monotonic_ns"] = time.monotonic_ns()
            route_event.publish(String(data=json.dumps(payload)))
            if endurance:
                mission_events.append(payload)
                write_json(folder / "mission-events.json", mission_events)
    monitor_mode = comparison["mode"] if comparison else "F2"
    imu_fault = profile.get("imu_fault")
    injection_topic = "/batch/inject_imu_fault" if imu_fault else "/batch/inject_scan_dropout"
    injection_node = "ky123_imu_injector" if imu_fault else "ky123_scan_supervisor"
    estimator_fault = profile.get("estimator_fault")
    tf_relay = estimator_fault and estimator_fault["kind"] in ("tf-loss", "pose-jump")
    if estimator_fault:
        injection_topic = "/batch/inject_estimator_fault"
        injection_node = "ky123_estimator_injector"
        required_topics.update({"/batch/tf_pristine": "tf2_msgs/msg/TFMessage"} if tf_relay else
                               {"/batch/odom_pristine": "nav_msgs/msg/Odometry"})
    tf_remap = ["-r", "/tf:=/batch/tf_pristine"] if tf_relay else []
    watchdog_fault = profile.get("watchdog_fault")
    controller_crash = watchdog_fault and watchdog_fault["kind"] == "controller-crash"
    controller_event = None
    if controller_crash:
        controller_event = node.create_publisher(String, "/batch/controller_process_event", 10)
        required_topics["/batch/controller_process_event"] = "std_msgs/msg/String"

    controller_job = None
    controller_suspended = False
    drive_trial = None
    recovery_trial = profile.get("recovery_trial")
    recovery_event = None
    if recovery_trial:
        previous_terminal = node.create_publisher(Bool, "/batch/previous_goal_terminal", 10)
        recovery_event = node.create_publisher(String, "/batch/recovery_events", 10)
        rearm_client = node.create_client(Trigger, "/batch/rearm_scan_guard")
        required_topics["/batch/previous_goal_terminal"] = "std_msgs/msg/Bool"
        required_topics["/batch/recovery_events"] = "std_msgs/msg/String"

        def record_recovery(event, **details):
            stamp = node.get_clock().now().nanoseconds
            recovery_event.publish(String(data=json.dumps({"event":event,"stamp_ns":stamp,**details})))
            return stamp

    navigation_fault = profile.get("navigation_fault")
    stall = navigation_fault and navigation_fault["kind"] == "no-progress"
    nav_fault_result = None
    if watchdog_fault:
        injection_topic = "/batch/inject_command_fault"
        injection_node = "ky123_command_fault_relay"
        drive_trial = node.create_publisher(Bool, "/batch/drive_trial_active", 10)
        required_topics.update({"/batch/controller_cmd": "geometry_msgs/msg/Twist",
                                "/batch/stamped_cmd": "geometry_msgs/msg/TwistStamped",
                                "/batch/drive_trial_active": "std_msgs/msg/Bool"})
        if monitor_mode != "F0":
            required_topics["/batch/command_guard"] = "std_msgs/msg/String"
    if navigation_fault or watchdog_fault:
        nav_fault_result = node.create_publisher(String, "/batch/nav_fault_result", 10)
        if not controller_crash:
            required_topics["/batch/nav_fault_result"] = "std_msgs/msg/String"
    if stall:
        injection_topic = "/batch/inject_motion_stall"
        injection_node = "ky123_motion_stall"
        required_topics["/batch/bridge_cmd_vel"] = "geometry_msgs/msg/Twist"
    injection = None
    if monitor:
        injection = node.create_publisher(Bool, injection_topic, 10)
        required_topics.update({
            "/batch/raw_scan": "sensor_msgs/msg/LaserScan",
            "/cmd_vel": "geometry_msgs/msg/Twist",
        })
        if navigation_fault and monitor_mode != "F2" and not stall:
            # A rejected planner/controller can end before publishing any velocity.
            required_topics.pop("/cmd_vel", None)
        if monitor_mode != "F0" and not watchdog_fault:
            required_topics["/batch/scan_supervisor"] = "std_msgs/msg/String"
        if stall or (not navigation_fault and (comparison or monitor.get("drop_at_s") is not None)):
            required_topics[injection_topic] = "std_msgs/msg/Bool"
        if imu_fault:
            for channel in imu_fault.get("channels", [1]):
                required_topics[f"/batch/imu_{channel}_pristine"] = "sensor_msgs/msg/Imu"
            required_topics["/imu/safe_action_required"] = "std_msgs/msg/Bool"

        def watchdog_cb(msg):
            state["supervisor"] = json.loads(msg.data)

        if monitor_mode != "F0":
            node.create_subscription(String, "/batch/command_guard" if watchdog_fault else "/batch/scan_supervisor",
                                     watchdog_cb, 10)
    comparisons = {}
    if kind == "rf2o" or profile.get("trace_poses"):
        labels = ("actual", "rf2o", "localized") if kind == "rf2o" else ("actual", "localized")
        for label in labels:
            topic = f"/batch/{label}_path"
            publisher = node.create_publisher(PathMsg, topic, 1)
            path = PathMsg()
            path.header.frame_id = "map"
            comparisons[label] = (publisher, path)
            required_topics[topic] = "nav_msgs/msg/Path"

    def append_comparison(label, stamp, values):
        publisher, path = comparisons[label]
        pose = PoseStamped()
        path.header.stamp = Time(nanoseconds=stamp).to_msg()
        pose.header = path.header
        pose.pose.position.x, pose.pose.position.y, heading = values
        pose.pose.orientation.z = math.sin(heading / 2)
        pose.pose.orientation.w = math.cos(heading / 2)
        path.poses.append(pose)
        if endurance and len(path.poses) > 900:
            del path.poses[:-900]
        publisher.publish(path)

    lifecycle = [node.create_client(GetState, f"/{name}/get_state")
                 for name in ("slam_toolbox", "map_server", "planner_server", "controller_server", "bt_navigator")]
    navigation_nodes = ("map_server", "planner_server", "controller_server", "bt_navigator")
    transition_names = ("slam_toolbox", *navigation_nodes) if profile.get("direct_lifecycle") else ("slam_toolbox",)
    observed_states = {}
    transition_clients = {}
    for name in transition_names:
        transition_clients[name] = node.create_client(ChangeState, f"/{name}/change_state")
        node.create_subscription(TransitionEvent, f"/{name}/transition_event",
                                 lambda event, node_name=name: observed_states.update({node_name: event.goal_state.id}), 10)
    truth = deque(maxlen=20)
    actual = None
    last_stamp = -1
    sums = [0.0, 0.0]
    goal_stamp = None
    goal_handle = None
    scan_ready = False
    wheel = node.create_publisher(TwistWithCovarianceStamped, "/batch/wheel_twist", 10) if encoder else None

    def truth_cb(msg):
        nonlocal actual, last_stamp
        t = next((t for t in msg.transforms if t.child_frame_id == "mysella_ky123"), None)
        if t is None:
            return
        p = t.transform.translation
        pose = pose_in_map([p.x, p.y, yaw(t.transform.rotation)], map_origin)
        stamp = timestamp(t.header.stamp)
        actual = (stamp, pose)
        if goal_stamp is not None and stamp >= goal_stamp and stamp - last_stamp >= 200_000_000:
            last_stamp = stamp
            truth.append(actual)

    def scan_cb(msg):
        nonlocal scan_ready
        scan_ready = bool(msg.ranges)
        valid = [r if math.isfinite(r) and msg.range_min <= r < msg.range_max else None
                 for r in msg.ranges]
        state["scan_hits"] = sum(r is not None for r in valid)
        state["scan"] = {"ranges": valid[::4], "angle_min": msg.angle_min,
                         "angle_increment": 4 * msg.angle_increment, "range_max": msg.range_max}

    def wheels_cb(msg):
        readings = dict(zip(msg.name, msg.velocity))
        left, right = readings.get("left_drive_joint"), readings.get("right_drive_joint")
        if left is None or right is None or not all(map(math.isfinite, (left, right))):
            return
        state["wheel_vx_m_s"] = (left + right) * 0.08
        if wheel is not None and kind in ("ekf", "ukf"):
            twist = TwistWithCovarianceStamped()
            twist.header.stamp, twist.header.frame_id = msg.header.stamp, "base_link"
            twist.twist.twist.linear.x = state["wheel_vx_m_s"]
            twist.twist.covariance[0] = 0.03**2
            wheel.publish(twist)

    node.create_subscription(TFMessage, "/gazebo/ky123_pose", truth_cb, qos_profile_sensor_data)
    node.create_subscription(LaserScan, "/scan", scan_cb, qos_profile_sensor_data)
    node.create_subscription(JointState, "/wheel_states", wheels_cb, qos_profile_sensor_data)
    node.create_subscription(Twist, "/cmd_vel", lambda msg: state.update(
        command_v_m_s=msg.linear.x, command_omega_rad_s=msg.angular.z), 10)
    node.create_subscription(String, "/imu/fusion_status",
                             lambda msg: state.update(accepted_imus=json.loads(msg.data)["accepted"]), 10)

    def check_processes():
        for name, proc in processes:
            if proc.poll() is not None:
                if (controller_crash and proc is controller_job and "injected_ns" in state
                        and proc.returncode == -signal.SIGKILL):
                    if "controller_exit" not in state:
                        state["controller_exit"] = {
                            "pid": proc.pid, "returncode": proc.returncode,
                            "signal": "SIGKILL", "signal_ns": state["injected_ns"],
                            "stamp_ns": node.get_clock().now().nanoseconds,
                        }
                        controller_event.publish(String(data=json.dumps(state["controller_exit"])))
                    continue
                raise RuntimeError(f"{name} keluar ({proc.returncode}); periksa {name}.log.")

    def wait_for(test, seconds, reason):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            check_processes()
            if test():
                return
            rclpy.spin_once(node, timeout_sec=0.1)
        raise RuntimeError(reason)

    def transition_node(name, transition, target_state):
        client = transition_clients[name]
        wait_for(client.service_is_ready, 30, f"Service lifecycle {name} belum siap.")
        request = ChangeState.Request()
        request.transition.id = transition
        response = client.call_async(request)
        state_client = node.create_client(GetState, f"/{name}/get_state")
        lookup = None
        requested_at = time.monotonic()

        def reached():
            nonlocal lookup, requested_at
            if observed_states.get(name) == target_state:
                return True
            if response.done() and response.result() is not None and response.result().success:
                return True
            if lookup is not None and lookup.done() and lookup.result() is not None:
                if lookup.result().current_state.id == target_state:
                    return True
            now = time.monotonic()
            if now - requested_at >= 0.75 and state_client.service_is_ready():
                if lookup is not None and not lookup.done():
                    state_client.remove_pending_request(lookup)
                lookup = state_client.call_async(GetState.Request())
                requested_at = now
            return False

        try:
            wait_for(reached, 35, f"{name} tidak mencapai state {target_state}.")
        finally:
            node.destroy_client(state_client)

    try:
        start("gazebo", ["gz", "sim", root / "world.sdf", "-r", "-s", "--headless-rendering", "--seed", str(args.seed)])
        start("bridge", ["ros2", "run", "ros_gz_bridge", "parameter_bridge", "--ros-args",
                         "-p", f"config_file:={root / 'bridge.yaml'}"])
        if profile.get("contact_monitor") == "summary":
            start("contact_summary", [sys.executable, HERE/"rcl_contact_summary.py"])
        if monitor:
            start("scan_supervisor", [sys.executable, HERE / "scan_supervisor.py", "--ros-args",
                                      "-p", f"mode:={'F0' if watchdog_fault else monitor_mode}",
                                      "-p", f"rearm_trial:={'true' if recovery_trial else 'false'}",
                                      "-p", f"monitor_navigation:={'true' if navigation_fault else 'false'}",
                                      "-p", f"monitor_estimator:={'true' if estimator_fault else 'false'}",
                                      "-p", f"monitor_imu:={'true' if imu_fault else 'false'}",
                                      "-p", f"fault:={monitor.get('fault', 'dropout')}",
                                      "-p", f"warn_s:={monitor['warn_s']}",
                                      "-p", f"critical_s:={monitor['critical_s']}"])
        if watchdog_fault:
            start("command_relay", [sys.executable, HERE / "motion_watchdog.py", "relay", "--ros-args",
                                    "-p", f"fault:={watchdog_fault['kind']}"])
            start("motion_guard", [sys.executable, HERE / "motion_watchdog.py", "guard", "--ros-args",
                                    "-p", f"mode:={monitor_mode}",
                                    "-p", f"deadman_s:={watchdog_fault['deadman_s']}",
                                    "-p", f"critical_s:={watchdog_fault['critical_s']}"])
        if stall:
            start("motion_stall", [sys.executable, HERE / "motion_stall.py"])
        if estimator_fault:
            start("estimator_injector", [sys.executable, HERE / "estimator_fault_injector.py", "--ros-args",
                                        "-p", f"fault:={estimator_fault['kind']}",
                                        "-p", f"jump_m:={estimator_fault.get('jump_m', 0.0)}"])
        if imu_fault:
            start("imu_injector", [sys.executable, HERE / "imu_fault_injector.py", "--ros-args",
                                  "-p", f"fault:={imu_fault['kind']}",
                                  "-p", f"bias_rad_s:={imu_fault['bias_rad_s']}",
                                  "-p", "channels:=" + json.dumps(imu_fault.get("channels", [1]))])
        start("lidar_tf", ["ros2", "run", "tf2_ros", "static_transform_publisher",
                           "--x", "0.39", "--z", "0.70", "--frame-id", "base_link", "--child-frame-id", "lidar_link"])
        if "control_axle_x_m" in profile:
            start("axle_tf", ["ros2", "run", "tf2_ros", "static_transform_publisher",
                              "--x", str(profile["control_axle_x_m"]),
                              "--frame-id", "base_link", "--child-frame-id", "drive_axle"])
        if rf2o:
            overlay = OUTPUT / "experiments/rf2o_ws/install/local_setup.bash"
            rf_params = yaml.safe_load((WORLD_PLAN / "ros_rf2o/rf2o.yaml").read_text())
            if kind == "rf2o":
                rf_params["/ky123_rf2o"]["ros__parameters"].update(odom_topic="/odom", publish_tf=True)
            rf_config = yaml_write(folder / "rf2o.yaml", rf_params)
            start("rf2o", ["bash", "-c", 'source "$1"; exec ros2 run rf2o_laser_odometry rf2o_laser_odometry_node --ros-args -r CLaserOdometry2DNode:__node:=ky123_rf2o --params-file "$2" --log-level warn', "_", overlay, rf_config])
        if kind == "wheel":
            start("wheel", [sys.executable, WORLD_PLAN / "ros_stage1/odom_tf.py", "--ros-args", "-p", "use_sim_time:=true"])
        elif kind in ("ekf", "ukf"):
            start("imu", [WORLD_PLAN / "ros_stage3/run-imu-panel.sh"], KY123_IMU_COUNT=str(imu_count),
                  KY123_IMU_FUSION_ONLY="1", KY123_PANEL_REPLAY="0", KY123_PANEL_RF2O="0", KY123_PANEL_RF2O_TRIAL="0")
            base = yaml.safe_load((WORLD_PLAN / "ros_rf2o/ekf.yaml").read_text())
            params = base["/ky123_trial_ekf"]["ros__parameters"]
            if rf2o:
                start("rf2o_input", [sys.executable, WORLD_PLAN / "ros_rf2o/rf2o-ekf-input.py"])
            else:
                params = {k: v for k, v in params.items() if not k.startswith("odom0")}
            if encoder:
                params.update(twist0="/batch/wheel_twist", twist0_config=[i == 6 for i in range(15)])
            config = yaml_write(folder / "filter.yaml", {"ky123_batch_filter": {"ros__parameters": params}})
            odom_topic = "/batch/odom_pristine" if estimator_fault and not tf_relay else "/odom"
            start("filter", ["ros2", "run", "robot_localization", f"{kind}_node", "--ros-args",
                             "-r", "__node:=ky123_batch_filter", "-r", f"odometry/filtered:={odom_topic}",
                             "--params-file", config, *tf_remap])
        wait_for(lambda: scan_ready and actual and tf.can_transform("odom", "base_link", Time()), 80,
                 "Gazebo, scan, atau odometri belum siap.")
        slam_executable = Path(get_package_prefix("slam_toolbox")) / "lib/slam_toolbox/localization_slam_toolbox_node"
        start("slam", [slam_executable, "--ros-args", "-r", "__node:=slam_toolbox",
                       "--params-file", root / "slam.yaml", "-p", "use_lifecycle_manager:=false", *tf_remap])
        transition_node("slam_toolbox", Transition.TRANSITION_CONFIGURE, State.PRIMARY_STATE_INACTIVE)
        transition_node("slam_toolbox", Transition.TRANSITION_ACTIVATE, State.PRIMARY_STATE_ACTIVE)
        for package, name in (("nav2_map_server", "map_server"), ("nav2_planner", "planner_server"),
                              ("nav2_controller", "controller_server"), ("nav2_bt_navigator", "bt_navigator"),
                              ("nav2_lifecycle_manager", "lifecycle_manager")):
            if name == "lifecycle_manager" and profile.get("direct_lifecycle"):
                continue
            node_name = "lifecycle_manager_navigation" if name == "lifecycle_manager" else name
            command = ["ros2", "run", package, name, "--ros-args", "-r", f"__node:={node_name}",
                       "--params-file", root / "nav.yaml"]
            if name == "controller_server":
                if controller_crash:
                    executable = Path(get_package_prefix(package)) / "lib" / package / name
                    command = [executable, *command[4:]]
                if watchdog_fault:
                    command += ["-r", "cmd_vel:=/batch/controller_cmd"]
                elif monitor and monitor_mode == "F2":
                    command += ["-r", "cmd_vel:=/batch/nav_cmd_vel"]
                controller_job = start(node_name, command)
            else:
                start(node_name, command)
        if profile.get("direct_lifecycle"):
            for name in navigation_nodes:
                transition_node(name, Transition.TRANSITION_CONFIGURE, State.PRIMARY_STATE_INACTIVE)
            wait_for(lambda: tf.can_transform("map", "base_link", Time()), 35, "TF localization belum siap.")
            for name in navigation_nodes:
                transition_node(name, Transition.TRANSITION_ACTIVATE, State.PRIMARY_STATE_ACTIVE)
        else:
            manager = node.create_client(ManageLifecycleNodes, "/lifecycle_manager_navigation/manage_nodes")
            wait_for(lambda: manager.service_is_ready() and tf.can_transform("map", "base_link", Time())
                     and all(client.service_is_ready() for client in lifecycle),
                     80, "Service Nav2 atau TF localization belum siap.")
            startup = manager.call_async(ManageLifecycleNodes.Request(command=ManageLifecycleNodes.Request.STARTUP))
            wait_for(startup.done, 50, "Nav2 timeout saat konfigurasi lifecycle.")
            if not startup.result().success:
                raise RuntimeError("Lifecycle manager gagal mengaktifkan Nav2.")
        wait_for(action.server_is_ready, 15, "Action NavigateToPose belum tersedia.")

        def all_active():
            for client in lifecycle:
                future = client.call_async(GetState.Request())
                wait_for(future.done, 5, "Service lifecycle tidak merespons.")
                if future.result().current_state.label != "active":
                    return False
            return True
        wait_for(all_active, 50, "Lifecycle Nav2 atau localization belum aktif.")
        topics = ["/tf", "/tf_static", "/cmd_vel", "/wheel_states",
                  "/pose", "/plan", "/map", "/nav2/baseline_map"]
        if profile.get("global_scan"):
            topics += ["/global_costmap/costmap", "/local_costmap/costmap"]
        if rf2o and kind != "rf2o":
            topics.append("/odom_rf2o")
        discovery_optional = {"/plan": "nav_msgs/msg/Path"}
        if controller_crash:
            discovery_optional["/batch/nav_fault_result"] = "std_msgs/msg/String"
        if profile.get("global_scan"):
            discovery_optional.update({topic: "nav_msgs/msg/OccupancyGrid" for topic in
                                       ("/global_costmap/costmap", "/local_costmap/costmap")})
        if comparison:
            required_topics.update({
                "/tf": "tf2_msgs/msg/TFMessage", "/tf_static": "tf2_msgs/msg/TFMessage",
                "/nav2/baseline_map": "nav_msgs/msg/OccupancyGrid",
                "/pose": "geometry_msgs/msg/PoseWithCovarianceStamped",
                "/wheel_states": "sensor_msgs/msg/JointState",
                "/odom_rf2o": "nav_msgs/msg/Odometry",
                "/imu/data_fused": "sensor_msgs/msg/Imu", "/imu/fusion_status": "std_msgs/msg/String",
                "/plan": "nav_msgs/msg/Path",
                **{f"/imu_{i}/raw": "sensor_msgs/msg/Imu" for i in range(1, 5)},
            })
        if route:
            required_topics.update({
                "/tf": "tf2_msgs/msg/TFMessage", "/tf_static": "tf2_msgs/msg/TFMessage",
                "/nav2/baseline_map": "nav_msgs/msg/OccupancyGrid",
                "/plan": "nav_msgs/msg/Path", "/pose": "geometry_msgs/msg/PoseWithCovarianceStamped",
                "/imu/data_fused": "sensor_msgs/msg/Imu", "/imu/fusion_status": "std_msgs/msg/String",
                "/odom_rf2o": "nav_msgs/msg/Odometry", "/wheel_states": "sensor_msgs/msg/JointState",
                **{f"/imu_{i}/raw": "sensor_msgs/msg/Imu" for i in range(1, 5)},
            })
        if (navigation_fault and not stall) or (estimator_fault and estimator_fault["kind"] == "pose-jump"):
            # TF is the location evidence here even if SLAM skips a separate /pose update.
            required_topics.pop("/pose", None)
        if navigation_fault and navigation_fault["kind"] == "planner-error":
            required_topics.pop("/plan", None)
        static_topics = yaml_write(folder / "record-topics.yaml",
                                   {"static_topics_and_types_list": list(map(list, (required_topics | discovery_optional).items()))})
        if monitor and monitor_mode == "F2" and not watchdog_fault:
            topics.append("/batch/nav_cmd_vel")
        topics = [name for name in topics if name not in discovery_optional and name not in required_topics]
        if imu_count:
            topics += [name for name in ("/imu/data_fused", "/imu/fusion_status",
                                         *(f"/imu_{i}/raw" for i in range(1, 5))) if name not in required_topics]
        storage = ["--storage", "mcap", "--storage-preset-profile", "zstd_fast",
                   "--max-bag-size", "250000000"] if route and profile.get("contact_monitor") == "summary" else []
        bag_process = start("record", ["ros2", "bag", "record", "--use-sim-time", "--disable-keyboard-controls",
                                       *storage, "--include-hidden-topics", "-o", bag_path, "--actions", "/navigate_to_pose",
                                       "--static-topics-path", static_topics, "--topics", *topics,
                                       "--qos-profile-overrides-path", yaml_write(folder / "record-qos.yaml", {
                                           **{sensor_topic: {"history": "keep_last", "depth": 10,
                                                             "reliability": "best_effort", "durability": "volatile"}
                                              for sensor_topic in ("/scan", "/gazebo/ky123_pose", "/clock", "/batch/raw_scan",
                                                                   "/wheel_states", "/batch/imu_1_pristine", "/batch/imu_2_pristine", "/batch/odom_pristine",
                                                                   *(f"/imu_{i}/raw" for i in range(1, 5)))},
                                           "/batch/goal": {"history": "keep_last", "depth": 1, "reliability": "reliable", "durability": "transient_local"},
                                           **{topic: {"history": "keep_last", "depth": 20,
                                                      "reliability": "reliable", "durability": "transient_local"}
                                              for topic in ("/tf_static", "/nav2/baseline_map") if comparison or route},
                                       })])
        def recorder_ready():
            return all(any(info.node_name == "rosbag2_recorder"
                           for info in node.get_subscriptions_info_by_topic(topic))
                       for topic in required_topics)

        wait_for(recorder_ready, 30, "Recorder belum berlangganan input utama.")
        if profile.get("r6_timing"):
            timing_probe = start("r6_timing", [sys.executable, HERE/"r6_timing_probe.py", folder/"timing.csv"])
            wait_for(lambda: all(any(info.node_name == "ky123_r6_timing_probe"
                                    for info in node.get_subscriptions_info_by_topic(topic))
                                for topic in ("/batch/nav_cmd_vel", "/scan", "/odom")),
                     15, "Probe timing R6 belum siap.")
        if comparison and (not navigation_fault or stall):
            wait_for(lambda: any(info.node_name == injection_node
                                 for info in node.get_subscriptions_info_by_topic(injection_topic)),
                     10, "Injektor gangguan belum siap.")
            if imu_fault:
                wait_for(lambda: state.get("accepted_imus") == [1, 2, 3], 15,
                         "Tiga IMU belum konvergen sebelum goal.")
            injection.publish(Bool(data=False))
        if recovery_trial:
            wait_for(rearm_client.service_is_ready, 10, "Service rearm pilot belum siap.")
        if navigation_fault or watchdog_fault or recovery_trial:
            # Discovery reports the subscription before all high-rate publishers deliver samples.
            warmup_until = node.get_clock().now().nanoseconds + 1_000_000_000
            wait_for(lambda: node.get_clock().now().nanoseconds >= warmup_until,
                     10, "Clock belum berjalan pada warmup recorder Nav2.")
        if args.observe:
            write_json(state_path, {**state, "phase": "observing"})
            ready_at = time.monotonic() + args.observe
            wait_for(lambda: time.monotonic() >= ready_at, args.observe + 2, "Gagal menunggu jendela observasi.")
        if monitor and monitor.get("nominal_s", 0):
            nominal_ns = node.get_clock().now().nanoseconds
            state.update(phase="observing", nominal_start_ns=nominal_ns)
            write_json(state_path, state)
            wait_for(lambda: node.get_clock().now().nanoseconds >= nominal_ns + monitor["nominal_s"] * 1e9,
                     145, "Periode nominal supervisor belum selesai.")
            state["nominal_end_ns"] = node.get_clock().now().nanoseconds

        def navigation_goal(target, *, for_controller=True):
            goal = NavigateToPose.Goal()
            goal.pose.header.frame_id = "map"
            goal.pose.header.stamp = node.get_clock().now().to_msg()
            x, y, heading = target
            axle_x = profile.get("control_axle_x_m", 0.0) if for_controller else 0.0
            goal.pose.pose.position.x = x + axle_x * math.cos(heading)
            goal.pose.pose.position.y = y + axle_x * math.sin(heading)
            goal.pose.pose.orientation.z = math.sin(heading / 2)
            goal.pose.pose.orientation.w = math.cos(heading / 2)
            return goal

        def dispatch(goal):
            future = action.send_goal_async(goal, feedback_callback=lambda msg: state.update(
                remaining_m=float(msg.feedback.distance_remaining)))
            wait_for(future.done, 10, "Nav2 tidak mengonfirmasi goal.")
            handle = future.result()
            if handle is None or not handle.accepted:
                raise RuntimeError("Goal ditolak Nav2.")
            return handle, handle.get_result_async()

        first_target = route_segments[0]["map"] if route else args.goal
        goal = navigation_goal(first_target, for_controller=False)
        goal_stamp = timestamp(goal.pose.header.stamp)
        if comparison or route:
            state["goal_stamp_ns"] = goal_stamp
        goal_record.publish(goal.pose)
        if drive_trial is not None:
            drive_trial.publish(Bool(data=True))
        state["phase"] = "navigating"
        approach_distance = profile.get("approach_distance_m")
        if approach_distance is not None:
            gx, gy, yaw_goal = args.goal
            approach = [gx - approach_distance * math.cos(yaw_goal),
                        gy - approach_distance * math.sin(yaw_goal), yaw_goal]
            state["approach_goal"] = approach
            state["navigation_stage"] = "approach"
        else:
            state["navigation_stage"] = "final"
        write_json(state_path, state)
        final_target = args.goal
        if recovery_trial:
            record_recovery("first_goal")
        if route:
            record_segment("requested")
        goal_handle, result = dispatch(navigation_goal(approach if approach_distance is not None else first_target))
        if route:
            record_segment("accepted", goal_id=bytes(goal_handle.goal_id.uuid).hex())
            state["segment"] = route_segments[0]["name"]
        if recovery_trial and recovery_trial.get("gate"):
            record_recovery("first_accepted", goal_id=bytes(goal_handle.goal_id.uuid).hex())
        wall_start = tick = time.monotonic()
        result_seen = None
        terminal_recorded = False
        last_path_publish = -1_000_000_000
        nav_result_sent = False
        drop_at = monitor.get("drop_at_s") if monitor else None
        cancel_requested = False
        with (folder / "pose.csv").open("w", buffering=1, newline="") as file:
            writer = csv.writer(file)
            writer.writerow(("sim_elapsed_s", "actual_x", "actual_y", "actual_yaw_rad", "est_x", "est_y",
                             "est_yaw_rad", "xy_error_m", "yaw_error_deg",
                             "rf2o_x", "rf2o_y", "rf2o_yaw_rad", "rf2o_xy_error_m"))
            while True:
                rclpy.spin_once(node, timeout_sec=0.08)
                check_processes()
                now = time.monotonic()
                if actual:
                    state["sim_elapsed_s"] = max(0, (actual[0] - goal_stamp) / 1e9)
                    state["actual"] = actual[1]
                elapsed = state.get("sim_elapsed_s", 0)
                if endurance:
                    state["wall_elapsed_s"] = now - wall_start
                if drop_at is not None:
                    if elapsed >= drop_at and "injected_ns" not in state:
                        injection.publish(Bool(data=True))
                        state["injected_ns"] = node.get_clock().now().nanoseconds
                        if controller_crash:
                            controller_job.send_signal(signal.SIGKILL)
                        elif watchdog_fault and watchdog_fault["kind"] == "node-hang":
                            os.killpg(controller_job.pid, signal.SIGSTOP)
                            controller_suspended = True
                    duration = monitor.get("duration_s")
                    if duration is not None and elapsed >= drop_at + duration and "restored_ns" not in state:
                        if controller_suspended:
                            os.killpg(controller_job.pid, signal.SIGCONT)
                            controller_suspended = False
                        injection.publish(Bool(data=False))
                        state["restored_ns"] = node.get_clock().now().nanoseconds
                        if recovery_trial:
                            record_recovery("fault_released")
                    if (not navigation_fault and monitor_mode == "F2" and not cancel_requested
                            and "injected_ns" in state
                            and state.get("supervisor", {}).get("state") == "critical"):
                        goal_handle.cancel_goal_async()
                        cancel_requested = True
                        state["cancel_requested_ns"] = node.get_clock().now().nanoseconds
                while truth:
                    stamp, ref = truth[0]
                    query = Time(nanoseconds=stamp)
                    if not tf.can_transform("map", "base_link", query):
                        if actual and actual[0] - stamp > 1_000_000_000:
                            truth.popleft()
                            continue
                        break
                    truth.popleft()
                    try:
                        transform = tf.lookup_transform("map", "base_link", query).transform
                    except TransformException:
                        continue
                    estimate = [transform.translation.x, transform.translation.y, yaw(transform.rotation)]
                    xy = math.hypot(estimate[0]-ref[0], estimate[1]-ref[1])
                    heading = math.degrees(math.remainder(estimate[2]-ref[2], math.tau))
                    raw = ["", "", ""]
                    raw_error = ""
                    path_period_ns = 2_000_000_000 if endurance else 500_000_000
                    if comparisons and (not route or stamp-last_path_publish >= path_period_ns):
                        append_comparison("actual", stamp, ref)
                        append_comparison("localized", stamp, estimate)
                        last_path_publish = stamp
                    if profile.get("trace_poses") and not endurance:
                        state.setdefault("trajectory_xy", []).append([ref[0], ref[1], estimate[0], estimate[1]])
                    if "rf2o" in comparisons:
                        try:
                            odom = tf.lookup_transform("odom", "base_link", query).transform
                        except TransformException:
                            continue
                        raw = [odom.translation.x, odom.translation.y, yaw(odom.rotation)]
                        raw_error = math.hypot(raw[0] - ref[0], raw[1] - ref[1])
                        append_comparison("rf2o", stamp, raw)
                        state["rf2o_pose"] = raw
                        state["rf2o_xy_error_m"] = raw_error
                        state.setdefault("trajectory", []).append([(stamp-goal_stamp)/1e9, ref[0], raw[0], estimate[0]])
                    writer.writerow(((stamp-goal_stamp)/1e9, *ref, *estimate, xy, heading, *raw, raw_error))
                    sums[0] += xy**2
                    sums[1] += heading**2
                    state["paired"] += 1
                    state.update(estimate=estimate, xy_error_m=xy, yaw_error_deg=heading,
                                 rmse_xy_m=math.sqrt(sums[0]/state["paired"]),
                                 rmse_yaw_deg=math.sqrt(sums[1]/state["paired"]))
                state["rtf_mean"] = state.get("sim_elapsed_s", 0) / max(now-wall_start, 0.1)
                if now >= tick:
                    write_json(state_path, state)
                    tick = now + 0.4
                if route and not cancel_requested and state.get("supervisor", {}).get("state") == "critical":
                    if endurance:
                        record_segment("supervisor_critical", wall_elapsed_s=now-wall_start)
                    goal_handle.cancel_goal_async()
                    cancel_requested = True
                    state["cancel_requested_ns"] = node.get_clock().now().nanoseconds
                if result.done():
                    result_seen = result_seen or now
                    if nav_fault_result is not None and not nav_result_sent:
                        response = result.result()
                        payload = {
                            "stamp_ns": node.get_clock().now().nanoseconds,
                            "goal_stamp_ns": goal_stamp, "nav_status": response.status,
                            "error_code": response.result.error_code, "error_msg": response.result.error_msg,
                        }
                        nav_fault_result.publish(String(data=json.dumps(payload)))
                        if drive_trial is not None and not controller_crash:
                            drive_trial.publish(Bool(data=False))
                        state["nav_fault_result"] = payload
                        nav_result_sent = True
                    if recovery_trial and final_target is args.goal:
                        if "first_nav_status" not in state:
                            state["first_nav_status"] = result.result().status
                            record_recovery("first_terminal", nav_status=state["first_nav_status"])
                            previous_terminal.publish(Bool(data=True))
                            expected_terminal = ((GoalStatus.STATUS_CANCELED, GoalStatus.STATUS_ABORTED)
                                                 if recovery_trial.get("gate") else (GoalStatus.STATUS_CANCELED,))
                            if "restored_ns" not in state and state["first_nav_status"] in expected_terminal:
                                early = rearm_client.call_async(Trigger.Request())
                                wait_for(early.done, 5, "Rearm dini tidak merespons.")
                                early_reply = early.result()
                                if early_reply is None:
                                    raise RuntimeError("Rearm dini tidak mengembalikan hasil.")
                                record_recovery("early_rearm_result", success=bool(early_reply.success))
                                if early_reply.success:
                                    raise RuntimeError("Rearm diterima saat fault masih aktif.")
                        if state["first_nav_status"] not in expected_terminal:
                            raise RuntimeError("Goal pertama tidak berakhir dengan respons fault yang diharapkan.")
                        restored = state.get("restored_ns")
                        hold_ns = round(recovery_trial.get("hold_after_restore_s", 1.0) * 1e9)
                        if not restored or node.get_clock().now().nanoseconds < restored + hold_ns:
                            continue
                        record_recovery("rearm_requested")
                        response = rearm_client.call_async(Trigger.Request())
                        wait_for(response.done, 5, "Rearm pilot tidak merespons.")
                        reply = response.result()
                        state["rearm_ok"] = bool(reply and reply.success)
                        state["rearm_ns"] = record_recovery("rearm_result", success=state["rearm_ok"])
                        if not state["rearm_ok"]:
                            raise RuntimeError("Izin rearm ditolak.")
                        # Delay the goal request to observe the stationary, unlatched interval.
                        new_goal_at = state["rearm_ns"] + round(recovery_trial.get("hold_after_rearm_s", 0.5) * 1e9)
                        wait_for(lambda: node.get_clock().now().nanoseconds >= new_goal_at, 4,
                                 "Clock berhenti sebelum goal baru.")
                        final_target = recovery_trial["goal"]
                        goal_record.publish(navigation_goal(final_target, for_controller=False).pose)
                        state["new_goal_ns"] = record_recovery("second_goal", target=final_target)
                        goal_handle, result = dispatch(navigation_goal(final_target))
                        if recovery_trial.get("gate"):
                            record_recovery("second_accepted", goal_id=bytes(goal_handle.goal_id.uuid).hex())
                        result_seen = None
                        continue
                    hold = (elapsed < comparison["observe_goal_s"] if comparison else
                            not route and cancel_requested and elapsed < drop_at + monitor["duration_s"] + 2.0)
                    if now - result_seen >= 0.7 and not hold:
                        nav_status = result.result().status
                        if route:
                            response = result.result().result
                            if not terminal_recorded:
                                if endurance:
                                    record_segment("terminal", nav_status=nav_status,
                                                   error_code=response.error_code, error_msg=response.error_msg,
                                                   wall_elapsed_s=now-wall_start,
                                                   actual=actual[1] if actual else None,
                                                   actual_stamp_ns=actual[0] if actual else None,
                                                   goal_id=bytes(goal_handle.goal_id.uuid).hex())
                                else:
                                    record_segment("terminal", nav_status=nav_status,
                                                   error_code=response.error_code, error_msg=response.error_msg)
                                terminal_recorded = True
                            has_next = route_index + 1 < len(route_segments)
                            if endurance and not cancel_requested:
                                next_at = ((route_index + 1) * endurance["mission_interval_s"]
                                           if has_next else endurance["wall_seconds"])
                                if now-wall_start < next_at:
                                    continue
                            if (not cancel_requested and has_next and
                                    (nav_status == GoalStatus.STATUS_SUCCEEDED or
                                     endurance and nav_status == GoalStatus.STATUS_ABORTED)):
                                route_index += 1
                                point = route_segments[route_index]
                                state["segment"] = point["name"]
                                goal_record.publish(navigation_goal(point["map"], for_controller=False).pose)
                                record_segment("requested")
                                goal_handle, result = dispatch(navigation_goal(point["map"]))
                                record_segment("accepted", goal_id=bytes(goal_handle.goal_id.uuid).hex())
                                result_seen = None
                                terminal_recorded = False
                                continue
                        if state["navigation_stage"] == "approach" and nav_status == GoalStatus.STATUS_SUCCEEDED:
                            state["approach_completed_sim_s"] = state["sim_elapsed_s"]
                            state["navigation_stage"] = "final"
                            goal_handle, result = dispatch(navigation_goal(args.goal))
                            result_seen = None
                            continue
                        state["nav_status"] = nav_status
                        if recovery_trial:
                            record_recovery("second_terminal", nav_status=nav_status,
                                            goal_id=bytes(goal_handle.goal_id.uuid).hex())
                        if cancel_requested and nav_status == GoalStatus.STATUS_CANCELED:
                            state["phase"] = "fault_stopped"
                        else:
                            state["phase"] = "succeeded" if nav_status == GoalStatus.STATUS_SUCCEEDED else "goal_failed"
                        break
                crash_window_ended = controller_crash and elapsed >= comparison["observe_goal_s"] and not result.done()
                wall_budget = route["wall_timeout_s"] if route else 210
                if crash_window_ended or now-wall_start > wall_budget or elapsed > args.timeout:
                    state["phase"] = "timeout"
                    break
        if actual:
            state["actual_goal_error_m"] = math.hypot(actual[1][0]-final_target[0], actual[1][1]-final_target[1])
            state["actual_goal_yaw_error_deg"] = math.degrees(math.remainder(actual[1][2]-final_target[2], math.tau))
    except (RuntimeError, KeyboardInterrupt) as exc:
        state.update(phase="failed", error=str(exc) or "Dihentikan")
    finally:
        if controller_suspended:
            try:
                os.killpg(controller_job.pid, signal.SIGCONT)
            except ProcessLookupError:
                pass
        if goal_handle is not None and state["phase"] not in ("succeeded", "goal_failed", "fault_stopped"):
            pending = goal_handle.cancel_goal_async()
            rclpy.spin_until_future_complete(node, pending, timeout_sec=2)
        write_json(state_path, state)
        if goal_handle is not None and args.observe and state["phase"] in ("succeeded", "goal_failed"):
            ready_at = time.monotonic() + args.observe
            try:
                wait_for(lambda: time.monotonic() >= ready_at, args.observe + 2, "Observasi berakhir.")
            except (KeyboardInterrupt, RuntimeError):
                pass
        if bag_process is not None:
            stop([bag_process], grace=30 if route else 10)
            metadata = bag_path / "metadata.yaml"
            state["bag_complete"] = False
            if metadata.is_file():
                state["bag"] = str(bag_path)
                entries = yaml.safe_load(metadata.read_text())["rosbag2_bagfile_information"]["topics_with_message_count"]
                counts = {entry["topic_metadata"]["name"]: entry["message_count"] for entry in entries}
                state["missing_bag_topics"] = [name for name in required_topics if not counts.get(name)]
                state["bag_complete"] = bag_process.returncode == 0 and not state["missing_bag_topics"]
        if processes and processes[0][0] == "gazebo" and processes[0][1].poll() is None:
            try:
                subprocess.run(["gz", "service", "-s", "/server_control", "--reqtype", "gz.msgs.ServerControl",
                                "--reptype", "gz.msgs.Boolean", "--timeout", "1200", "--req", "stop: true"],
                               stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=3, check=False)
            except subprocess.TimeoutExpired:
                pass
        stop([proc for _, proc in processes if proc is not bag_process])
        for f in logfiles:
            f.close()
        node.destroy_node()
        rclpy.try_shutdown()
        write_json(state_path, state)
    return 0 if state["phase"] in ("succeeded", "goal_failed", "fault_stopped", "timeout") else 1


def run(args):
    profile = json.loads(args.profile.read_text()) if args.profile else {}
    baseline = Path(profile.get("map_base", BASELINE)).resolve()
    if not all(baseline.with_suffix(suffix).is_file() for suffix in (".yaml", ".pgm", ".posegraph", ".data")):
        raise SystemExit(f"Peta baseline belum lengkap: {baseline}")
    active = args.variants or list(VARIANTS)
    if len(active) != len(set(active)):
        raise SystemExit("Pilih setiap varian satu kali.")
    if not all(math.isfinite(n) for n in args.goal) or not math.isfinite(args.timeout) or args.timeout <= 0:
        raise SystemExit("Goal harus terhingga; timeout harus positif.")
    if not 1 <= args.domain <= 232 - len(active):
        raise SystemExit("Rentang domain tidak cukup.")
    if args.observe < 0:
        raise SystemExit("--observe harus nol atau positif.")
    if args.jobs < 0:
        raise SystemExit("--jobs harus 0 (semua) atau positif.")
    batch_id = datetime.now(timezone.utc).strftime("nav_batch_%Y%m%d_%H%M%S_%f")
    directory = OUTPUT / "experiments" / f"{batch_id}_{os.getpid()}"
    directory.mkdir(parents=True)
    prepare(directory, args.show_self_returns, profile)
    records = {n: dict(variant=n, filter=VARIANTS[n][0], imu_count=VARIANTS[n][1], encoder=VARIANTS[n][2],
                       phase="queued", ros_domain=args.domain+i, gz_partition=f"{directory.name}_{i}",
                       goal=args.goal) for i,n in enumerate(active)}
    for n in active:
        (directory / n).mkdir()
    def publish():
        write_json(directory / "batch.json", {"id": directory.name, "goal": args.goal,
                   "seed": args.seed, "show_self_returns": args.show_self_returns, "jobs": args.jobs or len(active), "runs": list(records.values()), "pending": PENDING})
    publish()
    panel = subprocess.Popen([str(WORLD_PLAN / "ros_stage3/run-imu-panel.sh")], start_new_session=True,
                             env=dict(os.environ, KY123_NAV_BATCH_DIR=str(directory), KY123_IMU_PANEL_PORT=str(args.port),
                                      KY123_IMU_FUSION_ONLY="0", ROS_DOMAIN_ID="0", ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST"))
    print(f"Batch: {directory}\nWeb: http://127.0.0.1:{args.port}", flush=True)
    print("Varian: " + ", ".join(active), flush=True)
    queued = deque(active)
    running = {}
    limit = args.jobs or len(active)
    try:
        while queued or running:
            if panel.poll() is not None:
                raise RuntimeError("Panel berhenti; cek apakah port sudah dipakai.")
            while queued and len(running) < limit:
                name = queued.popleft()
                rec = records[name]
                rec["phase"] = "startup"
                combined = (directory / name / "worker.log").open("w")
                process = subprocess.Popen([sys.executable, __file__, "--worker", str(directory), "--seed", str(args.seed),
                                            "--variant", name, "--goal", *map(str, args.goal), "--timeout", str(args.timeout),
                                            "--observe", str(args.observe)],
                    stdout=combined, stderr=subprocess.STDOUT, start_new_session=True, env=dict(
                    os.environ, ROS_DOMAIN_ID=str(rec["ros_domain"]), GZ_PARTITION=rec["gz_partition"],
                    ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST"))
                combined.close()
                running[name] = process
            for name, process in list(running.items()):
                src = directory / name / "status.json"
                if src.is_file():
                    records[name].update(json.loads(src.read_text()))
                if process.poll() is not None:
                    if records[name]["phase"] in ("startup", "queued", "navigating", "observing"):
                        records[name].update(phase="failed", error=f"Worker keluar ({process.returncode}); cek worker.log.")
                    del running[name]
            publish()
            time.sleep(0.45)
        columns = ("variant", "filter", "imu_count", "encoder", "phase", "sim_elapsed_s",
                   "paired", "rmse_xy_m", "rmse_yaw_deg", "actual_goal_error_m", "actual_goal_yaw_error_deg",
                   "rtf_mean", "bag_complete", "bag", "error")
        with (directory / "summary.csv").open("w", newline="") as file:
            writer = csv.DictWriter(file, fieldnames=columns, extrasaction="ignore")
            writer.writeheader()
            writer.writerows(records.values())
        print(f"Hasil: {directory / 'summary.csv'}\nPanel tetap tersedia sampai Ctrl+C.", flush=True)
        if not args.exit_when_done:
            while panel.poll() is None:
                time.sleep(0.5)
    except KeyboardInterrupt:
        pass
    finally:
        stop([*running.values(), panel], grace=26)
    return 0


def view(directory, port):
    if not (directory / "batch.json").is_file():
        raise SystemExit(f"batch.json belum ada dalam folder {directory}")
    environment = dict(os.environ, KY123_NAV_BATCH_DIR=str(directory.resolve()),
                       KY123_IMU_PANEL_PORT=str(port), KY123_IMU_FUSION_ONLY="0",
                       ROS_DOMAIN_ID="0", ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST")
    os.execve(WORLD_PLAN / "ros_stage3/run-imu-panel.sh",
              ["run-imu-panel.sh"], environment)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--list", action="store_true")
    parser.add_argument("--profile", type=Path, help="Profil eksperimen JSON untuk peta, spawn, dan skenario.")
    parser.add_argument("--view", type=Path, help="Buka kembali dashboard dari folder batch.")
    parser.add_argument("--goal", type=float, nargs=3, default=[1.5, 0, 0], metavar=("X", "Y", "YAW_RAD"))
    parser.add_argument("--variants", nargs="+", choices=VARIANTS)
    parser.add_argument("--jobs", type=int, default=5, help="Batas sesi aktif; 0 menjalankan semua varian paralel")
    parser.add_argument("--observe", type=int, default=0, metavar="SECONDS",
                        help="Tunggu sebelum goal dan setelah hasil agar GUI dapat diperiksa.")
    parser.add_argument("--show-self-returns", action="store_true", help="Sertakan pantulan model kursi pada GPU LiDAR untuk uji pembanding.")
    parser.add_argument("--seed", type=int, default=11, help="Seed Gazebo yang sama untuk semua varian")
    parser.add_argument("--domain", type=int, default=90)
    parser.add_argument("--port", type=int, default=8772)
    parser.add_argument("--timeout", type=float, default=55)
    parser.add_argument("--exit-when-done", action="store_true")
    parser.add_argument("--worker", type=Path, help=argparse.SUPPRESS)
    parser.add_argument("--variant", choices=VARIANTS, help=argparse.SUPPRESS)
    args = parser.parse_args()
    if args.view:
        view(args.view, args.port)
    if args.list:
        print(json.dumps({"available": VARIANTS, "pending": PENDING}, indent=2))
        return 0
    return worker(args) if args.worker else run(args)


if __name__ == "__main__":
    def interrupt(_sig, _frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, interrupt)
    signal.signal(signal.SIGINT, interrupt)
    raise SystemExit(main())
