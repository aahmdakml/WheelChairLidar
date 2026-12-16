#!/usr/bin/env python3
"""Compare one recorded Nav2 goal with SLAM and simulator poses at trial end."""

import argparse
import json
import math
from pathlib import Path

from action_msgs.msg import GoalStatus, GoalStatusArray
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav2_msgs.action import NavigateToPose
from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageFilter, StorageOptions
from tf2_msgs.msg import TFMessage


ROOT = Path(__file__).resolve().parents[3]
OUTPUT = ROOT / "outputs/tower2_world_v2"
GOAL = "/navigate_to_pose/_action/send_goal/_service_event"
STATUS = "/navigate_to_pose/_action/status"
TYPES = {
    GOAL: NavigateToPose.Impl.SendGoalService.Event,
    STATUS: GoalStatusArray,
    "/pose": PoseWithCovarianceStamped,
    "/gazebo/ky123_pose": TFMessage,
    "/cmd_vel": Twist,
}


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def report(label, target, xy, heading):
    dx = xy[0] - target.position.x
    dy = xy[1] - target.position.y
    dyaw = math.degrees(math.remainder(heading - yaw(target.orientation), 2 * math.pi))
    print(f"{label:12} x={xy[0]:.3f} y={xy[1]:.3f} m | "
          f"dx={dx:+.3f} dy={dy:+.3f} m | jarak={math.hypot(dx, dy):.3f} m | yaw={dyaw:+.1f}°")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag", help="Nama trial atau path folder bag.")
    args = parser.parse_args()
    bag = Path(args.bag) if "/" in args.bag else OUTPUT / "bags" / args.bag
    if not (bag / "metadata.yaml").is_file():
        parser.error(f"Folder rosbag belum lengkap: {bag}")

    reader = SequentialReader()
    reader.open(StorageOptions(uri=str(bag)), ConverterOptions("", ""))
    reader.set_filter(StorageFilter(topics=list(TYPES)))
    targets, status = {}, {}
    poses, truth, twists = [], [], []
    while reader.has_next():
        topic, raw, logged_at, *_ = reader.read_next_ext()
        if topic not in TYPES:
            continue
        msg = deserialize_message(raw, TYPES[topic])
        if topic == GOAL:
            for request in msg.request:
                targets.setdefault(bytes(request.goal_id.uuid), request.goal.pose)
        elif topic == STATUS:
            for entry in msg.status_list:
                status[bytes(entry.goal_info.goal_id.uuid)] = (entry.status, logged_at)
        elif topic == "/pose" and msg.header.frame_id == "map":
            poses.append((logged_at, msg.pose.pose))
        elif topic == "/gazebo/ky123_pose":
            for transform in msg.transforms:
                if transform.child_frame_id == "mysella_ky123":
                    truth.append((logged_at, transform.transform))
        elif topic == "/cmd_vel":
            twists.append((logged_at, msg.linear.x, msg.angular.z))

    if len(targets) != 1:
        parser.error(f"Butuh satu target terekam, ditemukan {len(targets)}. Mulai rekam sebelum menekan Nav2 Goal.")
    goal_id, goal = next(iter(targets.items()))
    if goal.header.frame_id != "map":
        parser.error(f"Target memakai frame {goal.header.frame_id}, diperlukan map.")
    result, result_time = status.get(goal_id, (None, None))
    if result != GoalStatus.STATUS_SUCCEEDED:
        parser.error(f"Goal belum berstatus Succeeded di bag (kode: {result}).")
    if not poses or not truth or not twists:
        parser.error("Bag harus berisi /pose, /gazebo/ky123_pose, dan /cmd_vel.")

    stop = next((row for row in reversed(twists)
                 if abs(row[1]) < 1e-3 and abs(row[2]) < 1e-3), None)
    if stop is None or stop != twists[-1] or stop[0] < result_time - 1_000_000_000:
        parser.error("Perintah nol di akhir goal belum terekam dengan jelas.")
    if truth[-1][0] - result_time < 1_000_000_000:
        parser.error("Simpan setelah minimal satu detik data pose Gazebo terekam sesudah goal berhasil.")

    # This baseline was built with map (0,0,0) at the configured Gazebo spawn.
    manifest = json.loads((OUTPUT / "ky123_in_tower2.json").read_text())
    x0, y0, _, _, _, heading0 = manifest["spawn_pose_xyz_rpy_m_rad"]
    world = truth[-1][1]
    dx, dy = world.translation.x - x0, world.translation.y - y0
    c, s = math.cos(heading0), math.sin(heading0)
    actual = (c * dx + s * dy, -s * dx + c * dy)
    slam_time, slam = poses[-1]
    print(f"Target map   x={goal.pose.position.x:.3f} y={goal.pose.position.y:.3f} m | "
          f"yaw={math.degrees(yaw(goal.pose.orientation)):.1f}°")
    report("SLAM /pose", goal.pose, (slam.position.x, slam.position.y), yaw(slam.orientation))
    report("Gazebo", goal.pose, actual, yaw(world.rotation) - heading0)
    print(f"Pesan /pose terakhir: {(slam_time-result_time)/1e9:+.2f} s dari status Succeeded.")
    print("Konversi world → map menggunakan spawn simulasi pada peta baseline KY123.")


if __name__ == "__main__":
    main()
