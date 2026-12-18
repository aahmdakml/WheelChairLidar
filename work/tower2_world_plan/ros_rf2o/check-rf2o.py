#!/usr/bin/env python3
"""Measure scan and RF2O continuity using message timestamps."""
import argparse
import math
import statistics
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


def stamp_ns(msg):
    return msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec


def timing(stamps):
    gaps = [(b - a) / 1e9 for a, b in zip(stamps, stamps[1:])]
    median = statistics.median(gaps) if gaps else 0.0
    return (1 / median if median > 0 else 0.0,
            max(gaps, default=0.0),
            sum(gap <= 0 for gap in gaps))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", type=float, default=60, help="Durasi dalam waktu simulasi.")
    parser.add_argument("--idle-timeout", type=float, default=30,
                        help="Batas menunggu scan dalam waktu nyata.")
    args = parser.parse_args()
    if not all(math.isfinite(v) and v > 0 for v in (args.seconds, args.idle_timeout)):
        parser.error("Durasi harus positif dan finite.")

    scans, poses, odom_stamps = [], [], []
    scan_frames, odom_frames = set(), set()
    invalid_odom = 0
    last_scan_wall = time.monotonic()

    def on_scan(msg):
        nonlocal last_scan_wall
        last_scan_wall = time.monotonic()
        scans.append(stamp_ns(msg))
        scan_frames.add(msg.header.frame_id)

    def on_odom(msg):
        nonlocal invalid_odom
        stamp = stamp_ns(msg)
        odom_stamps.append(stamp)
        odom_frames.add((msg.header.frame_id, msg.child_frame_id))
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        v, w = msg.twist.twist.linear, msg.twist.twist.angular
        values = (p.x, p.y, p.z, q.x, q.y, q.z, q.w, v.x, v.y, v.z, w.x, w.y, w.z)
        if not all(map(math.isfinite, values)) or not math.isclose(
            math.hypot(q.x, q.y, q.z, q.w), 1.0, abs_tol=0.001
        ):
            invalid_odom += 1
            return
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
        poses.append((stamp, p.x, p.y, yaw))

    rclpy.init()
    node = rclpy.create_node("ky123_rf2o_check")
    node.create_subscription(LaserScan, "/scan", on_scan, qos_profile_sensor_data)
    node.create_subscription(Odometry, "/odom_rf2o", on_odom, 100)
    print("Menunggu /scan dan /odom_rf2o. Mulai replay bila masih jeda.", flush=True)
    try:
        while rclpy.ok() and time.monotonic() - last_scan_wall < args.idle_timeout:
            rclpy.spin_once(node, timeout_sec=0.2)
            if scans and scans[-1] - scans[0] >= args.seconds * 1e9:
                # Allow odometry for the last received scan to arrive.
                deadline = time.monotonic() + 0.5
                while rclpy.ok() and time.monotonic() < deadline:
                    rclpy.spin_once(node, timeout_sec=0.05)
                break
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

    if not scans:
        print("GAGAL · /scan kosong.")
        return 1
    matched_odom = set(odom_stamps) & set(scans)
    span = (scans[-1] - scans[0]) / 1e9
    scan_hz, scan_gap, scan_nonmonotonic = timing(scans)
    odom_hz, odom_gap, odom_nonmonotonic = timing(odom_stamps)
    steps = [math.hypot(b[1] - a[1], b[2] - a[2]) for a, b in zip(poses, poses[1:])]
    print(f"/scan · {len(scans)} pesan · {span:.2f} s · median {scan_hz:.2f} Hz · gap maks {scan_gap:.3f} s")
    print(f"/odom_rf2o · {len(odom_stamps)} pesan · median {odom_hz:.2f} Hz · gap maks {odom_gap:.3f} s")
    print(f"Frame · scan {sorted(scan_frames)} · odom {sorted(odom_frames)}")
    print(f"Stamp odom cocok dengan scan · {len(matched_odom)}/{len(odom_stamps)}")
    jump = max(steps, default=0.0)
    print(f"Odometri invalid {invalid_odom} · langkah XY maks {jump:.4f} m")
    if len(poses) > 1:
        first, final = poses[0], poses[-1]
        print(f"Jarak lintasan estimasi · {sum(steps):.3f} m")
        print(f"Posisi akhir · x={final[1]:.3f} m · y={final[2]:.3f} m · yaw={math.degrees(final[3]):.2f}°")
        early_poses = [p for p in poses if p[0] - first[0] <= 10e9]
        if len(early_poses) > 1:
            early_span = (early_poses[-1][0] - first[0]) / 1e9
            early_drift = max(math.hypot(p[1] - first[1], p[2] - first[2]) for p in early_poses)
            print(f"{early_span:.2f} s awal · simpangan XY maks {early_drift:.4f} m")

    passed = (
        span >= args.seconds and scan_hz >= 4 and scan_gap <= 0.5
        and odom_hz >= 4 and odom_gap <= 0.5
        and scan_frames == {"lidar_link"} and odom_frames == {("odom", "base_link")}
        and len(matched_odom) == len(odom_stamps)
        and not (invalid_odom or scan_nonmonotonic or odom_nonmonotonic) and jump <= 0.5
    )
    print("LULUS kontinuitas" if passed else "GAGAL atau sampel belum cukup untuk cek kontinuitas")
    return 0 if passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
