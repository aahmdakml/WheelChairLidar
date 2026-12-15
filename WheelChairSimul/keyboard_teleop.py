#!/usr/bin/env python3
"""Simple, visible keyboard control for the simulated wheelchair."""

import os
import select
import sys
import termios
import tty

import rclpy
from geometry_msgs.msg import Twist


KEYS = {
    "i": (1, 0),
    ",": (-1, 0),
    "j": (0, 1),
    "l": (0, -1),
    "u": (1, 1),
    "o": (1, -1),
    "m": (-1, -1),
    ".": (-1, 1),
    "k": (0, 0),
    " ": (0, 0),
}


def main():
    if not sys.stdin.isatty():
        raise SystemExit("Jalankan di panel terminal interaktif.")

    rclpy.init()
    node = rclpy.create_node("wheelchair_keyboard")
    publisher = node.create_publisher(Twist, "/wheelchair/cmd_vel", 10)
    input_fd = sys.stdin.fileno()
    old_settings = termios.tcgetattr(input_fd)
    speed, turn = 0.25, 0.5
    linear, angular = 0, 0
    print("i maju | , mundur | j/l putar | k/spasi berhenti | q/z ubah laju | Ctrl+C keluar", flush=True)
    print("Setiap tombol yang diterima akan tampil di bawah. Tekan k untuk berhenti.", flush=True)
    print(f"Input keyboard aktif pada terminal {os.ttyname(input_fd)}; klik panel ini lalu tekan i.", flush=True)

    try:
        tty.setraw(input_fd)
        while rclpy.ok():
            ready, _, _ = select.select([input_fd], [], [], 0.1)
            if ready:
                key = os.read(input_fd, 1).decode("utf-8", errors="ignore")
                if key == "\x03":
                    break
                if key in KEYS:
                    linear, angular = KEYS[key]
                    print(f"Tombol {key!r} diterima → linear={linear * speed:.2f} m/s, angular={angular * turn:.2f} rad/s", flush=True)
                elif key == "q":
                    speed, turn = min(speed * 1.1, 1.0), min(turn * 1.1, 1.5)
                    print(f"Laju: {speed:.2f} m/s, putar: {turn:.2f} rad/s", flush=True)
                elif key == "z":
                    speed, turn = max(speed / 1.1, 0.05), max(turn / 1.1, 0.1)
                    print(f"Laju: {speed:.2f} m/s, putar: {turn:.2f} rad/s", flush=True)

            msg = Twist()
            msg.linear.x = linear * speed
            msg.angular.z = angular * turn
            publisher.publish(msg)
    finally:
        publisher.publish(Twist())
        termios.tcsetattr(input_fd, termios.TCSADRAIN, old_settings)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
