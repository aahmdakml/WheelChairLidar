#!/usr/bin/env python3
"""Interactive KY123 control through Gazebo Transport."""

import os
import select
import shutil
import subprocess
import sys
import termios
import time
import tty

TOPIC = "/wheelchair/cmd_vel"
KEYS = {
    "i": (1, 0), ",": (-1, 0),
    "j": (0, 1), "l": (0, -1),
    "u": (1, 1), "o": (1, -1),
    "m": (-1, -1), ".": (-1, 1),
    "k": (0, 0), " ": (0, 0),
}


def publish(process, linear, angular):
    if process.poll() is not None:
        raise RuntimeError("Publisher Gazebo berhenti; jalankan ulang drive-keyboard.sh")
    process.stdin.write(f"{linear:.6f} {angular:.6f}\n")
    process.stdin.flush()


def main():
    if not sys.stdin.isatty():
        raise SystemExit("Jalankan di terminal interaktif.")
    if not shutil.which("gz"):
        raise SystemExit("Perintah gz tidak ditemukan; jalankan drive-keyboard.sh.")
    result = subprocess.run(["gz", "topic", "-l"], capture_output=True,
                            text=True, timeout=6, check=False)
    if result.returncode or TOPIC not in result.stdout.splitlines():
        raise SystemExit("Topik /wheelchair/cmd_vel tidak ada. Buka world KY123 "
                         "di Gazebo dan klik Play terlebih dahulu.")
    state = subprocess.run(["gz", "model", "-m", "mysella_ky123", "-p"],
                           capture_output=True, text=True, timeout=6,
                           check=False)
    if state.returncode or "Name: mysella_ky123" not in state.stdout:
        raise SystemExit("Model mysella_ky123 tidak ditemukan di sesi Gazebo "
                         f"partition={os.environ.get('GZ_PARTITION', '<default>')}. "
                         "Jalankan ulang run-with-ky123.sh terlebih dahulu.")

    process = subprocess.Popen(
        [os.environ["TOWER2_KEYBOARD_PUBLISHER"]], stdin=subprocess.PIPE,
        stdout=subprocess.PIPE, text=True, bufsize=1,
    )
    ready, _, _ = select.select([process.stdout], [], [], 6)
    if not ready or process.stdout.readline().strip() != "READY":
        process.terminate()
        raise SystemExit("Publisher Gazebo tidak siap; periksa Gazebo dan coba lagi.")

    input_fd = sys.stdin.fileno()
    old_settings = termios.tcgetattr(input_fd)
    speed, turn = 0.25, 0.5
    linear, angular = 0, 0
    last_send = 0.0
    print("i maju | , mundur | j/l putar | k/spasi berhenti | "
          "q/z ubah laju | Ctrl+C keluar", flush=True)
    print(f"Kontrol Gazebo aktif pada {os.ttyname(input_fd)} "
          f"(partition={os.environ.get('GZ_PARTITION', '<default>')}); "
          "klik panel ini lalu tekan i.", flush=True)
    try:
        tty.setraw(input_fd)
        while True:
            ready, _, _ = select.select([input_fd], [], [], 0.2)
            changed = False
            if ready:
                key = os.read(input_fd, 1).decode("utf-8", errors="ignore")
                if key == "\x03":
                    break
                if key in KEYS:
                    linear, angular = KEYS[key]
                    changed = True
                    print(f"\r\nTombol {key!r} diterima → "
                          f"linear={linear * speed:.2f} m/s, "
                          f"angular={angular * turn:.2f} rad/s", flush=True)
                elif key == "q":
                    speed, turn = min(speed * 1.1, 1.0), min(turn * 1.1, 1.5)
                    changed = True
                    print(f"\r\nLaju: {speed:.2f} m/s, putar: {turn:.2f} rad/s", flush=True)
                elif key == "z":
                    speed, turn = max(speed / 1.1, 0.05), max(turn / 1.1, 0.1)
                    changed = True
                    print(f"\r\nLaju: {speed:.2f} m/s, putar: {turn:.2f} rad/s", flush=True)
            now = time.monotonic()
            if changed or ((linear or angular) and now - last_send >= 0.5):
                publish(process, linear * speed, angular * turn)
                last_send = now
    finally:
        try:
            if process.poll() is None:
                publish(process, 0.0, 0.0)
                process.stdin.close()
                process.wait(timeout=2)
        finally:
            termios.tcsetattr(input_fd, termios.TCSADRAIN, old_settings)


if __name__ == "__main__":
    main()
