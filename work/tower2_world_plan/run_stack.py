#!/usr/bin/env python3
"""Start one fresh KY123 Gazebo/ROS/SLAM session and stop it as a unit."""

from __future__ import annotations

import argparse
from datetime import datetime
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time


HERE = Path(__file__).resolve().parent
PROJECT = HERE.parents[1]
WORLD_SERVICE = "/world/tower2_floor2_v2_with_ky123/control"


def capture(command: list[str], timeout: float = 5,
            env: dict | None = None) -> tuple[int, str]:
    try:
        result = subprocess.run(command, capture_output=True, text=True,
                                timeout=timeout, check=False, env=env)
        return result.returncode, result.stdout + result.stderr
    except subprocess.TimeoutExpired as error:
        stdout = error.stdout or b""
        stderr = error.stderr or b""
        if isinstance(stdout, bytes):
            stdout = stdout.decode(errors="replace")
        if isinstance(stderr, bytes):
            stderr = stderr.decode(errors="replace")
        return 124, stdout + stderr


def digest(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def log_tail(path: Path, lines: int = 22) -> str:
    if not path.exists():
        return "(log belum dibuat)"
    return "".join(path.read_text(errors="replace").splitlines(keepends=True)[-lines:])


class Stack:
    def __init__(self, log_dir: Path, debug: bool, environment: dict):
        self.log_dir = log_dir
        self.debug = debug
        self.environment = environment
        self.processes: dict[str, subprocess.Popen] = {}
        self.log_files = {}

    def start(self, name: str, command: list[str], *, env: dict | None = None,
              interactive: bool = False) -> None:
        print(f"[start] {name}: {' '.join(command)}", flush=True)
        if interactive:
            process = subprocess.Popen(command, env=env)
        else:
            handle = (self.log_dir / f"{name}.log").open("w")
            self.log_files[name] = handle
            process = subprocess.Popen(command, env=env, stdout=handle,
                                       stderr=subprocess.STDOUT,
                                       start_new_session=True)
        self.processes[name] = process

    def check_alive(self) -> None:
        for name, process in self.processes.items():
            code = process.poll()
            if code is not None:
                raise RuntimeError(f"{name} berhenti (exit {code}).")

    def wait_for(self, label: str, command: list[str], expected: str,
                 deadline_seconds: int) -> None:
        print(f"[cek] {label}...", flush=True)
        deadline = time.monotonic() + deadline_seconds
        last_output = ""
        while time.monotonic() < deadline:
            self.check_alive()
            code, output = capture(command, timeout=5)
            last_output = output.strip()
            if code == 0 and expected in output:
                print(f"[OK]  {label}", flush=True)
                return
            if self.debug and last_output:
                print(f"       {last_output.splitlines()[-1]}", flush=True)
            time.sleep(1)
        raise RuntimeError(f"Timeout menunggu {label}. Respons terakhir: {last_output[:300]}")

    def wait_for_tf(self, deadline_seconds: int = 90) -> None:
        print("[cek] TF map → base_link...", flush=True)
        deadline = time.monotonic() + deadline_seconds
        while time.monotonic() < deadline:
            self.check_alive()
            _, output = capture(["ros2", "run", "tf2_ros", "tf2_echo",
                                 "map", "base_link", "--ros-args", "-p",
                                 "use_sim_time:=true"], timeout=5)
            if "Translation:" in output:
                print("[OK]  TF map → base_link", flush=True)
                return
            if self.debug and output.strip():
                print(f"       {output.strip().splitlines()[-1]}", flush=True)
            time.sleep(1)
        raise RuntimeError("TF map → base_link tidak tersedia; periksa log SLAM dan tahap 1.")

    def stop(self) -> None:
        # Keyboard keeps the terminal in raw mode; give it time to restore it.
        keyboard = self.processes.get("keyboard")
        if keyboard and keyboard.poll() is None:
            keyboard.send_signal(signal.SIGINT)
            try:
                keyboard.wait(timeout=3)
            except subprocess.TimeoutExpired:
                keyboard.terminate()
        if "gazebo" in self.processes:
            capture(["gz", "service", "-s", "/server_control",
                     "--reqtype", "gz.msgs.ServerControl", "--reptype",
                     "gz.msgs.Boolean", "--req", "stop: true", "--timeout",
                     "1000"], timeout=3, env=self.environment)
        for name in ("rviz", "slam", "bridge_tf", "gazebo"):
            process = self.processes.get(name)
            if process and process.poll() is None:
                os.killpg(process.pid, signal.SIGTERM)
        for name in ("rviz", "slam", "bridge_tf", "gazebo"):
            process = self.processes.get(name)
            if process and process.poll() is None:
                try:
                    process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait(timeout=2)
        for handle in self.log_files.values():
            handle.close()


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--debug", action="store_true",
                        help="Tampilkan respons pemeriksaan dan ekor log jika gagal")
    parser.add_argument("--dry-run", action="store_true",
                        help="Tampilkan perintah tanpa menjalankan simulasi")
    parser.add_argument("--no-rviz", action="store_true",
                        help="Jalankan tanpa RViz untuk mengisolasi masalah tampilan")
    parser.add_argument("--headless", action="store_true",
                        help="Jalankan server Gazebo tanpa jendela GUI")
    parser.add_argument("--no-keyboard", action="store_true",
                        help="Jalankan tanpa kontrol keyboard interaktif")
    parser.add_argument("--software-rviz", action="store_true",
                        help="Paksa renderer perangkat lunak khusus RViz")
    parser.add_argument("--slam-params", type=Path,
                        default=HERE / "ros_stage2/slam_params.yaml",
                        help="File parameter SLAM alternatif untuk percobaan")
    parser.add_argument("--log-root", type=Path, default=HERE / "logs",
                        help="Induk folder log tiap percobaan")
    args = parser.parse_args()
    slam_params = args.slam_params.expanduser().resolve()
    if not slam_params.is_file():
        parser.error(f"File parameter SLAM tidak ditemukan: {slam_params}")
    if not args.no_keyboard and not sys.stdin.isatty() and not args.dry_run:
        parser.error("Kontrol keyboard perlu terminal interaktif; gunakan --no-keyboard untuk debug noninteraktif")

    rviz_command = [str(HERE / "run-rviz.sh")]
    commands = {
        "gazebo": [str(HERE / "run-with-ky123.sh"), "-r"],
        "bridge_tf": [str(HERE / "ros_stage1/run-ros-stage1.sh")],
        "slam": [str(HERE / "ros_stage2/run-slam.sh"), str(slam_params)],
        "rviz": rviz_command,
        "keyboard": [str(HERE / "drive-keyboard.sh")],
    }
    if args.headless:
        commands["gazebo"] += ["-s", "--headless-rendering"]
    if args.dry_run:
        for name, command in commands.items():
            if (name == "rviz" and args.no_rviz) or (name == "keyboard" and args.no_keyboard):
                continue
            print(f"{name:10s} {' '.join(command)}")
        return 0

    environment = os.environ.copy()
    environment.setdefault("GZ_PARTITION", "tower2_ky123")
    os.environ["GZ_PARTITION"] = environment["GZ_PARTITION"]
    code, services = capture(["gz", "service", "-l"], timeout=6)
    if code != 0:
        raise RuntimeError("Tidak bisa memeriksa layanan Gazebo. Pastikan ROS/Gazebo terpasang.")
    if WORLD_SERVICE in services.splitlines():
        raise RuntimeError("World KY123 sudah berjalan. Tutup sesi lama sebelum memulai sesi baru.")
    code, nodes = capture(["ros2", "node", "list"], timeout=8)
    if code == 0 and any(node in nodes.splitlines() for node in
                         ("/slam_toolbox", "/ky123_odom_tf")):
        raise RuntimeError("Node ROS KY123 lama masih aktif. Hentikan tahap 1 dan SLAM sebelumnya.")

    log_dir = args.log_root.expanduser().resolve() / (datetime.now().strftime("%Y%m%d-%H%M%S") + f"-{os.getpid()}")
    log_dir.mkdir(parents=True)
    environment["ROS_LOG_DIR"] = str(log_dir / "ros")
    (log_dir / "ros").mkdir()
    # Health-check ros2 commands run in this process and need the same log path.
    os.environ["ROS_LOG_DIR"] = environment["ROS_LOG_DIR"]
    source_model = PROJECT / "WheelChairSimul/wheelchair_simul/models/mysella_ky123/model.sdf"
    (log_dir / "run.json").write_text(json.dumps({
        "started_at": datetime.now().isoformat(timespec="seconds"),
        "project": str(PROJECT),
        "gazebo_partition": environment["GZ_PARTITION"],
        "slam_params": str(slam_params),
        "slam_params_sha256": digest(slam_params),
        "model_sha256": digest(source_model),
        "options": vars(args) | {"slam_params": str(slam_params),
                                   "log_root": str(args.log_root)},
    }, indent=2) + "\n")
    stack = Stack(log_dir, args.debug, environment)
    print(f"Log sesi: {log_dir}", flush=True)
    try:
        stack.start("gazebo", commands["gazebo"], env=environment)
        stack.wait_for("world Gazebo", ["gz", "service", "-l"], WORLD_SERVICE, 90)
        stack.start("bridge_tf", commands["bridge_tf"], env=environment)
        stack.wait_for("/clock ROS", ["ros2", "topic", "echo", "/clock", "--once", "--field", "clock"], "sec:", 45)
        stack.wait_for("/odom ROS", ["ros2", "topic", "echo", "/odom", "--once", "--field", "child_frame_id"], "base_link", 45)
        stack.wait_for("/scan ROS", ["ros2", "topic", "echo", "/scan", "--once", "--qos-reliability", "best_effort", "--field", "header"], "lidar_link", 90)
        stack.start("slam", commands["slam"], env=environment)
        stack.wait_for("SLAM aktif", ["ros2", "lifecycle", "get", "/slam_toolbox"], "active", 60)
        stack.wait_for("/map ROS", ["ros2", "topic", "echo", "/map", "--once", "--field", "info"], "resolution:", 90)
        stack.wait_for_tf()
        if not args.no_rviz:
            rviz_env = environment.copy()
            if args.software_rviz:
                rviz_env["LIBGL_ALWAYS_SOFTWARE"] = "1"
            stack.start("rviz", commands["rviz"], env=rviz_env)
            time.sleep(3)
            stack.check_alive()
        if not args.no_keyboard:
            stack.start("keyboard", commands["keyboard"], env=environment, interactive=True)
        print("Sesi siap. RViz boleh ditutup; Ctrl+C atau keluar dari kontrol keyboard menghentikan sesi.", flush=True)
        rviz_closed = False
        while True:
            for name, process in stack.processes.items():
                code = process.poll()
                if code is None:
                    continue
                if name == "rviz":
                    if not rviz_closed:
                        print(f"RViz ditutup (exit {code}); Gazebo, ROS bridge, dan SLAM tetap berjalan. "
                              f"Buka lagi dengan {HERE / 'run-rviz.sh'}", flush=True)
                        rviz_closed = True
                    continue
                if name == "keyboard" and code == 0:
                    print("Kontrol keyboard selesai; menghentikan sesi.", flush=True)
                    return 0
                raise RuntimeError(f"{name} berhenti (exit {code}).")
            time.sleep(0.25)
    except KeyboardInterrupt:
        print("\nMenghentikan sesi...", flush=True)
        return 0
    except Exception as error:
        print(f"[GAGAL] {error}", file=sys.stderr, flush=True)
        for name in ("gazebo", "bridge_tf", "slam", "rviz"):
            if name in stack.processes:
                print(f"--- {name}.log ---\n{log_tail(log_dir / f'{name}.log')}",
                      file=sys.stderr)
        return 1
    finally:
        stack.stop()


if __name__ == "__main__":
    def stop_on_term(_signum, _frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, stop_on_term)
    try:
        sys.exit(main())
    except Exception as error:
        print(f"[GAGAL] {error}", file=sys.stderr)
        sys.exit(1)
