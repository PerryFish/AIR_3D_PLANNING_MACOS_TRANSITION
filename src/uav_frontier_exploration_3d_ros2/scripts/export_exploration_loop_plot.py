#!/usr/bin/env python3
import csv
import json
import os
import signal
import socket
import subprocess
import sys
import time
from pathlib import Path

WORKSPACE = Path("/home/nuaa/ZHY/3DPlanner")
REPORT_DIR = WORKSPACE / "reports"
REPORT_PREFIX = os.environ.get("EXPLORATION_EXPORT_PREFIX", "exploration_loop")
COVERAGE_TARGET = float(os.environ.get("EXPLORATION_EXPORT_COVERAGE_TARGET", "0.75"))
MIN_COVERAGE_GROWTH = float(os.environ.get("EXPLORATION_EXPORT_MIN_COVERAGE_GROWTH", "0.25"))
MIN_GOALS = int(os.environ.get("EXPLORATION_EXPORT_MIN_GOALS", "3"))
MIN_TRAIL_LENGTH = float(os.environ.get("EXPLORATION_EXPORT_MIN_TRAIL_LENGTH", "4.0"))
EXPORT_TIMEOUT_SEC = float(os.environ.get("EXPLORATION_EXPORT_TIMEOUT_SEC", "90.0"))
LAUNCH_ARGS = os.environ.get(
    "EXPLORATION_EXPORT_LAUNCH_ARGS",
    "gui:=false rviz:=false coverage_target:=0.75 max_cycles:=20 max_runtime_sec:=180.0 "
    "sensor_range:=3.0 auto_exit:=true",
)
os.environ.setdefault("ROS_LOG_DIR", str(WORKSPACE / "logs" / "ros"))
os.environ.setdefault("MPLCONFIGDIR", str(WORKSPACE / "logs" / "matplotlib"))
(WORKSPACE / "logs" / "ros").mkdir(parents=True, exist_ok=True)
(WORKSPACE / "logs" / "matplotlib").mkdir(parents=True, exist_ok=True)

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path as NavPath
from rclpy.node import Node
from std_msgs.msg import String
from visualization_msgs.msg import MarkerArray


def choose_gazebo_master_uri():
    existing = os.environ.get("GAZEBO_MASTER_URI")
    if existing:
        return existing
    for port in (11355, 11357, 11358, 11359, 11360, 11361, 11362, 11363):
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
            sock.settimeout(0.1)
            if sock.connect_ex(("127.0.0.1", port)) != 0:
                return f"http://127.0.0.1:{port}"
    return "http://127.0.0.1:11355"


def extract_number(text, key, fallback=0.0):
    try:
        data = json.loads(text)
        return float(data.get(key, fallback))
    except Exception:
        return fallback


def path_rows(msg):
    return [
        {
            "index": i,
            "x": float(p.pose.position.x),
            "y": float(p.pose.position.y),
            "z": float(p.pose.position.z),
        }
        for i, p in enumerate(msg.poses)
    ]


def write_csv(path, rows, fields):
    with path.open("w", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


class ExplorationLoopExporter(Node):
    def __init__(self):
        super().__init__("exploration_loop_exporter")
        self.coverage = []
        self.goals = []
        self.uav_trail = []
        self.global_paths = []
        self.observed_points = []
        self.summary = {}
        self.start_time = time.monotonic()
        self.create_subscription(String, "/exploration_metrics", self.on_metrics, 10)
        self.create_subscription(String, "/exploration_summary", self.on_summary, 10)
        self.create_subscription(PoseStamped, "/exploration_goal", self.on_goal, 10)
        self.create_subscription(NavPath, "/uav_trail", self.on_trail, 10)
        self.create_subscription(NavPath, "/global_path", self.on_global_path, 10)
        self.create_subscription(MarkerArray, "/observed_map_markers", self.on_observed_markers, 10)

    def on_metrics(self, msg):
        t = time.monotonic() - self.start_time
        self.coverage.append({
            "time_sec": t,
            "coverage": extract_number(msg.data, "coverage"),
            "observed_voxels": extract_number(msg.data, "observed_voxels"),
            "free_voxels": extract_number(msg.data, "free_voxels"),
            "occupied_voxels": extract_number(msg.data, "occupied_voxels"),
            "unknown_voxels": extract_number(msg.data, "unknown_voxels"),
            "cycle_count": extract_number(msg.data, "cycle_count"),
            "distance_traveled": extract_number(msg.data, "distance_traveled"),
        })

    def on_summary(self, msg):
        try:
            self.summary = json.loads(msg.data)
        except Exception:
            pass

    def on_goal(self, msg):
        p = msg.pose.position
        if not self.goals or ((self.goals[-1]["x"] - p.x) ** 2 + (self.goals[-1]["y"] - p.y) ** 2) ** 0.5 > 0.8:
            self.goals.append({"index": len(self.goals), "x": p.x, "y": p.y, "z": p.z})

    def on_trail(self, msg):
        if msg.poses:
            self.uav_trail = path_rows(msg)

    def on_global_path(self, msg):
        if msg.poses:
            for row in path_rows(msg):
                row["path_index"] = len(self.global_paths)
                self.global_paths.append(row)

    def on_observed_markers(self, msg):
        rows = []
        for marker in msg.markers:
            for p in marker.points:
                rows.append({"x": p.x, "y": p.y, "z": p.z, "ns": marker.ns})
        if rows:
            self.observed_points = rows

    def ready(self):
        if len(self.coverage) < 5 or len(self.goals) < MIN_GOALS or len(self.uav_trail) < 20:
            return False
        start = self.coverage[0]["coverage"]
        final = max(row["coverage"] for row in self.coverage)
        return (
            final >= COVERAGE_TARGET and
            final - start >= MIN_COVERAGE_GROWTH and
            self.trail_length() >= MIN_TRAIL_LENGTH
        )

    def trail_length(self):
        length = 0.0
        for a, b in zip(self.uav_trail, self.uav_trail[1:]):
            dx = b["x"] - a["x"]
            dy = b["y"] - a["y"]
            dz = b["z"] - a["z"]
            length += (dx * dx + dy * dy + dz * dz) ** 0.5
        return length


def launch_loop():
    env = os.environ.copy()
    uri = choose_gazebo_master_uri()
    env["ROS_LOG_DIR"] = str(WORKSPACE / "logs" / "ros")
    env["HOME"] = str(WORKSPACE)
    env["GAZEBO_MASTER_URI"] = uri
    env["LIBGL_ALWAYS_SOFTWARE"] = "1"
    env.pop("DISPLAY", None)
    command = (
        "source /opt/ros/humble/setup.bash && "
        "source /home/nuaa/ZHY/3DPlanner/install/setup.bash && "
        "export ROS_LOG_DIR=/home/nuaa/ZHY/3DPlanner/logs/ros && "
        "export HOME=/home/nuaa/ZHY/3DPlanner && "
        f"export GAZEBO_MASTER_URI={uri} && "
        "export LIBGL_ALWAYS_SOFTWARE=1 && unset DISPLAY && "
        "ros2 launch uav_frontier_exploration_3d_ros2 gazebo_exploration_loop.launch.py "
        f"{LAUNCH_ARGS}"
    )
    return subprocess.Popen(
        ["bash", "-lc", command],
        cwd=str(WORKSPACE),
        env=env,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        start_new_session=True,
    )


def stop_process_tree(process):
    if process.poll() is not None:
        return
    os.killpg(process.pid, signal.SIGINT)
    try:
        process.wait(timeout=5)
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGTERM)
        process.wait(timeout=5)


def make_plots(node):
    fig, (ax_xy, ax_cov) = plt.subplots(1, 2, figsize=(13, 6))
    if node.observed_points:
      xs = [p["x"] for p in node.observed_points]
      ys = [p["y"] for p in node.observed_points]
      ax_xy.scatter(xs, ys, s=6, alpha=0.25, label="observed cells")
    if node.uav_trail:
      ax_xy.plot([p["x"] for p in node.uav_trail], [p["y"] for p in node.uav_trail], label="UAV trail")
    if node.goals:
      ax_xy.scatter([p["x"] for p in node.goals], [p["y"] for p in node.goals], marker="*", s=120, label="goals")
    ax_xy.set_title("Exploration Loop XY")
    ax_xy.set_xlabel("x [m]")
    ax_xy.set_ylabel("y [m]")
    ax_xy.axis("equal")
    ax_xy.grid(True)
    ax_xy.legend()

    ax_cov.plot([p["time_sec"] for p in node.coverage], [p["coverage"] for p in node.coverage], marker="o")
    ax_cov.set_title("Coverage Over Time")
    ax_cov.set_xlabel("time [s]")
    ax_cov.set_ylabel("coverage")
    ax_cov.grid(True)
    fig.tight_layout()
    fig.savefig(REPORT_DIR / f"{REPORT_PREFIX}_plot_xy.png", dpi=160)
    plt.close(fig)

    fig3d = plt.figure(figsize=(8, 6))
    ax = fig3d.add_subplot(111, projection="3d")
    if node.uav_trail:
      ax.plot([p["x"] for p in node.uav_trail], [p["y"] for p in node.uav_trail], [p["z"] for p in node.uav_trail], label="UAV trail")
    if node.goals:
      ax.scatter([p["x"] for p in node.goals], [p["y"] for p in node.goals], [p["z"] for p in node.goals], marker="*", s=100, label="goals")
    ax.set_title("Exploration Loop 3D")
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.set_zlabel("z [m]")
    ax.legend()
    fig3d.tight_layout()
    fig3d.savefig(REPORT_DIR / f"{REPORT_PREFIX}_plot_3d.png", dpi=160)
    plt.close(fig3d)


def main():
    REPORT_DIR.mkdir(parents=True, exist_ok=True)
    process = launch_loop()
    rclpy.init()
    node = ExplorationLoopExporter()
    deadline = time.monotonic() + EXPORT_TIMEOUT_SEC
    try:
        while time.monotonic() < deadline and not node.ready():
            rclpy.spin_once(node, timeout_sec=0.1)
        if not node.ready():
            print("ERROR: timed out waiting for exploration loop outputs", file=sys.stderr)
            return 2
        write_csv(REPORT_DIR / f"{REPORT_PREFIX}_coverage.csv", node.coverage, [
            "time_sec", "coverage", "observed_voxels", "free_voxels", "occupied_voxels",
            "unknown_voxels", "cycle_count", "distance_traveled"])
        write_csv(REPORT_DIR / f"{REPORT_PREFIX}_goals.csv", node.goals, ["index", "x", "y", "z"])
        write_csv(REPORT_DIR / f"{REPORT_PREFIX}_uav_trail.csv", node.uav_trail, ["index", "x", "y", "z"])
        write_csv(REPORT_DIR / f"{REPORT_PREFIX}_global_paths.csv", node.global_paths, ["path_index", "index", "x", "y", "z"])
        summary = {
            "coverage_start": node.coverage[0]["coverage"],
            "coverage_final": max(row["coverage"] for row in node.coverage),
            "cycle_count": int(max(row["cycle_count"] for row in node.coverage)),
            "goal_count": len(node.goals),
            "trail_points": len(node.uav_trail),
            "trail_length": node.trail_length(),
            "manager_summary": node.summary,
        }
        (REPORT_DIR / f"{REPORT_PREFIX}_summary.json").write_text(json.dumps(summary, indent=2))
        make_plots(node)
        if REPORT_PREFIX == "large_exploration_loop":
            print("EXPORT_EXPLORATION_LOOP_LARGE_PLOT_PASS")
        else:
            print("EXPORT_EXPLORATION_LOOP_PLOT_PASS")
        print(f"summary: {REPORT_DIR / f'{REPORT_PREFIX}_summary.json'}")
        print(f"plot_xy: {REPORT_DIR / f'{REPORT_PREFIX}_plot_xy.png'}")
        print(f"plot_3d: {REPORT_DIR / f'{REPORT_PREFIX}_plot_3d.png'}")
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()
        stop_process_tree(process)


if __name__ == "__main__":
    raise SystemExit(main())
