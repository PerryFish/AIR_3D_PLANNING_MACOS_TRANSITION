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


REPORT_DIR = WORKSPACE / "reports"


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


def pose_to_dict(pose):
    return {
        "x": float(pose.position.x),
        "y": float(pose.position.y),
        "z": float(pose.position.z),
        "qx": float(pose.orientation.x),
        "qy": float(pose.orientation.y),
        "qz": float(pose.orientation.z),
        "qw": float(pose.orientation.w),
    }


def path_to_rows(msg):
    return [
        {
            "index": index,
            "x": float(stamped.pose.position.x),
            "y": float(stamped.pose.position.y),
            "z": float(stamped.pose.position.z),
        }
        for index, stamped in enumerate(msg.poses)
    ]


def write_csv(path, rows, fieldnames):
    with path.open("w", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=fieldnames)
        writer.writeheader()
        for row in rows:
            writer.writerow(row)


class GazeboFollowPathExporter(Node):
    def __init__(self):
        super().__init__("gazebo_follow_path_exporter")
        self.global_path = None
        self.smoothed_path = None
        self.uav_trail = None
        self.gazebo_model_path = None
        self.waypoint = None
        self.goal = None

        self.create_subscription(NavPath, "/global_path", self.on_global_path, 10)
        self.create_subscription(NavPath, "/smoothed_path", self.on_smoothed_path, 10)
        self.create_subscription(NavPath, "/uav_trail", self.on_uav_trail, 10)
        self.create_subscription(NavPath, "/gazebo_model_path", self.on_gazebo_model_path, 10)
        self.create_subscription(PoseStamped, "/way_point", self.on_waypoint, 10)
        self.create_subscription(PoseStamped, "/exploration_goal", self.on_goal, 10)

    def on_global_path(self, msg):
        if msg.poses:
            self.global_path = path_to_rows(msg)

    def on_smoothed_path(self, msg):
        if msg.poses:
            self.smoothed_path = path_to_rows(msg)

    def on_uav_trail(self, msg):
        if msg.poses:
            self.uav_trail = path_to_rows(msg)

    def on_gazebo_model_path(self, msg):
        if msg.poses:
            self.gazebo_model_path = path_to_rows(msg)

    def on_waypoint(self, msg):
        self.waypoint = pose_to_dict(msg.pose)

    def on_goal(self, msg):
        self.goal = pose_to_dict(msg.pose)

    def ready(self):
        return all([
            self.global_path,
            self.smoothed_path,
            self.uav_trail,
            self.gazebo_model_path,
            len(self.uav_trail or []) >= 30,
            len(self.gazebo_model_path or []) >= 30,
            self.waypoint is not None,
            self.goal is not None,
        ])


def launch_follow_path():
    env = os.environ.copy()
    gazebo_master_uri = choose_gazebo_master_uri()
    env["ROS_LOG_DIR"] = str(WORKSPACE / "logs" / "ros")
    env["HOME"] = str(WORKSPACE)
    env["GAZEBO_MASTER_URI"] = gazebo_master_uri
    env["LIBGL_ALWAYS_SOFTWARE"] = "1"
    env.pop("DISPLAY", None)
    command = (
        "source /opt/ros/humble/setup.bash && "
        "source /home/nuaa/ZHY/3DPlanner/install/setup.bash && "
        "export ROS_LOG_DIR=/home/nuaa/ZHY/3DPlanner/logs/ros && "
        "export HOME=/home/nuaa/ZHY/3DPlanner && "
        f"export GAZEBO_MASTER_URI={gazebo_master_uri} && "
        "export LIBGL_ALWAYS_SOFTWARE=1 && "
        "unset DISPLAY && "
        "ros2 launch uav_frontier_exploration_3d_ros2 gazebo_frontier_smoke.launch.py "
        "gui:=false rviz:=false world_variant:=local_with_uav spawn_uav:=false "
        "follow_path:=true publish_fake_odom:=false monitor:=true"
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


def make_plot(global_path, smoothed_path, uav_trail, gazebo_model_path, waypoint, goal):
    fig = plt.figure(figsize=(12, 6))
    ax_xy = fig.add_subplot(1, 2, 1)
    ax_3d = fig.add_subplot(1, 2, 2, projection="3d")

    def coords(rows):
        return (
            [p["x"] for p in rows],
            [p["y"] for p in rows],
            [p["z"] for p in rows],
        )

    gx, gy, gz = coords(global_path)
    sx, sy, sz = coords(smoothed_path)
    tx, ty, tz = coords(uav_trail)
    mx, my, mz = coords(gazebo_model_path)
    start = uav_trail[0]

    ax_xy.plot(gx, gy, marker="o", label="global path")
    ax_xy.plot(sx, sy, marker="s", label="smoothed path")
    ax_xy.plot(tx, ty, marker=".", label="UAV trail")
    ax_xy.plot(mx, my, marker=".", label="Gazebo model path")
    ax_xy.scatter([start["x"]], [start["y"]], marker="x", s=100, label="start")
    ax_xy.scatter([waypoint["x"]], [waypoint["y"]], marker="^", s=100, label="waypoint")
    ax_xy.scatter([goal["x"]], [goal["y"]], marker="*", s=160, label="exploration goal")
    ax_xy.set_xlabel("x [m]")
    ax_xy.set_ylabel("y [m]")
    ax_xy.set_title("Gazebo Follow Path XY")
    ax_xy.grid(True)
    ax_xy.axis("equal")
    ax_xy.legend()

    ax_3d.plot(gx, gy, gz, marker="o", label="global path")
    ax_3d.plot(sx, sy, sz, marker="s", label="smoothed path")
    ax_3d.plot(tx, ty, tz, marker=".", label="UAV trail")
    ax_3d.plot(mx, my, mz, marker=".", label="Gazebo model path")
    ax_3d.scatter([start["x"]], [start["y"]], [start["z"]], marker="x", s=80, label="start")
    ax_3d.scatter([waypoint["x"]], [waypoint["y"]], [waypoint["z"]], marker="^", s=80, label="waypoint")
    ax_3d.scatter([goal["x"]], [goal["y"]], [goal["z"]], marker="*", s=140, label="exploration goal")
    ax_3d.set_xlabel("x [m]")
    ax_3d.set_ylabel("y [m]")
    ax_3d.set_zlabel("z [m]")
    ax_3d.set_title("Gazebo Follow Path 3D")
    ax_3d.legend()

    fig.tight_layout()
    fig.savefig(REPORT_DIR / "gazebo_follow_path_plot.png", dpi=160)
    fig.savefig(REPORT_DIR / "gazebo_model_path_plot.png", dpi=160)
    plt.close(fig)


def main():
    REPORT_DIR.mkdir(parents=True, exist_ok=True)
    process = launch_follow_path()

    rclpy.init()
    node = GazeboFollowPathExporter()
    deadline = time.monotonic() + 30.0
    try:
        while time.monotonic() < deadline and not node.ready():
            rclpy.spin_once(node, timeout_sec=0.1)
        if not node.ready():
            print("ERROR: timed out waiting for gazebo follow-path outputs", file=sys.stderr)
            return 2

        write_csv(REPORT_DIR / "gazebo_global_path.csv", node.global_path, ["index", "x", "y", "z"])
        write_csv(REPORT_DIR / "gazebo_smoothed_path.csv", node.smoothed_path, ["index", "x", "y", "z"])
        write_csv(REPORT_DIR / "gazebo_uav_trail.csv", node.uav_trail, ["index", "x", "y", "z"])
        write_csv(REPORT_DIR / "gazebo_model_path.csv", node.gazebo_model_path, ["index", "x", "y", "z"])

        summary = {
            "global_path_points": len(node.global_path),
            "smoothed_path_points": len(node.smoothed_path),
            "uav_trail_points": len(node.uav_trail),
            "gazebo_model_path_points": len(node.gazebo_model_path),
            "start": node.uav_trail[0],
            "last_trail_pose": node.uav_trail[-1],
            "last_gazebo_model_pose": node.gazebo_model_path[-1],
            "waypoint": node.waypoint,
            "exploration_goal": node.goal,
        }
        (REPORT_DIR / "gazebo_follow_path_summary.json").write_text(json.dumps(summary, indent=2))
        make_plot(
            node.global_path, node.smoothed_path, node.uav_trail, node.gazebo_model_path,
            node.waypoint, node.goal)

        print("EXPORT_GAZEBO_FOLLOW_PATH_PLOT_PASS")
        print(f"global_path: {REPORT_DIR / 'gazebo_global_path.csv'}")
        print(f"smoothed_path: {REPORT_DIR / 'gazebo_smoothed_path.csv'}")
        print(f"uav_trail: {REPORT_DIR / 'gazebo_uav_trail.csv'}")
        print(f"gazebo_model_path: {REPORT_DIR / 'gazebo_model_path.csv'}")
        print(f"summary: {REPORT_DIR / 'gazebo_follow_path_summary.json'}")
        print(f"plot: {REPORT_DIR / 'gazebo_follow_path_plot.png'}")
        print(f"model_plot: {REPORT_DIR / 'gazebo_model_path_plot.png'}")
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()
        stop_process_tree(process)
        if process.stdout:
            process.stdout.close()


if __name__ == "__main__":
    raise SystemExit(main())
