#!/usr/bin/env python3
import csv
import json
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import rclpy
import yaml
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path as NavPath
from rclpy.node import Node


WORKSPACE = Path("/home/nuaa/ZHY/3DPlanner")
REPORT_DIR = WORKSPACE / "reports"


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
    rows = []
    for index, stamped in enumerate(msg.poses):
        rows.append({
            "index": index,
            "x": float(stamped.pose.position.x),
            "y": float(stamped.pose.position.y),
            "z": float(stamped.pose.position.z),
        })
    return rows


def write_csv(path, rows, fieldnames):
    with path.open("w", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=fieldnames)
        writer.writeheader()
        for row in rows:
            writer.writerow(row)


class SmokePlotExporter(Node):
    def __init__(self):
        super().__init__("smoke_plot_exporter")
        self.global_path = None
        self.smoothed_path = None
        self.waypoint = None
        self.goal = None
        self.odom = None

        self.create_subscription(NavPath, "/global_path", self.on_global_path, 10)
        self.create_subscription(NavPath, "/smoothed_path", self.on_smoothed_path, 10)
        self.create_subscription(PoseStamped, "/way_point", self.on_waypoint, 10)
        self.create_subscription(PoseStamped, "/exploration_goal", self.on_goal, 10)
        self.create_subscription(Odometry, "/odom", self.on_odom, 10)

    def on_global_path(self, msg):
        if msg.poses:
            self.global_path = path_to_rows(msg)

    def on_smoothed_path(self, msg):
        if msg.poses:
            self.smoothed_path = path_to_rows(msg)

    def on_waypoint(self, msg):
        self.waypoint = pose_to_dict(msg.pose)

    def on_goal(self, msg):
        self.goal = pose_to_dict(msg.pose)

    def on_odom(self, msg):
        self.odom = pose_to_dict(msg.pose.pose)

    def ready(self):
        return all([
            self.global_path,
            self.smoothed_path,
            self.waypoint is not None,
            self.goal is not None,
        ])


def launch_smoke_test():
    env = os.environ.copy()
    env["ROS_LOG_DIR"] = str(WORKSPACE / "logs" / "ros")
    command = (
        "source /opt/ros/humble/setup.bash && "
        "source /home/nuaa/ZHY/3DPlanner/install/setup.bash && "
        "export ROS_LOG_DIR=/home/nuaa/ZHY/3DPlanner/logs/ros && "
        "ros2 launch uav_frontier_exploration_3d_ros2 smoke_test_frontier_explorer.launch.py"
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


def make_plot(global_path, smoothed_path, waypoint, goal, start):
    fig = plt.figure(figsize=(12, 6))

    ax_xy = fig.add_subplot(1, 2, 1)
    ax_3d = fig.add_subplot(1, 2, 2, projection="3d")

    gx = [p["x"] for p in global_path]
    gy = [p["y"] for p in global_path]
    gz = [p["z"] for p in global_path]
    sx = [p["x"] for p in smoothed_path]
    sy = [p["y"] for p in smoothed_path]
    sz = [p["z"] for p in smoothed_path]

    ax_xy.plot(gx, gy, marker="o", label="global path")
    ax_xy.plot(sx, sy, marker="s", label="smoothed path")
    ax_xy.scatter([waypoint["x"]], [waypoint["y"]], marker="^", s=100, label="waypoint")
    ax_xy.scatter([goal["x"]], [goal["y"]], marker="*", s=160, label="exploration goal")
    ax_xy.scatter([start["x"]], [start["y"]], marker="x", s=100, label="start")
    ax_xy.set_xlabel("x [m]")
    ax_xy.set_ylabel("y [m]")
    ax_xy.set_title("Planner Path XY")
    ax_xy.grid(True)
    ax_xy.axis("equal")
    ax_xy.legend()

    ax_3d.plot(gx, gy, gz, marker="o", label="global path")
    ax_3d.plot(sx, sy, sz, marker="s", label="smoothed path")
    ax_3d.scatter([waypoint["x"]], [waypoint["y"]], [waypoint["z"]], marker="^", s=80, label="waypoint")
    ax_3d.scatter([goal["x"]], [goal["y"]], [goal["z"]], marker="*", s=140, label="exploration goal")
    ax_3d.scatter([start["x"]], [start["y"]], [start["z"]], marker="x", s=80, label="start")
    ax_3d.set_xlabel("x [m]")
    ax_3d.set_ylabel("y [m]")
    ax_3d.set_zlabel("z [m]")
    ax_3d.set_title("Planner Path 3D")
    ax_3d.legend()

    fig.tight_layout()
    fig.savefig(REPORT_DIR / "planner_path_plot.png", dpi=160)
    plt.close(fig)


def main():
    REPORT_DIR.mkdir(parents=True, exist_ok=True)
    process = launch_smoke_test()

    rclpy.init()
    node = SmokePlotExporter()
    deadline = time.monotonic() + 20.0
    try:
        while time.monotonic() < deadline and not node.ready():
            rclpy.spin_once(node, timeout_sec=0.1)
        if not node.ready():
            print("ERROR: timed out waiting for planner outputs", file=sys.stderr)
            return 2

        start = node.odom or node.global_path[0]
        write_csv(REPORT_DIR / "global_path.csv", node.global_path, ["index", "x", "y", "z"])
        write_csv(REPORT_DIR / "smoothed_path.csv", node.smoothed_path, ["index", "x", "y", "z"])
        write_csv(REPORT_DIR / "waypoint.csv", [node.waypoint], ["x", "y", "z", "qx", "qy", "qz", "qw"])
        write_csv(REPORT_DIR / "exploration_goal.csv", [node.goal], ["x", "y", "z", "qx", "qy", "qz", "qw"])

        summary = {
            "global_path_points": len(node.global_path),
            "smoothed_path_points": len(node.smoothed_path),
            "start": start,
            "waypoint": node.waypoint,
            "exploration_goal": node.goal,
        }
        (REPORT_DIR / "planner_path_summary.json").write_text(json.dumps(summary, indent=2))
        (REPORT_DIR / "planner_path_summary.yaml").write_text(yaml.safe_dump(summary, sort_keys=False))
        make_plot(node.global_path, node.smoothed_path, node.waypoint, node.goal, start)

        print("EXPORT_SMOKE_TEST_PLOT_PASS")
        print(f"global_path: {REPORT_DIR / 'global_path.csv'}")
        print(f"smoothed_path: {REPORT_DIR / 'smoothed_path.csv'}")
        print(f"waypoint: {REPORT_DIR / 'waypoint.csv'}")
        print(f"exploration_goal: {REPORT_DIR / 'exploration_goal.csv'}")
        print(f"plot: {REPORT_DIR / 'planner_path_plot.png'}")
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()
        stop_process_tree(process)
        if process.stdout:
            process.stdout.close()


if __name__ == "__main__":
    raise SystemExit(main())
