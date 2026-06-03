import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    package_share = get_package_share_directory("uav_frontier_exploration_3d_ros2")
    config_file = os.path.join(package_share, "config", "frontier_explorer.yaml")
    rviz_config = os.path.join(package_share, "rviz", "frontier_explorer_minimal.rviz")

    smoke_parameters = {
        "frontier_min_cluster_size": 1,
        "min_goal_distance": 0.3,
        "max_goal_distance": 30.0,
        "allow_unknown_traversal": True,
        "safety_radius": 0.2,
        "grid_resolution": 0.3,
        "voxel_resolution": 0.3,
        "goal_tolerance": 0.8,
        "min_x": -1.5,
        "max_x": 8.0,
        "min_y": -2.0,
        "max_y": 2.0,
        "min_z": 0.0,
        "max_z": 3.0,
        "max_planning_time": 2.0,
        "max_expanded_nodes": 50000,
    }

    return LaunchDescription([
        Node(
            package="uav_frontier_exploration_3d_ros2",
            executable="fake_odom_publisher",
            name="fake_odom_publisher",
            output="screen",
        ),
        Node(
            package="uav_frontier_exploration_3d_ros2",
            executable="fake_octomap_publisher",
            name="fake_octomap_publisher",
            output="screen",
        ),
        Node(
            package="uav_frontier_exploration_3d_ros2",
            executable="frontier_explorer_node",
            name="frontier_explorer_node",
            output="screen",
            parameters=[config_file, smoke_parameters],
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            output="screen",
            arguments=["-d", rviz_config],
        ),
    ])
