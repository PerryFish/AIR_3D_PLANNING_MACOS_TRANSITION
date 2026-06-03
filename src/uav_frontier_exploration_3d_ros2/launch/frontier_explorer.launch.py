from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

import os


def generate_launch_description():
    package_share = get_package_share_directory("uav_frontier_exploration_3d_ros2")
    config_file = os.path.join(package_share, "config", "frontier_explorer.yaml")

    use_sim_time = LaunchConfiguration("use_sim_time")
    octomap_topic = LaunchConfiguration("octomap_topic")
    odom_topic = LaunchConfiguration("odom_topic")

    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("octomap_topic", default_value="/octomap_binary"),
        DeclareLaunchArgument("odom_topic", default_value="/odom"),
        Node(
            package="uav_frontier_exploration_3d_ros2",
            executable="frontier_explorer_node",
            name="frontier_explorer_node",
            output="screen",
            parameters=[
                config_file,
                {
                    "use_sim_time": use_sim_time,
                    "octomap_topic": octomap_topic,
                    "odom_topic": odom_topic,
                },
            ],
            remappings=[
                ("/octomap_binary", octomap_topic),
                ("/odom", odom_topic),
            ],
        ),
    ])
