from launch import LaunchDescription
from launch.actions import RegisterEventHandler, Shutdown
from launch.event_handlers import OnProcessExit
from launch_ros.actions import Node


def generate_launch_description():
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

    monitor_node = Node(
        package="uav_frontier_exploration_3d_ros2",
        executable="smoke_test_monitor",
        name="smoke_test_monitor",
        output="screen",
    )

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
            parameters=[smoke_parameters],
        ),
        monitor_node,
        RegisterEventHandler(
            OnProcessExit(
                target_action=monitor_node,
                on_exit=[Shutdown(reason="smoke_test_monitor finished")],
            )
        ),
    ])
