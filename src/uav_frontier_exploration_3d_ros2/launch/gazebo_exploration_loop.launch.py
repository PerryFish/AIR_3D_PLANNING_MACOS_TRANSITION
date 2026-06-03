import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, RegisterEventHandler, SetEnvironmentVariable, Shutdown
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    package_share = get_package_share_directory("uav_frontier_exploration_3d_ros2")
    config_file = os.path.join(package_share, "config", "frontier_explorer.yaml")
    package_lib = os.path.normpath(os.path.join(package_share, "..", "..", "lib"))
    gazebo_master_uri = os.environ.get("GAZEBO_MASTER_URI", "http://127.0.0.1:11355")

    gui = LaunchConfiguration("gui")
    rviz = LaunchConfiguration("rviz")
    world_variant = LaunchConfiguration("world_variant")
    map_variant = LaunchConfiguration("map_variant")
    coverage_target = LaunchConfiguration("coverage_target")
    max_cycles = LaunchConfiguration("max_cycles")
    max_runtime_sec = LaunchConfiguration("max_runtime_sec")
    sensor_range = LaunchConfiguration("sensor_range")
    auto_exit = LaunchConfiguration("auto_exit")
    prefer_active_path = LaunchConfiguration("prefer_active_path")
    planner_min_x = LaunchConfiguration("planner_min_x")
    planner_max_x = LaunchConfiguration("planner_max_x")
    planner_min_y = LaunchConfiguration("planner_min_y")
    planner_max_y = LaunchConfiguration("planner_max_y")
    planner_planning_rate_hz = LaunchConfiguration("planner_planning_rate_hz")
    mapper_min_x = LaunchConfiguration("mapper_min_x")
    mapper_max_x = LaunchConfiguration("mapper_max_x")
    mapper_min_y = LaunchConfiguration("mapper_min_y")
    mapper_max_y = LaunchConfiguration("mapper_max_y")
    monitor_min_goal_count = LaunchConfiguration("monitor_min_goal_count")
    monitor_min_replan_count = LaunchConfiguration("monitor_min_replan_count")
    monitor_min_trail_length = LaunchConfiguration("monitor_min_trail_length")
    monitor_min_map_updates = LaunchConfiguration("monitor_min_map_updates")
    monitor_min_coverage_growth = LaunchConfiguration("monitor_min_coverage_growth")
    monitor_stall_timeout_sec = LaunchConfiguration("monitor_stall_timeout_sec")
    monitor_completion_satisfies_planning = LaunchConfiguration("monitor_completion_satisfies_planning")

    world_path = PythonExpression([
        "'", os.path.join(package_share, "worlds", "frontier_large_exploration.world"),
        "' if '", world_variant, "' == 'large' else '",
        os.path.join(package_share, "worlds", "frontier_test_with_uav_local.world"), "'"
    ])
    rviz_config = PythonExpression([
        "'", os.path.join(package_share, "rviz", "frontier_explorer_large_exploration.rviz"),
        "' if '", world_variant, "' == 'large' else '",
        os.path.join(package_share, "rviz", "frontier_explorer_exploration_loop.rviz"), "'"
    ])

    planner_parameters = {
        "planning_rate_hz": ParameterValue(planner_planning_rate_hz, value_type=float),
        "frontier_min_cluster_size": 1,
        "frontier_cluster_distance": 1.0,
        "min_goal_distance": 0.8,
        "min_executable_path_length": 0.8,
        "max_goal_distance": ParameterValue(LaunchConfiguration("planner_max_goal_distance"), value_type=float),
        "allow_unknown_traversal": True,
        "safety_radius": 0.2,
        "grid_resolution": 0.3,
        "voxel_resolution": 0.3,
        "goal_tolerance": 0.8,
        "min_x": ParameterValue(planner_min_x, value_type=float),
        "max_x": ParameterValue(planner_max_x, value_type=float),
        "min_y": ParameterValue(planner_min_y, value_type=float),
        "max_y": ParameterValue(planner_max_y, value_type=float),
        "min_z": 0.3,
        "max_z": 2.4,
        "max_planning_time": ParameterValue(LaunchConfiguration("planner_max_planning_time"), value_type=float),
        "max_expanded_nodes": ParameterValue(LaunchConfiguration("planner_max_expanded_nodes"), value_type=int),
    }

    monitor_node = Node(
        package="uav_frontier_exploration_3d_ros2",
        executable="exploration_loop_monitor",
        name="exploration_loop_monitor",
        output="screen",
        parameters=[{
            "coverage_target": coverage_target,
            "min_replan_count": ParameterValue(monitor_min_replan_count, value_type=int),
            "min_coverage_growth": ParameterValue(monitor_min_coverage_growth, value_type=float),
            "min_goal_count": ParameterValue(monitor_min_goal_count, value_type=int),
            "min_trail_length": ParameterValue(monitor_min_trail_length, value_type=float),
            "min_map_updates": ParameterValue(monitor_min_map_updates, value_type=int),
            "allow_completion_to_satisfy_planning_activity":
                ParameterValue(monitor_completion_satisfies_planning, value_type=bool),
            "stall_timeout_sec": ParameterValue(monitor_stall_timeout_sec, value_type=float),
            "max_runtime_sec": ParameterValue(max_runtime_sec, value_type=float),
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="false"),
        DeclareLaunchArgument("rviz", default_value="false"),
        DeclareLaunchArgument("world_variant", default_value="small"),
        DeclareLaunchArgument("map_variant", default_value="small"),
        DeclareLaunchArgument("coverage_target", default_value="0.75"),
        DeclareLaunchArgument("max_cycles", default_value="10"),
        DeclareLaunchArgument("max_runtime_sec", default_value="120.0"),
        DeclareLaunchArgument("sensor_range", default_value="3.0"),
        DeclareLaunchArgument("auto_exit", default_value="true"),
        DeclareLaunchArgument("prefer_active_path", default_value="false"),
        DeclareLaunchArgument("planner_min_x", default_value="-1.0"),
        DeclareLaunchArgument("planner_max_x", default_value="8.0"),
        DeclareLaunchArgument("planner_min_y", default_value="-2.0"),
        DeclareLaunchArgument("planner_max_y", default_value="2.0"),
        DeclareLaunchArgument("planner_planning_rate_hz", default_value="1.0"),
        DeclareLaunchArgument("planner_max_goal_distance", default_value="30.0"),
        DeclareLaunchArgument("planner_max_planning_time", default_value="2.0"),
        DeclareLaunchArgument("planner_max_expanded_nodes", default_value="60000"),
        DeclareLaunchArgument("mapper_min_x", default_value="-0.6"),
        DeclareLaunchArgument("mapper_max_x", default_value="7.5"),
        DeclareLaunchArgument("mapper_min_y", default_value="-1.8"),
        DeclareLaunchArgument("mapper_max_y", default_value="1.8"),
        DeclareLaunchArgument("monitor_min_goal_count", default_value="3"),
        DeclareLaunchArgument("monitor_min_replan_count", default_value="3"),
        DeclareLaunchArgument("monitor_min_trail_length", default_value="4.0"),
        DeclareLaunchArgument("monitor_min_map_updates", default_value="5"),
        DeclareLaunchArgument("monitor_min_coverage_growth", default_value="0.25"),
        DeclareLaunchArgument("monitor_stall_timeout_sec", default_value="12.0"),
        DeclareLaunchArgument("monitor_completion_satisfies_planning", default_value="true"),

        SetEnvironmentVariable("GAZEBO_MASTER_URI", gazebo_master_uri),
        SetEnvironmentVariable("GAZEBO_PLUGIN_PATH", package_lib + ":/opt/ros/humble/lib"),
        SetEnvironmentVariable("HOME", "/home/nuaa/ZHY/3DPlanner"),
        SetEnvironmentVariable("GAZEBO_LOG_PATH", "/home/nuaa/ZHY/3DPlanner/logs/gazebo"),
        SetEnvironmentVariable("GAZEBO_MODEL_PATH", os.path.join(package_share, "models")),
        SetEnvironmentVariable("QT_X11_NO_MITSHM", "1"),

        ExecuteProcess(
            cmd=[
                "gzserver",
                "--verbose",
                world_path,
                "-s", "libgazebo_ros_init.so",
                "-s", "libgazebo_ros_factory.so",
            ],
            output="screen",
        ),
        ExecuteProcess(
            cmd=["gzclient"],
            output="screen",
            condition=IfCondition(gui),
        ),
        Node(
            package="uav_frontier_exploration_3d_ros2",
            executable="path_following_uav_simulator",
            name="path_following_uav_simulator",
            output="screen",
            parameters=[{
                "sim_speed_mps": 0.6,
                "max_trail_points": 6000,
                "ignore_single_point_paths": True,
                "prefer_active_path": ParameterValue(prefer_active_path, value_type=bool),
                "active_path_keep_distance_m": 1.0,
            }],
        ),
        Node(
            package="uav_frontier_exploration_3d_ros2",
            executable="simulated_exploration_mapper",
            name="simulated_exploration_mapper",
            output="screen",
            parameters=[{
                "map_variant": map_variant,
                "sensor_range": sensor_range,
                "publish_rate_hz": 1.0,
                "min_x": ParameterValue(mapper_min_x, value_type=float),
                "max_x": ParameterValue(mapper_max_x, value_type=float),
                "min_y": ParameterValue(mapper_min_y, value_type=float),
                "max_y": ParameterValue(mapper_max_y, value_type=float),
            }],
        ),
        Node(
            package="uav_frontier_exploration_3d_ros2",
            executable="frontier_explorer_node",
            name="frontier_explorer_node",
            output="screen",
            parameters=[config_file, planner_parameters],
        ),
        Node(
            package="uav_frontier_exploration_3d_ros2",
            executable="exploration_manager_node",
            name="exploration_manager_node",
            output="screen",
            parameters=[{
                "coverage_target": coverage_target,
                "max_cycles": max_cycles,
                "max_runtime_sec": max_runtime_sec,
                "exploration_variant": map_variant,
            }],
        ),
        monitor_node,
        RegisterEventHandler(
            OnProcessExit(
                target_action=monitor_node,
                on_exit=[Shutdown(reason="exploration_loop_monitor finished")],
            ),
            condition=IfCondition(auto_exit),
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            output="screen",
            arguments=["-d", rviz_config],
            condition=IfCondition(rviz),
        ),
    ])
