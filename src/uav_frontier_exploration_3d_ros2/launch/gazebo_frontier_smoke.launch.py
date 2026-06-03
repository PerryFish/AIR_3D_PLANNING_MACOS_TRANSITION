import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, RegisterEventHandler, SetEnvironmentVariable, Shutdown, TimerAction
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    package_share = get_package_share_directory("uav_frontier_exploration_3d_ros2")

    plain_world = os.path.join(package_share, "worlds", "frontier_test.world")
    with_uav_world = os.path.join(package_share, "worlds", "frontier_test_with_uav.world")
    local_with_uav_world = os.path.join(package_share, "worlds", "frontier_test_with_uav_local.world")
    uav_urdf = os.path.join(package_share, "urdf", "simple_uav.urdf")
    config_file = os.path.join(package_share, "config", "frontier_explorer.yaml")
    full_rviz_config = os.path.join(package_share, "rviz", "frontier_explorer_full.rviz")
    simulation_rviz_config = os.path.join(package_share, "rviz", "frontier_explorer_simulation.rviz")
    package_lib = os.path.normpath(os.path.join(package_share, "..", "..", "lib"))
    gazebo_master_uri = os.environ.get("GAZEBO_MASTER_URI", "http://127.0.0.1:11355")

    gui = LaunchConfiguration("gui")
    rviz = LaunchConfiguration("rviz")
    spawn_uav = LaunchConfiguration("spawn_uav")
    world_variant = LaunchConfiguration("world_variant")
    use_fake_odom = LaunchConfiguration("use_fake_odom")
    publish_fake_odom = LaunchConfiguration("publish_fake_odom")
    use_simulated_octomap = LaunchConfiguration("use_simulated_octomap")
    follow_path = LaunchConfiguration("follow_path")
    monitor = LaunchConfiguration("monitor")

    selected_world = PythonExpression([
        "'", local_with_uav_world, "' if '", world_variant, "' == 'local_with_uav' else ",
        "'", with_uav_world, "' if '", world_variant, "' == 'with_uav' else '", plain_world, "'"
    ])
    selected_rviz_config = PythonExpression([
        "'", simulation_rviz_config, "' if '", follow_path, "' == 'true' else '", full_rviz_config, "'"
    ])
    fake_odom_condition = PythonExpression([
        "'true' if ('", follow_path, "' == 'false' and '",
        publish_fake_odom, "' == 'true' and '", use_fake_odom, "' == 'true') else 'false'"
    ])
    smoke_monitor_condition = PythonExpression([
        "'true' if ('", follow_path, "' == 'false' and '", monitor, "' == 'true') else 'false'"
    ])
    follow_monitor_condition = PythonExpression([
        "'true' if ('", follow_path, "' == 'true' and '", monitor, "' == 'true') else 'false'"
    ])

    sim_parameters = {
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

    spawn_entity = Node(
        package="gazebo_ros",
        executable="spawn_entity.py",
        name="spawn_simple_uav",
        output="screen",
        arguments=[
            "-file", uav_urdf,
            "-entity", "simple_uav",
            "-x", "0.0",
            "-y", "0.0",
            "-z", "1.0",
            "-timeout", "30",
        ],
        condition=IfCondition(spawn_uav),
    )
    smoke_monitor_node = Node(
        package="uav_frontier_exploration_3d_ros2",
        executable="smoke_test_monitor",
        name="gazebo_smoke_test_monitor",
        output="screen",
        parameters=[{"pass_label": "GAZEBO_SMOKE_TEST_PASS"}],
        condition=IfCondition(smoke_monitor_condition),
    )
    follow_monitor_node = Node(
        package="uav_frontier_exploration_3d_ros2",
        executable="gazebo_follow_path_monitor",
        name="gazebo_follow_path_monitor",
        output="screen",
        condition=IfCondition(follow_monitor_condition),
    )

    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="false"),
        DeclareLaunchArgument("rviz", default_value="false"),
        DeclareLaunchArgument("spawn_uav", default_value="true"),
        DeclareLaunchArgument("world_variant", default_value="local_with_uav"),
        DeclareLaunchArgument("use_fake_odom", default_value="true"),
        DeclareLaunchArgument("publish_fake_odom", default_value="true"),
        DeclareLaunchArgument("use_simulated_octomap", default_value="true"),
        DeclareLaunchArgument("follow_path", default_value="false"),
        DeclareLaunchArgument("monitor", default_value="true"),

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
                selected_world,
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
        TimerAction(period=5.0, actions=[spawn_entity]),

        Node(
            package="uav_frontier_exploration_3d_ros2",
            executable="fake_odom_publisher",
            name="fake_odom_publisher",
            output="screen",
            condition=IfCondition(fake_odom_condition),
        ),
        Node(
            package="uav_frontier_exploration_3d_ros2",
            executable="path_following_uav_simulator",
            name="path_following_uav_simulator",
            output="screen",
            condition=IfCondition(follow_path),
        ),
        Node(
            package="uav_frontier_exploration_3d_ros2",
            executable="simulated_octomap_publisher",
            name="simulated_octomap_publisher",
            output="screen",
            condition=IfCondition(use_simulated_octomap),
        ),
        Node(
            package="uav_frontier_exploration_3d_ros2",
            executable="frontier_explorer_node",
            name="frontier_explorer_node",
            output="screen",
            parameters=[config_file, sim_parameters],
        ),
        smoke_monitor_node,
        RegisterEventHandler(
            OnProcessExit(
                target_action=smoke_monitor_node,
                on_exit=[Shutdown(reason="gazebo_smoke_test_monitor finished")],
            )
        ),
        follow_monitor_node,
        RegisterEventHandler(
            OnProcessExit(
                target_action=follow_monitor_node,
                on_exit=[Shutdown(reason="gazebo_follow_path_monitor finished")],
            )
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            output="screen",
            arguments=["-d", selected_rviz_config],
            condition=IfCondition(rviz),
        ),
    ])
