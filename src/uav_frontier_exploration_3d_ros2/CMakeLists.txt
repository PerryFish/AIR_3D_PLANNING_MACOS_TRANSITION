cmake_minimum_required(VERSION 3.8)
project(uav_frontier_exploration_3d_ros2)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(octomap REQUIRED)
find_package(octomap_msgs REQUIRED)
find_package(octomap_ros REQUIRED)
find_package(gazebo_msgs REQUIRED)
find_package(gazebo_ros REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(pcl_ros REQUIRED)
find_package(pcl_conversions REQUIRED)

set(PACKAGE_DEPENDENCIES
  rclcpp
  std_msgs
  geometry_msgs
  nav_msgs
  sensor_msgs
  visualization_msgs
  octomap_msgs
  octomap_ros
  gazebo_msgs
  gazebo_ros
  tf2
  tf2_ros
  tf2_geometry_msgs
  pcl_ros
  pcl_conversions
)

add_library(uav_frontier_exploration_3d_ros2_core
  src/frontier_detector.cpp
  src/frontier_clusterer.cpp
  src/frontier_selector.cpp
  src/frontier_explorer.cpp
  src/occupancy_grid_3d.cpp
  src/global_planner_3d.cpp
  src/path_smoother.cpp
  src/replan_manager.cpp
)
target_include_directories(uav_frontier_exploration_3d_ros2_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${OCTOMAP_INCLUDE_DIRS}
)
ament_target_dependencies(uav_frontier_exploration_3d_ros2_core ${PACKAGE_DEPENDENCIES})
target_link_libraries(uav_frontier_exploration_3d_ros2_core ${OCTOMAP_LIBRARIES})

add_executable(frontier_explorer_node src/frontier_explorer_node.cpp)
target_include_directories(frontier_explorer_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${OCTOMAP_INCLUDE_DIRS}
)
ament_target_dependencies(frontier_explorer_node ${PACKAGE_DEPENDENCIES})
target_link_libraries(frontier_explorer_node
  uav_frontier_exploration_3d_ros2_core
  ${OCTOMAP_LIBRARIES}
)

add_executable(fake_odom_publisher src/fake_odom_publisher.cpp)
ament_target_dependencies(fake_odom_publisher
  rclcpp
  nav_msgs
)

add_executable(fake_octomap_publisher src/fake_octomap_publisher.cpp)
target_include_directories(fake_octomap_publisher PUBLIC
  ${OCTOMAP_INCLUDE_DIRS}
)
ament_target_dependencies(fake_octomap_publisher
  rclcpp
  octomap_msgs
)
target_link_libraries(fake_octomap_publisher ${OCTOMAP_LIBRARIES})

add_executable(simulated_octomap_publisher src/simulated_octomap_publisher.cpp)
target_include_directories(simulated_octomap_publisher PUBLIC
  ${OCTOMAP_INCLUDE_DIRS}
)
ament_target_dependencies(simulated_octomap_publisher
  rclcpp
  octomap_msgs
)
target_link_libraries(simulated_octomap_publisher ${OCTOMAP_LIBRARIES})

add_executable(simulated_exploration_mapper src/simulated_exploration_mapper.cpp)
target_include_directories(simulated_exploration_mapper PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${OCTOMAP_INCLUDE_DIRS}
)
ament_target_dependencies(simulated_exploration_mapper
  rclcpp
  std_msgs
  geometry_msgs
  nav_msgs
  octomap_msgs
  visualization_msgs
)
target_link_libraries(simulated_exploration_mapper ${OCTOMAP_LIBRARIES})

add_executable(smoke_test_monitor src/smoke_test_monitor.cpp)
ament_target_dependencies(smoke_test_monitor
  rclcpp
  std_msgs
  geometry_msgs
  nav_msgs
  octomap_msgs
  visualization_msgs
)

add_executable(path_following_uav_simulator src/path_following_uav_simulator.cpp)
ament_target_dependencies(path_following_uav_simulator
  rclcpp
  std_msgs
  geometry_msgs
  nav_msgs
  visualization_msgs
)

add_executable(exploration_manager_node src/exploration_manager_node.cpp)
ament_target_dependencies(exploration_manager_node
  rclcpp
  std_msgs
  geometry_msgs
  nav_msgs
)

add_executable(exploration_loop_monitor src/exploration_loop_monitor.cpp)
ament_target_dependencies(exploration_loop_monitor
  rclcpp
  std_msgs
  geometry_msgs
  nav_msgs
  octomap_msgs
)

add_executable(gazebo_follow_path_monitor src/gazebo_follow_path_monitor.cpp)
ament_target_dependencies(gazebo_follow_path_monitor
  rclcpp
  std_msgs
  geometry_msgs
  nav_msgs
  octomap_msgs
)

add_executable(gazebo_model_pose_sync src/gazebo_model_pose_sync.cpp)
ament_target_dependencies(gazebo_model_pose_sync
  rclcpp
  std_msgs
  geometry_msgs
  nav_msgs
  gazebo_msgs
)

add_library(gazebo_model_pose_sync_plugin SHARED
  src/gazebo_model_pose_sync_plugin.cpp
)
ament_target_dependencies(gazebo_model_pose_sync_plugin
  rclcpp
  std_msgs
  geometry_msgs
  nav_msgs
  gazebo_ros
)

add_executable(test_frontier_clusterer test/test_frontier_clusterer.cpp)
target_include_directories(test_frontier_clusterer PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
target_link_libraries(test_frontier_clusterer uav_frontier_exploration_3d_ros2_core)
if(BUILD_TESTING)
  enable_testing()
  add_test(NAME test_frontier_clusterer COMMAND test_frontier_clusterer)

  add_executable(test_replan_manager test/test_replan_manager.cpp)
  target_include_directories(test_replan_manager PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  )
  target_link_libraries(test_replan_manager uav_frontier_exploration_3d_ros2_core)
  add_test(NAME test_replan_manager COMMAND test_replan_manager)
endif()

install(TARGETS
  uav_frontier_exploration_3d_ros2_core
  frontier_explorer_node
  fake_odom_publisher
  fake_octomap_publisher
  simulated_octomap_publisher
  simulated_exploration_mapper
  smoke_test_monitor
  path_following_uav_simulator
  exploration_manager_node
  exploration_loop_monitor
  gazebo_follow_path_monitor
  gazebo_model_pose_sync
  DESTINATION lib/${PROJECT_NAME}
)

install(TARGETS
  gazebo_model_pose_sync_plugin
  DESTINATION lib
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY launch config rviz scripts worlds models urdf
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
