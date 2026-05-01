cmake_minimum_required(VERSION 3.8)
project(robot_tasks)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# ── Dependencies ──────────────────────────────────────────────────────────────
find_package(ament_cmake       REQUIRED)
find_package(rclcpp            REQUIRED)
find_package(rclcpp_action     REQUIRED)
find_package(std_msgs          REQUIRED)
find_package(geometry_msgs     REQUIRED)
find_package(nav_msgs          REQUIRED)
find_package(sensor_msgs       REQUIRED)
find_package(nav2_msgs         REQUIRED)
find_package(tf2               REQUIRED)
find_package(tf2_ros           REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

set(DEPS
  rclcpp rclcpp_action std_msgs geometry_msgs nav_msgs
  sensor_msgs nav2_msgs tf2 tf2_ros tf2_geometry_msgs
)

# ── rover_navigator ────────────────────────────────────────────────────────────
add_executable(rover_navigator src/rover_navigator.cpp)
ament_target_dependencies(rover_navigator ${DEPS})
target_include_directories(rover_navigator PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

# ── waypoint_mission ──────────────────────────────────────────────────────────
add_executable(waypoint_mission src/waypoint_mission.cpp)
ament_target_dependencies(waypoint_mission ${DEPS})
target_include_directories(waypoint_mission PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

# ── install ───────────────────────────────────────────────────────────────────
install(TARGETS rover_navigator waypoint_mission
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch config scripts DESTINATION share/${PROJECT_NAME})

install(PROGRAMS
  scripts/teleoperate.py
  scripts/send_waypoints.py
  DESTINATION lib/${PROJECT_NAME})



ament_package()
