cmake_minimum_required(VERSION 3.8)
project(robot_vision)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake   REQUIRED)
find_package(rclcpp        REQUIRED)
find_package(sensor_msgs   REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs      REQUIRED)
find_package(vision_msgs   REQUIRED)
find_package(cv_bridge     REQUIRED)
find_package(image_transport REQUIRED)
find_package(pcl_ros       REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(OpenCV        REQUIRED)

set(DEPS
  rclcpp sensor_msgs geometry_msgs std_msgs vision_msgs
  cv_bridge image_transport pcl_ros pcl_conversions
)

# ── obstacle_detector ─────────────────────────────────────────────────────────
add_executable(obstacle_detector src/obstacle_detector.cpp)
ament_target_dependencies(obstacle_detector ${DEPS})
target_link_libraries(obstacle_detector ${OpenCV_LIBS})
target_include_directories(obstacle_detector PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${OpenCV_INCLUDE_DIRS})

install(TARGETS obstacle_detector
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch config scripts models DESTINATION share/${PROJECT_NAME})

install(PROGRAMS
  scripts/rock_classifier.py
  scripts/terrain_segmentation.py
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
