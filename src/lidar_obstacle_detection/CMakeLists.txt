cmake_minimum_required(VERSION 3.5)
project(lidar_obstacle_detector)

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclpy REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

# Install Python scripts (main.py is inside lidar_obstacle_detector/)
install(
  DIRECTORY lidar_obstacle_detector/
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
