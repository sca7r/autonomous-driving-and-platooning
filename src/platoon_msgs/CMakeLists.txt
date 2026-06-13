cmake_minimum_required(VERSION 3.8)
project(platoon_msgs)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(geometry_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/VehicleState.msg"
  "msg/EgoLatLon.msg"
  "msg/ServerMsg.msg"
  "msg/UserInputs.msg"
  "msg/LvAnswer.msg"
  "msg/LvInfo.msg"
  "msg/PlatoonList.msg"
  "msg/HvInfo.msg"  # <-- Add this line
  DEPENDENCIES geometry_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
