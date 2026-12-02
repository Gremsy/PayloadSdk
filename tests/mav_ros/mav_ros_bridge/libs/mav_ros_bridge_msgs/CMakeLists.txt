cmake_minimum_required(VERSION 3.8)
project(mav_ros_bridge_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# All files in msg/ (new files need no CMake change)
file(GLOB MSG_FILES RELATIVE ${CMAKE_CURRENT_SOURCE_DIR} msg/*.msg)
list(SORT MSG_FILES)

rosidl_generate_interfaces(${PROJECT_NAME} ${MSG_FILES})

ament_export_dependencies(rosidl_default_runtime)
ament_package()