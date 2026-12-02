cmake_minimum_required(VERSION 3.8)
project(mav_ros_bridge_conn)

if(NOT CMAKE_CXX_STANDARD)
    set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(Threads REQUIRED)

# MAVLink C headers (directory containing common/mavlink.h)
#   Default: sudo apt install ros-$ROS_DISTRO-mavlink
#   Own headers: colcon build --cmake-args -DMAVLINK_INCLUDE_DIR=<path>
set(MAVLINK_INCLUDE_DIR "/opt/ros/$ENV{ROS_DISTRO}/include/mavlink/v2.0" CACHE PATH "MAVLink C headers directory")
if(NOT EXISTS "${MAVLINK_INCLUDE_DIR}/common/mavlink.h")
    message(FATAL_ERROR "${MAVLINK_INCLUDE_DIR}/common/mavlink.h not found\n"
                        "Install: sudo apt install ros-$ENV{ROS_DISTRO}-mavlink  or  pass -DMAVLINK_INCLUDE_DIR=<path>")
endif()

add_library(${PROJECT_NAME} src/connection.cpp src/udp_connection.cpp src/serial_connection.cpp)
target_include_directories(${PROJECT_NAME} PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include> ${MAVLINK_INCLUDE_DIR})
target_compile_options(${PROJECT_NAME} PUBLIC -Wno-address-of-packed-member)
target_link_libraries(${PROJECT_NAME} PUBLIC Threads::Threads)
set_target_properties(${PROJECT_NAME} PROPERTIES POSITION_INDEPENDENT_CODE ON)

install(DIRECTORY include/ DESTINATION include)
install(TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME} ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_package()