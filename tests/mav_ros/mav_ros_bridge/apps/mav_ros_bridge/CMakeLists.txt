cmake_minimum_required(VERSION 3.8)
project(mav_ros_bridge)

if(NOT CMAKE_CXX_STANDARD)
    set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(mav_ros_bridge_msgs REQUIRED)
find_package(mav_ros_bridge_conn REQUIRED)

add_executable(mav_ros_bridge_node
    src/main.cpp
    src/bridge.cpp
    src/modules/camera_module.cpp
    src/modules/command_module.cpp
    src/modules/gimbal_module.cpp
    src/modules/param_ext_module.cpp
    src/modules/param_module.cpp
    src/modules/position_module.cpp
    src/modules/status_module.cpp
)
target_include_directories(mav_ros_bridge_node PRIVATE include)
target_compile_options(mav_ros_bridge_node PRIVATE -Wall -Wextra)
target_link_libraries(mav_ros_bridge_node mav_ros_bridge_conn::mav_ros_bridge_conn)
ament_target_dependencies(mav_ros_bridge_node rclcpp mav_ros_bridge_msgs)

install(TARGETS mav_ros_bridge_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

ament_package()
