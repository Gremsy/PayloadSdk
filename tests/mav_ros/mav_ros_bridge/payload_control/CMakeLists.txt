cmake_minimum_required(VERSION 3.8)
project(payload_control)

if(NOT CMAKE_CXX_STANDARD)
    set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(payload_ros_interface REQUIRED)
find_package(OpenCV REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(GST REQUIRED IMPORTED_TARGET gstreamer-1.0 gstreamer-app-1.0 gstreamer-video-1.0)

# One .cpp in example/ = one executable
set(EXAMPLES
    camera_change_settings.cpp
    camera_eo_capture_image.cpp
    camera_eo_record_video.cpp
    camera_eo_set_zoom_focus.cpp
    camera_ir_capture_image.cpp
    camera_ir_do_ffc_control.cpp
    camera_ir_isotherm_profile.cpp
    camera_ir_record_video.cpp
    camera_ir_set_palette.cpp
    camera_ir_set_zoom.cpp
    camera_load_settings.cpp
    camera_time_lapse_photography.cpp
    gimbal_calib_auto_tune.cpp
    gimbal_change_settings.cpp
    gimbal_control_example.cpp
    gimbal_do_calib.cpp
    gimbal_load_settings.cpp
    gimbal_move_angle.cpp
    gimbal_move_speed.cpp
    gimbal_param_loader.cpp
    gimbal_set_mode.cpp
    payload_do_object_detection.cpp
    payload_do_object_tracking.cpp
    payload_get_bounding_box_detection.cpp
    payload_get_component_info.cpp
    payload_get_fov_status.cpp
    payload_get_status.cpp
    payload_get_video_streaming.cpp
    payload_set_advance_features_trigger.cpp
    payload_set_gps.cpp
    payload_set_restart_apps.cpp
    payload_set_stream_bitrate.cpp
    payload_set_stream_resolution.cpp
    payload_set_system_time.cpp
)

foreach(entry ${EXAMPLES})
    string(REPLACE ".cpp" "" target ${entry})
    add_executable(${target} examples/${entry})
    target_link_libraries(${target} payload_ros_interface::payload_ros_interface ${OpenCV_LIBS} PkgConfig::GST)
    install(TARGETS ${target} DESTINATION lib/${PROJECT_NAME})
endforeach()

ament_package()
