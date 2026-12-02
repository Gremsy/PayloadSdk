#include "mav_ros_bridge/camera_module.hpp"

#include <algorithm>

namespace mav_ros_bridge {

using namespace mav_ros_bridge_msgs::msg;

CameraModule::CameraModule(rclcpp::Node &node, Connection &conn, DeviceIds &ids) : node(node), conn(conn), ids(ids) {
    information_pub    = node.create_publisher<CameraInformation>("camera/information", 10);
    settings_pub       = node.create_publisher<CameraSettings>("camera/settings", 10);
    storage_pub        = node.create_publisher<StorageInformation>("camera/storage_information", 10);
    stream_pub         = node.create_publisher<VideoStreamInformation>("camera/video_stream_information", 10);
    capture_status_pub = node.create_publisher<CameraCaptureStatus>("camera/capture_status", 10);
    fov_status_pub     = node.create_publisher<CameraFovStatus>("camera/fov_status", 10);
}

void CameraModule::handle_mavlink(const mavlink_message_t &msg) {
    if (!from_camera(ids, msg)) {
        return;
    }
    switch (msg.msgid) {
        case MAVLINK_MSG_ID_CAMERA_INFORMATION:       handle_camera_information(msg); break;
        case MAVLINK_MSG_ID_CAMERA_SETTINGS:          handle_camera_settings(msg); break;
        case MAVLINK_MSG_ID_STORAGE_INFORMATION:      handle_storage_information(msg); break;
        case MAVLINK_MSG_ID_CAMERA_CAPTURE_STATUS:    handle_capture_status(msg); break;
        case MAVLINK_MSG_ID_VIDEO_STREAM_INFORMATION: handle_stream_information(msg); break;
        case MAVLINK_MSG_ID_CAMERA_FOV_STATUS:        handle_fov_status(msg); break;
        default:                                      break;
    }
}

// CAMERA_INFORMATION (259) -> camera/information
void CameraModule::handle_camera_information(const mavlink_message_t &msg) {
    mavlink_camera_information_t mav_data;
    mavlink_msg_camera_information_decode(&msg, &mav_data);

    CameraInformation ros_data;
    ros_data.sysid        = msg.sysid;
    ros_data.compid       = msg.compid;
    ros_data.time_boot_ms = mav_data.time_boot_ms;
    std::copy(mav_data.vendor_name, mav_data.vendor_name + MAV_ARRAY_SIZE(mav_data.vendor_name), ros_data.vendor_name.begin());
    std::copy(mav_data.model_name, mav_data.model_name + MAV_ARRAY_SIZE(mav_data.model_name), ros_data.model_name.begin());
    ros_data.firmware_version       = mav_data.firmware_version;
    ros_data.focal_length           = mav_data.focal_length;
    ros_data.sensor_size_h          = mav_data.sensor_size_h;
    ros_data.sensor_size_v          = mav_data.sensor_size_v;
    ros_data.resolution_h           = mav_data.resolution_h;
    ros_data.resolution_v           = mav_data.resolution_v;
    ros_data.lens_id                = mav_data.lens_id;
    ros_data.flags                  = mav_data.flags;
    ros_data.cam_definition_version = mav_data.cam_definition_version;
    ros_data.cam_definition_uri     = mav_string(mav_data.cam_definition_uri, sizeof(mav_data.cam_definition_uri));
    ros_data.gimbal_device_id       = mav_data.gimbal_device_id;
    ros_data.camera_device_id       = mav_data.camera_device_id;

    information_pub->publish(ros_data);
}

// CAMERA_SETTINGS (260) -> camera/settings
void CameraModule::handle_camera_settings(const mavlink_message_t &msg) {
    mavlink_camera_settings_t mav_data;
    mavlink_msg_camera_settings_decode(&msg, &mav_data);

    CameraSettings ros_data;
    ros_data.sysid            = msg.sysid;
    ros_data.compid           = msg.compid;
    ros_data.time_boot_ms     = mav_data.time_boot_ms;
    ros_data.mode_id          = mav_data.mode_id;
    ros_data.zoom_level       = mav_data.zoomLevel;
    ros_data.focus_level      = mav_data.focusLevel;
    ros_data.camera_device_id = mav_data.camera_device_id;

    settings_pub->publish(ros_data);
}

// STORAGE_INFORMATION (261) -> camera/storage_information
void CameraModule::handle_storage_information(const mavlink_message_t &msg) {
    mavlink_storage_information_t mav_data;
    mavlink_msg_storage_information_decode(&msg, &mav_data);

    StorageInformation ros_data;
    ros_data.sysid              = msg.sysid;
    ros_data.compid             = msg.compid;
    ros_data.time_boot_ms       = mav_data.time_boot_ms;
    ros_data.storage_id         = mav_data.storage_id;
    ros_data.storage_count      = mav_data.storage_count;
    ros_data.status             = mav_data.status;
    ros_data.total_capacity     = mav_data.total_capacity;
    ros_data.used_capacity      = mav_data.used_capacity;
    ros_data.available_capacity = mav_data.available_capacity;
    ros_data.read_speed         = mav_data.read_speed;
    ros_data.write_speed        = mav_data.write_speed;
    ros_data.type               = mav_data.type;
    ros_data.name               = mav_string(mav_data.name, sizeof(mav_data.name));
    ros_data.storage_usage      = mav_data.storage_usage;

    storage_pub->publish(ros_data);
}

// CAMERA_CAPTURE_STATUS (262) -> camera/capture_status
void CameraModule::handle_capture_status(const mavlink_message_t &msg) {
    mavlink_camera_capture_status_t mav_data;
    mavlink_msg_camera_capture_status_decode(&msg, &mav_data);

    CameraCaptureStatus ros_data;
    ros_data.sysid              = msg.sysid;
    ros_data.compid             = msg.compid;
    ros_data.time_boot_ms       = mav_data.time_boot_ms;
    ros_data.image_status       = mav_data.image_status;
    ros_data.video_status       = mav_data.video_status;
    ros_data.image_interval     = mav_data.image_interval;
    ros_data.recording_time_ms  = mav_data.recording_time_ms;
    ros_data.available_capacity = mav_data.available_capacity;
    ros_data.image_count        = mav_data.image_count;
    ros_data.camera_device_id   = mav_data.camera_device_id;

    capture_status_pub->publish(ros_data);
}

// VIDEO_STREAM_INFORMATION (269) -> camera/video_stream_information
void CameraModule::handle_stream_information(const mavlink_message_t &msg) {
    mavlink_video_stream_information_t mav_data;
    mavlink_msg_video_stream_information_decode(&msg, &mav_data);

    VideoStreamInformation ros_data;
    ros_data.sysid            = msg.sysid;
    ros_data.compid           = msg.compid;
    ros_data.stream_id        = mav_data.stream_id;
    ros_data.count            = mav_data.count;
    ros_data.type             = mav_data.type;
    ros_data.flags            = mav_data.flags;
    ros_data.framerate        = mav_data.framerate;
    ros_data.resolution_h     = mav_data.resolution_h;
    ros_data.resolution_v     = mav_data.resolution_v;
    ros_data.bitrate          = mav_data.bitrate;
    ros_data.rotation         = mav_data.rotation;
    ros_data.hfov             = mav_data.hfov;
    ros_data.name             = mav_string(mav_data.name, sizeof(mav_data.name));
    ros_data.uri              = mav_string(mav_data.uri, sizeof(mav_data.uri));
    ros_data.encoding         = mav_data.encoding;
    ros_data.camera_device_id = mav_data.camera_device_id;

    stream_pub->publish(ros_data);
}

// CAMERA_FOV_STATUS (271) -> camera/fov_status
void CameraModule::handle_fov_status(const mavlink_message_t &msg) {
    mavlink_camera_fov_status_t mav_data;
    mavlink_msg_camera_fov_status_decode(&msg, &mav_data);

    CameraFovStatus ros_data;
    ros_data.sysid        = msg.sysid;
    ros_data.compid       = msg.compid;
    ros_data.time_boot_ms = mav_data.time_boot_ms;
    ros_data.lat_camera   = mav_data.lat_camera;
    ros_data.lon_camera   = mav_data.lon_camera;
    ros_data.alt_camera   = mav_data.alt_camera;
    ros_data.lat_image    = mav_data.lat_image;
    ros_data.lon_image    = mav_data.lon_image;
    ros_data.alt_image    = mav_data.alt_image;
    std::copy(mav_data.q, mav_data.q + MAV_ARRAY_SIZE(mav_data.q), ros_data.q.begin());
    ros_data.hfov             = mav_data.hfov;
    ros_data.vfov             = mav_data.vfov;
    ros_data.camera_device_id = mav_data.camera_device_id;

    fov_status_pub->publish(ros_data);
}

} // namespace mav_ros_bridge
