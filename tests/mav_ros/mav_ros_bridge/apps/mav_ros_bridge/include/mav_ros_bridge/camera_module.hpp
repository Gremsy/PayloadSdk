// ======================================================================
//  CameraModule:
//    camera/information              <- CAMERA_INFORMATION (259)       
//    camera/settings                 <- CAMERA_SETTINGS (260)          
//    camera/storage_information      <- STORAGE_INFORMATION (261)      
//    camera/capture_status           <- CAMERA_CAPTURE_STATUS (262)
//    camera/video_stream_information <- VIDEO_STREAM_INFORMATION (269) 
//    camera/fov_status               <- CAMERA_FOV_STATUS (271)
// ======================================================================
#ifndef MAV_ROS_BRIDGE_CAMERA_MODULE_HPP
#define MAV_ROS_BRIDGE_CAMERA_MODULE_HPP

#include <mav_ros_bridge_msgs/msg/camera_information.hpp>
#include <mav_ros_bridge_msgs/msg/camera_settings.hpp>
#include <mav_ros_bridge_msgs/msg/storage_information.hpp>
#include <mav_ros_bridge_msgs/msg/camera_capture_status.hpp>
#include <mav_ros_bridge_msgs/msg/video_stream_information.hpp>
#include <mav_ros_bridge_msgs/msg/camera_fov_status.hpp>

#include "mav_ros_bridge/common.hpp"

namespace mav_ros_bridge {

class CameraModule {
public:
    CameraModule(rclcpp::Node &node, Connection &conn, DeviceIds &ids);
    void handle_mavlink(const mavlink_message_t &msg); // receive thread

private:
    void handle_camera_information(const mavlink_message_t &msg);  // 259
    void handle_camera_settings(const mavlink_message_t &msg);     // 260
    void handle_storage_information(const mavlink_message_t &msg); // 261
    void handle_capture_status(const mavlink_message_t &msg);      // 262
    void handle_stream_information(const mavlink_message_t &msg);  // 269
    void handle_fov_status(const mavlink_message_t &msg);          // 271

    rclcpp::Node &node;
    Connection &conn;
    DeviceIds &ids;

    rclcpp::Publisher<mav_ros_bridge_msgs::msg::CameraInformation>::SharedPtr information_pub;
    rclcpp::Publisher<mav_ros_bridge_msgs::msg::CameraSettings>::SharedPtr settings_pub;
    rclcpp::Publisher<mav_ros_bridge_msgs::msg::StorageInformation>::SharedPtr storage_pub;
    rclcpp::Publisher<mav_ros_bridge_msgs::msg::CameraCaptureStatus>::SharedPtr capture_status_pub;
    rclcpp::Publisher<mav_ros_bridge_msgs::msg::VideoStreamInformation>::SharedPtr stream_pub;
    rclcpp::Publisher<mav_ros_bridge_msgs::msg::CameraFovStatus>::SharedPtr fov_status_pub;
};

} // namespace mav_ros_bridge

#endif // MAV_ROS_BRIDGE_CAMERA_MODULE_HPP
