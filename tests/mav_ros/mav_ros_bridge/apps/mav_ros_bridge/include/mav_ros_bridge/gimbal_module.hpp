// ======================================================================
//  GimbalModule
//    gimbal/device_set_attitude    (sub) -> GIMBAL_DEVICE_SET_ATTITUDE (284)
//    gimbal/device_attitude_status (pub) <- GIMBAL_DEVICE_ATTITUDE_STATUS (285)
//    gimbal/mount_orientation      (pub) <- MOUNT_ORIENTATION (265)
// ======================================================================
#ifndef MAV_ROS_BRIDGE_GIMBAL_MODULE_HPP
#define MAV_ROS_BRIDGE_GIMBAL_MODULE_HPP

#include <mav_ros_bridge_msgs/msg/gimbal_device_set_attitude.hpp>
#include <mav_ros_bridge_msgs/msg/gimbal_device_attitude_status.hpp>
#include <mav_ros_bridge_msgs/msg/mount_orientation.hpp>

#include "mav_ros_bridge/common.hpp"

namespace mav_ros_bridge {

class GimbalModule {
public:
    GimbalModule(rclcpp::Node &node, Connection &conn, DeviceIds &ids);
    void handle_mavlink(const mavlink_message_t &msg); // receive thread

private:
    // ROS -> MAVLink
    void set_attitude_callback(const mav_ros_bridge_msgs::msg::GimbalDeviceSetAttitude &ros_data);

    // MAVLink -> ROS
    void handle_attitude_status(const mavlink_message_t &msg);   // 285
    void handle_mount_orientation(const mavlink_message_t &msg); // 265

    rclcpp::Node &node;
    Connection &conn;
    DeviceIds &ids;

    rclcpp::Subscription<mav_ros_bridge_msgs::msg::GimbalDeviceSetAttitude>::SharedPtr set_attitude_sub;
    rclcpp::Publisher<mav_ros_bridge_msgs::msg::GimbalDeviceAttitudeStatus>::SharedPtr attitude_status_pub;
    rclcpp::Publisher<mav_ros_bridge_msgs::msg::MountOrientation>::SharedPtr mount_orientation_pub;
};

} // namespace mav_ros_bridge

#endif // MAV_ROS_BRIDGE_GIMBAL_MODULE_HPP
