#include "mav_ros_bridge/gimbal_module.hpp"

#include <algorithm>
#include <functional>

namespace mav_ros_bridge {

using namespace mav_ros_bridge_msgs::msg;

GimbalModule::GimbalModule(rclcpp::Node &node, Connection &conn, DeviceIds &ids) : node(node), conn(conn), ids(ids) {
    using std::placeholders::_1;
    set_attitude_sub      = node.create_subscription<GimbalDeviceSetAttitude>("gimbal/device_set_attitude", 10, std::bind(&GimbalModule::set_attitude_callback, this, _1));
    attitude_status_pub   = node.create_publisher<GimbalDeviceAttitudeStatus>("gimbal/device_attitude_status", 10);
    mount_orientation_pub = node.create_publisher<MountOrientation>("gimbal/mount_orientation", 10);
}

// ----------------------------------------------------------------------
//  ROS -> MAVLink
// ----------------------------------------------------------------------
// gimbal/device_set_attitude -> GIMBAL_DEVICE_SET_ATTITUDE (284)
void GimbalModule::set_attitude_callback(const GimbalDeviceSetAttitude &ros_data) {
    mavlink_gimbal_device_set_attitude_t mav_data = {};

    mav_data.target_system    = ros_data.target_system;
    mav_data.target_component = ros_data.target_component;
    mav_data.flags            = ros_data.flags;
    std::copy(ros_data.q.begin(), ros_data.q.end(), mav_data.q);
    mav_data.angular_velocity_x = ros_data.angular_velocity_x;
    mav_data.angular_velocity_y = ros_data.angular_velocity_y;
    mav_data.angular_velocity_z = ros_data.angular_velocity_z;

    mavlink_message_t msg;
    mavlink_msg_gimbal_device_set_attitude_encode(ids.bridge_system_id, ids.bridge_component_id, &msg, &mav_data);
    conn.send(msg);
}

// ----------------------------------------------------------------------
//  MAVLink -> ROS 
// ----------------------------------------------------------------------
void GimbalModule::handle_mavlink(const mavlink_message_t &msg) {
    // From the gimbal, or from the payload app (if it sends on behalf of the gimbal)
    if (!from_gimbal(ids, msg) && !from_payload(ids, msg)) {
        return;
    }
    switch (msg.msgid) {
        case MAVLINK_MSG_ID_GIMBAL_DEVICE_ATTITUDE_STATUS: handle_attitude_status(msg); break;
        case MAVLINK_MSG_ID_MOUNT_ORIENTATION:             handle_mount_orientation(msg); break;
        default:                                           break;
    }
}

// GIMBAL_DEVICE_ATTITUDE_STATUS (285) -> gimbal/device_attitude_status
void GimbalModule::handle_attitude_status(const mavlink_message_t &msg) {
    mavlink_gimbal_device_attitude_status_t mav_data;
    mavlink_msg_gimbal_device_attitude_status_decode(&msg, &mav_data);

    GimbalDeviceAttitudeStatus ros_data;
    ros_data.sysid            = msg.sysid;
    ros_data.compid           = msg.compid;
    ros_data.target_system    = mav_data.target_system;
    ros_data.target_component = mav_data.target_component;
    ros_data.time_boot_ms     = mav_data.time_boot_ms;
    ros_data.flags            = mav_data.flags;
    std::copy(mav_data.q, mav_data.q + MAV_ARRAY_SIZE(mav_data.q), ros_data.q.begin());
    ros_data.angular_velocity_x = mav_data.angular_velocity_x;
    ros_data.angular_velocity_y = mav_data.angular_velocity_y;
    ros_data.angular_velocity_z = mav_data.angular_velocity_z;
    ros_data.failure_flags      = mav_data.failure_flags;
    ros_data.delta_yaw          = mav_data.delta_yaw;
    ros_data.delta_yaw_velocity = mav_data.delta_yaw_velocity;
    ros_data.gimbal_device_id   = mav_data.gimbal_device_id;

    attitude_status_pub->publish(ros_data);
}

// MOUNT_ORIENTATION (265) -> gimbal/mount_orientation
void GimbalModule::handle_mount_orientation(const mavlink_message_t &msg) {
    mavlink_mount_orientation_t mav_data;
    mavlink_msg_mount_orientation_decode(&msg, &mav_data);

    MountOrientation ros_data;
    ros_data.sysid        = msg.sysid;
    ros_data.compid       = msg.compid;
    ros_data.time_boot_ms = mav_data.time_boot_ms;
    ros_data.roll         = mav_data.roll;
    ros_data.pitch        = mav_data.pitch;
    ros_data.yaw          = mav_data.yaw;
    ros_data.yaw_absolute = mav_data.yaw_absolute;

    mount_orientation_pub->publish(ros_data);
}

} // namespace mav_ros_bridge
