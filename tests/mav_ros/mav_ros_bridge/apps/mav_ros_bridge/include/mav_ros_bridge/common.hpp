// Shared types and helpers of mav_ros_bridge
#ifndef MAV_ROS_BRIDGE_COMMON_HPP
#define MAV_ROS_BRIDGE_COMMON_HPP

#include <algorithm>
#include <atomic>
#include <cstdint>
#include <cstring>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <common/mavlink.h>
#include <mav_ros_bridge_conn/connection.hpp>

namespace mav_ros_bridge {

using mav_ros_bridge_conn::Connection;

struct DeviceIds {
    std::atomic<uint8_t> bridge_system_id{1};                               
    std::atomic<uint8_t> bridge_component_id{MAV_COMP_ID_ONBOARD_COMPUTER}; 

    std::atomic<uint8_t> payload_system_id{1}; 
    std::atomic<uint8_t> payload_component_id{MAV_COMP_ID_USER2};

    std::atomic<uint8_t> gimbal_system_id{1};
    std::atomic<uint8_t> gimbal_component_id{MAV_COMP_ID_GIMBAL};

    std::atomic<uint8_t> camera_system_id{1};
    std::atomic<uint8_t> camera_component_id{MAV_COMP_ID_CAMERA};

    std::atomic<bool> payload_found{false}; // a message from the payload app was received
};

// compid is a gimbal (MAV_COMP_ID_GIMBAL, GIMBAL2..GIMBAL6)
inline bool is_gimbal_component(uint8_t compid) {
    return compid == MAV_COMP_ID_GIMBAL || (compid >= MAV_COMP_ID_GIMBAL2 && compid <= MAV_COMP_ID_GIMBAL6);
}

// compid is a camera (MAV_COMP_ID_CAMERA .. CAMERA6)
inline bool is_camera_component(uint8_t compid) {
    return compid >= MAV_COMP_ID_CAMERA && compid <= MAV_COMP_ID_CAMERA6;
}

inline bool from_payload(const DeviceIds &ids, const mavlink_message_t &m) {
    return m.sysid == ids.payload_system_id && m.compid == ids.payload_component_id;
}
inline bool from_gimbal(const DeviceIds &ids, const mavlink_message_t &m) {
    return m.sysid == ids.gimbal_system_id && m.compid == ids.gimbal_component_id;
}
inline bool from_camera(const DeviceIds &ids, const mavlink_message_t &m) {
    return m.sysid == ids.camera_system_id && m.compid == ids.camera_component_id;
}
// From any payload device (payload app / gimbal / camera)
inline bool from_any_device(const DeviceIds &ids, const mavlink_message_t &m) {
    return from_payload(ids, m) || from_gimbal(ids, m) || from_camera(ids, m);
}

// MAVLink char[N] may have no trailing '\0' -> read at most N chars
inline std::string mav_string(const char *s, size_t n) {
    return std::string(s, strnlen(s, n));
}

// string -> MAVLink char[N] (truncated to N, no '\0' needed when full)
inline void mav_string_copy(char *dst, size_t n, const std::string &src) {
    std::memset(dst, 0, n);
    std::memcpy(dst, src.data(), std::min(n, src.size()));
}

// Array size in a MAVLink struct (packed struct, std::size not usable)
#define MAV_ARRAY_SIZE(arr) (sizeof(arr) / sizeof((arr)[0]))

// Latched QoS: late subscribers get the last value
inline rclcpp::QoS latched_qos(size_t depth = 1) {
    return rclcpp::QoS(depth).transient_local();
}

} // namespace mav_ros_bridge

#endif // MAV_ROS_BRIDGE_COMMON_HPP
