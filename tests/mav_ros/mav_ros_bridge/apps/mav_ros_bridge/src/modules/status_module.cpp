#include "mav_ros_bridge/status_module.hpp"

#include <algorithm>

namespace mav_ros_bridge {

using namespace mav_ros_bridge_msgs::msg;

StatusModule::StatusModule(rclcpp::Node &node, Connection &conn, DeviceIds &ids) : node(node), conn(conn), ids(ids) {
    statustext_pub   = node.create_publisher<Statustext>("status/statustext", 100);
    debug_pub        = node.create_publisher<Debug>("status/debug", 100);
    component_pub    = node.create_publisher<ComponentInformationBasic>("status/component_information_basic", 100);
    distance_pub     = node.create_publisher<DistanceSensor>("status/distance_sensor", 100);
    v2_extension_pub = node.create_publisher<V2Extension>("status/v2_extension", 100);
}

void StatusModule::handle_mavlink(const mavlink_message_t &msg) {
    if (!from_any_device(ids, msg)) {
        return;
    }
    switch (msg.msgid) {
        case MAVLINK_MSG_ID_STATUSTEXT:                  handle_statustext(msg); break;
        case MAVLINK_MSG_ID_DEBUG:                       handle_debug(msg); break;
        case MAVLINK_MSG_ID_COMPONENT_INFORMATION_BASIC: handle_component_information_basic(msg); break;
        case MAVLINK_MSG_ID_DISTANCE_SENSOR:             handle_distance_sensor(msg); break;
        case MAVLINK_MSG_ID_V2_EXTENSION:                handle_v2_extension(msg); break;
        default:                                         break;
    }
}

// STATUSTEXT (253) -> status/statustext
void StatusModule::handle_statustext(const mavlink_message_t &msg) {
    mavlink_statustext_t mav_data;
    mavlink_msg_statustext_decode(&msg, &mav_data);

    Statustext ros_data;
    ros_data.sysid     = msg.sysid;
    ros_data.compid    = msg.compid;
    ros_data.severity  = mav_data.severity;
    ros_data.text      = mav_string(mav_data.text, sizeof(mav_data.text));
    ros_data.id        = mav_data.id;
    ros_data.chunk_seq = mav_data.chunk_seq;

    // Print to the bridge log by severity 
    if (ros_data.severity <= MAV_SEVERITY_ERROR) {
        RCLCPP_ERROR(node.get_logger(), "[system_id=%u component_id=%u] %s", msg.sysid, msg.compid, ros_data.text.c_str());
    } else if (ros_data.severity == MAV_SEVERITY_WARNING) {
        RCLCPP_WARN(node.get_logger(), "[system_id=%u component_id=%u] %s", msg.sysid, msg.compid, ros_data.text.c_str());
    } else {
        RCLCPP_INFO(node.get_logger(), "[system_id=%u component_id=%u] %s", msg.sysid, msg.compid, ros_data.text.c_str());
    }
    statustext_pub->publish(ros_data);
}

// DEBUG (254) -> status/debug
void StatusModule::handle_debug(const mavlink_message_t &msg) {
    mavlink_debug_t mav_data;
    mavlink_msg_debug_decode(&msg, &mav_data);

    Debug ros_data;
    ros_data.sysid        = msg.sysid;
    ros_data.compid       = msg.compid;
    ros_data.time_boot_ms = mav_data.time_boot_ms;
    ros_data.ind          = mav_data.ind;
    ros_data.value        = mav_data.value;

    debug_pub->publish(ros_data);
}

// COMPONENT_INFORMATION_BASIC (396) -> status/component_information_basic
void StatusModule::handle_component_information_basic(const mavlink_message_t &msg) {
    mavlink_component_information_basic_t mav_data;
    mavlink_msg_component_information_basic_decode(&msg, &mav_data);

    ComponentInformationBasic ros_data;
    ros_data.sysid              = msg.sysid;
    ros_data.compid             = msg.compid;
    ros_data.time_boot_ms       = mav_data.time_boot_ms;
    ros_data.capabilities       = mav_data.capabilities;
    ros_data.time_manufacture_s = mav_data.time_manufacture_s;
    ros_data.vendor_name        = mav_string(mav_data.vendor_name, sizeof(mav_data.vendor_name));
    ros_data.model_name         = mav_string(mav_data.model_name, sizeof(mav_data.model_name));
    ros_data.software_version   = mav_string(mav_data.software_version, sizeof(mav_data.software_version));
    ros_data.hardware_version   = mav_string(mav_data.hardware_version, sizeof(mav_data.hardware_version));
    ros_data.serial_number      = mav_string(mav_data.serial_number, sizeof(mav_data.serial_number));

    component_pub->publish(ros_data);
}

// DISTANCE_SENSOR (132) -> status/distance_sensor
void StatusModule::handle_distance_sensor(const mavlink_message_t &msg) {
    mavlink_distance_sensor_t mav_data;
    mavlink_msg_distance_sensor_decode(&msg, &mav_data);

    DistanceSensor ros_data;
    ros_data.sysid            = msg.sysid;
    ros_data.compid           = msg.compid;
    ros_data.time_boot_ms     = mav_data.time_boot_ms;
    ros_data.min_distance     = mav_data.min_distance;
    ros_data.max_distance     = mav_data.max_distance;
    ros_data.current_distance = mav_data.current_distance;
    ros_data.type             = mav_data.type;
    ros_data.id               = mav_data.id;
    ros_data.orientation      = mav_data.orientation;
    ros_data.covariance       = mav_data.covariance;
    ros_data.horizontal_fov   = mav_data.horizontal_fov;
    ros_data.vertical_fov     = mav_data.vertical_fov;
    std::copy(mav_data.quaternion, mav_data.quaternion + MAV_ARRAY_SIZE(mav_data.quaternion), ros_data.quaternion.begin());
    ros_data.signal_quality = mav_data.signal_quality;

    distance_pub->publish(ros_data);
}

// V2_EXTENSION (248) -> status/v2_extension
void StatusModule::handle_v2_extension(const mavlink_message_t &msg) {
    mavlink_v2_extension_t mav_data;
    mavlink_msg_v2_extension_decode(&msg, &mav_data);

    V2Extension ros_data;
    ros_data.sysid            = msg.sysid;
    ros_data.compid           = msg.compid;
    ros_data.target_network   = mav_data.target_network;
    ros_data.target_system    = mav_data.target_system;
    ros_data.target_component = mav_data.target_component;
    ros_data.message_type     = mav_data.message_type;
    std::copy(mav_data.payload, mav_data.payload + MAV_ARRAY_SIZE(mav_data.payload), ros_data.payload.begin());

    v2_extension_pub->publish(ros_data);
}

} // namespace mav_ros_bridge
