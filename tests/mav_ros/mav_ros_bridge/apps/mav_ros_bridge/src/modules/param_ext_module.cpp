#include "mav_ros_bridge/param_ext_module.hpp"

#include <algorithm>
#include <functional>

namespace mav_ros_bridge {

ParamExtModule::ParamExtModule(rclcpp::Node &node, Connection &conn, DeviceIds &ids) : node(node), conn(conn), ids(ids) {
    using std::placeholders::_1;
    request_read_sub = node.create_subscription<ParamExtRequestRead>("param/ext_request_read", 100, std::bind(&ParamExtModule::request_read_callback, this, _1));
    request_list_sub = node.create_subscription<ParamExtRequestList>("param/ext_request_list", 100, std::bind(&ParamExtModule::request_list_callback, this, _1));
    set_sub          = node.create_subscription<ParamExtSet>("param/ext_set", 100, std::bind(&ParamExtModule::set_callback, this, _1));

    value_pub = node.create_publisher<ParamExtValue>("param/ext_value", 100);
    ack_pub   = node.create_publisher<ParamExtAck>("param/ext_ack", 100);
}

// ----------------------------------------------------------------------
//  ROS -> MAVLink
// ----------------------------------------------------------------------
// param/ext_request_read -> PARAM_EXT_REQUEST_READ (320)
void ParamExtModule::request_read_callback(const ParamExtRequestRead &ros_data) {
    mavlink_param_ext_request_read_t mav_data = {};

    mav_data.target_system    = ros_data.target_system;
    mav_data.target_component = ros_data.target_component;
    mav_string_copy(mav_data.param_id, sizeof(mav_data.param_id), ros_data.param_id);
    mav_data.param_index = ros_data.param_index;

    mavlink_message_t msg;
    mavlink_msg_param_ext_request_read_encode(ids.bridge_system_id, ids.bridge_component_id, &msg, &mav_data);
    conn.send(msg);
}

// param/ext_request_list -> PARAM_EXT_REQUEST_LIST (321)
void ParamExtModule::request_list_callback(const ParamExtRequestList &ros_data) {
    mavlink_param_ext_request_list_t mav_data = {};

    mav_data.target_system    = ros_data.target_system;
    mav_data.target_component = ros_data.target_component;

    mavlink_message_t msg;
    mavlink_msg_param_ext_request_list_encode(ids.bridge_system_id, ids.bridge_component_id, &msg, &mav_data);
    conn.send(msg);
}

// param/ext_set -> PARAM_EXT_SET (323)
void ParamExtModule::set_callback(const ParamExtSet &ros_data) {
    mavlink_param_ext_set_t mav_data = {};

    mav_data.target_system    = ros_data.target_system;
    mav_data.target_component = ros_data.target_component;
    mav_string_copy(mav_data.param_id, sizeof(mav_data.param_id), ros_data.param_id);
    std::copy(ros_data.param_value.begin(), ros_data.param_value.end(), mav_data.param_value);
    mav_data.param_type = ros_data.param_type;

    mavlink_message_t msg;
    mavlink_msg_param_ext_set_encode(ids.bridge_system_id, ids.bridge_component_id, &msg, &mav_data);
    conn.send(msg);
}

// ----------------------------------------------------------------------
//  MAVLink -> ROS 
// ----------------------------------------------------------------------
void ParamExtModule::handle_mavlink(const mavlink_message_t &msg) {
    if (!from_any_device(ids, msg)) {
        return;
    }
    switch (msg.msgid) {
        case MAVLINK_MSG_ID_PARAM_EXT_VALUE: handle_param_ext_value(msg); break;
        case MAVLINK_MSG_ID_PARAM_EXT_ACK:   handle_param_ext_ack(msg); break;
        default:                             break;
    }
}

// PARAM_EXT_VALUE (322) -> param/ext_value
void ParamExtModule::handle_param_ext_value(const mavlink_message_t &msg) {
    mavlink_param_ext_value_t mav_data;
    mavlink_msg_param_ext_value_decode(&msg, &mav_data);

    ParamExtValue ros_data;
    ros_data.sysid    = msg.sysid;
    ros_data.compid   = msg.compid;
    ros_data.param_id = mav_string(mav_data.param_id, sizeof(mav_data.param_id));
    std::copy(mav_data.param_value, mav_data.param_value + MAV_ARRAY_SIZE(mav_data.param_value), ros_data.param_value.begin());
    ros_data.param_type  = mav_data.param_type;
    ros_data.param_count = mav_data.param_count;
    ros_data.param_index = mav_data.param_index;
    value_pub->publish(ros_data);
}

// PARAM_EXT_ACK (324) -> param/ext_ack
void ParamExtModule::handle_param_ext_ack(const mavlink_message_t &msg) {
    mavlink_param_ext_ack_t mav_data;
    mavlink_msg_param_ext_ack_decode(&msg, &mav_data);

    ParamExtAck ros_data;
    ros_data.sysid    = msg.sysid;
    ros_data.compid   = msg.compid;
    ros_data.param_id = mav_string(mav_data.param_id, sizeof(mav_data.param_id));
    std::copy(mav_data.param_value, mav_data.param_value + MAV_ARRAY_SIZE(mav_data.param_value), ros_data.param_value.begin());
    ros_data.param_type   = mav_data.param_type;
    ros_data.param_result = mav_data.param_result;
    ack_pub->publish(ros_data);
}

} // namespace mav_ros_bridge
