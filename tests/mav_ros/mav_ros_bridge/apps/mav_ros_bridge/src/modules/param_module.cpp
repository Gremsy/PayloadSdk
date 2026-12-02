#include "mav_ros_bridge/param_module.hpp"

#include <functional>

namespace mav_ros_bridge {

ParamModule::ParamModule(rclcpp::Node &node, Connection &conn, DeviceIds &ids) : node(node), conn(conn), ids(ids) {
    using std::placeholders::_1;
    request_read_sub = node.create_subscription<ParamRequestRead>("param/request_read", 100, std::bind(&ParamModule::request_read_callback, this, _1));
    request_list_sub = node.create_subscription<ParamRequestList>("param/request_list", 100, std::bind(&ParamModule::request_list_callback, this, _1));
    set_sub          = node.create_subscription<ParamSet>("param/set", 100, std::bind(&ParamModule::set_callback, this, _1));

    value_pub = node.create_publisher<ParamValue>("param/value", 100);
}

// ----------------------------------------------------------------------
//  ROS -> MAVLink
// ----------------------------------------------------------------------
// param/request_read -> PARAM_REQUEST_READ (20)
void ParamModule::request_read_callback(const ParamRequestRead &ros_data) {
    mavlink_param_request_read_t mav_data = {};

    mav_data.target_system    = ros_data.target_system;
    mav_data.target_component = ros_data.target_component;
    mav_string_copy(mav_data.param_id, sizeof(mav_data.param_id), ros_data.param_id);
    mav_data.param_index = ros_data.param_index;

    mavlink_message_t msg;
    mavlink_msg_param_request_read_encode(ids.bridge_system_id, ids.bridge_component_id, &msg, &mav_data);
    conn.send(msg);
}

// param/request_list -> PARAM_REQUEST_LIST (21)
void ParamModule::request_list_callback(const ParamRequestList &ros_data) {
    mavlink_param_request_list_t mav_data = {};

    mav_data.target_system    = ros_data.target_system;
    mav_data.target_component = ros_data.target_component;

    mavlink_message_t msg;
    mavlink_msg_param_request_list_encode(ids.bridge_system_id, ids.bridge_component_id, &msg, &mav_data);
    conn.send(msg);
}

// param/set -> PARAM_SET (23)
void ParamModule::set_callback(const ParamSet &ros_data) {
    mavlink_param_set_t mav_data = {};

    mav_data.target_system    = ros_data.target_system;
    mav_data.target_component = ros_data.target_component;
    mav_string_copy(mav_data.param_id, sizeof(mav_data.param_id), ros_data.param_id);
    mav_data.param_value = ros_data.param_value;
    mav_data.param_type  = ros_data.param_type;

    mavlink_message_t msg;
    mavlink_msg_param_set_encode(ids.bridge_system_id, ids.bridge_component_id, &msg, &mav_data);
    conn.send(msg);
}

// ----------------------------------------------------------------------
//  MAVLink -> ROS
// ----------------------------------------------------------------------
void ParamModule::handle_mavlink(const mavlink_message_t &msg) {
    if (!from_any_device(ids, msg)) {
        return;
    }
    switch (msg.msgid) {
        case MAVLINK_MSG_ID_PARAM_VALUE: handle_param_value(msg); break;
        default:                         break;
    }
}

// PARAM_VALUE (22) -> param/value
void ParamModule::handle_param_value(const mavlink_message_t &msg) {
    mavlink_param_value_t mav_data;
    mavlink_msg_param_value_decode(&msg, &mav_data);

    ParamValue ros_data;
    ros_data.sysid       = msg.sysid;
    ros_data.compid      = msg.compid;
    ros_data.param_id    = mav_string(mav_data.param_id, sizeof(mav_data.param_id));
    ros_data.param_value = mav_data.param_value;
    ros_data.param_type  = mav_data.param_type;
    ros_data.param_count = mav_data.param_count;
    ros_data.param_index = mav_data.param_index;
    value_pub->publish(ros_data);
}

} // namespace mav_ros_bridge
