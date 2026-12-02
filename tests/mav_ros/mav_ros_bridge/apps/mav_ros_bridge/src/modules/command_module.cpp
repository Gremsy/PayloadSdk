#include "mav_ros_bridge/command_module.hpp"

#include <functional>

namespace mav_ros_bridge {

CommandModule::CommandModule(rclcpp::Node &node, Connection &conn, DeviceIds &ids) : node(node), conn(conn), ids(ids) {
    using std::placeholders::_1;
    command_long_sub = node.create_subscription<CommandLong>("command/long", 10, std::bind(&CommandModule::command_long_callback, this, _1));
    command_ack_pub  = node.create_publisher<CommandAck>("command/ack", 10);
}

// ----------------------------------------------------------------------
//  ROS -> MAVLink
// ----------------------------------------------------------------------
// command/long -> COMMAND_LONG (76)
void CommandModule::command_long_callback(const CommandLong &ros_data) {
    mavlink_command_long_t mav_data = {};

    mav_data.target_system    = ros_data.target_system;
    mav_data.target_component = ros_data.target_component;
    mav_data.command          = ros_data.command;
    mav_data.confirmation     = ros_data.confirmation;
    mav_data.param1           = ros_data.param1;
    mav_data.param2           = ros_data.param2;
    mav_data.param3           = ros_data.param3;
    mav_data.param4           = ros_data.param4;
    mav_data.param5           = ros_data.param5;
    mav_data.param6           = ros_data.param6;
    mav_data.param7           = ros_data.param7;

    mavlink_message_t msg;
    mavlink_msg_command_long_encode(ids.bridge_system_id, ids.bridge_component_id, &msg, &mav_data);
    conn.send(msg);
}

// ----------------------------------------------------------------------
//  MAVLink -> ROS 
// ----------------------------------------------------------------------
void CommandModule::handle_mavlink(const mavlink_message_t &msg) {
    if (!from_any_device(ids, msg)) {
        return;
    }
    switch (msg.msgid) {
        case MAVLINK_MSG_ID_COMMAND_ACK: handle_command_ack(msg); break;
        default:                         break;
    }
}

// COMMAND_ACK (77) -> command/ack
void CommandModule::handle_command_ack(const mavlink_message_t &msg) {
    mavlink_command_ack_t mav_data;
    mavlink_msg_command_ack_decode(&msg, &mav_data);

    CommandAck ros_data;
    ros_data.sysid            = msg.sysid;
    ros_data.compid           = msg.compid;
    ros_data.command          = mav_data.command;
    ros_data.result           = mav_data.result;
    ros_data.progress         = mav_data.progress;
    ros_data.result_param2    = mav_data.result_param2;
    ros_data.target_system    = mav_data.target_system;
    ros_data.target_component = mav_data.target_component;
    command_ack_pub->publish(ros_data);
}

} // namespace mav_ros_bridge
