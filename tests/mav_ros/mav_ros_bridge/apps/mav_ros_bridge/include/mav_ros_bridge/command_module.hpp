// ======================================================================
//  CommandModule
//    command/long (sub) -> COMMAND_LONG (76)
//    command/ack  (pub) <- COMMAND_ACK (77)
// ======================================================================
#ifndef MAV_ROS_BRIDGE_COMMAND_MODULE_HPP
#define MAV_ROS_BRIDGE_COMMAND_MODULE_HPP

#include <mav_ros_bridge_msgs/msg/command_ack.hpp>
#include <mav_ros_bridge_msgs/msg/command_long.hpp>

#include "mav_ros_bridge/common.hpp"

namespace mav_ros_bridge {

class CommandModule {
public:
    CommandModule(rclcpp::Node &node, Connection &conn, DeviceIds &ids);
    void handle_mavlink(const mavlink_message_t &msg); // receive thread

private:
    using CommandLong = mav_ros_bridge_msgs::msg::CommandLong;
    using CommandAck  = mav_ros_bridge_msgs::msg::CommandAck;

    // ROS -> MAVLink
    void command_long_callback(const CommandLong &ros_data);

    // MAVLink -> ROS
    void handle_command_ack(const mavlink_message_t &msg);

    rclcpp::Node &node;
    Connection &conn;
    DeviceIds &ids;

    rclcpp::Subscription<CommandLong>::SharedPtr command_long_sub;
    rclcpp::Publisher<CommandAck>::SharedPtr command_ack_pub;
};

} // namespace mav_ros_bridge

#endif // MAV_ROS_BRIDGE_COMMAND_MODULE_HPP
