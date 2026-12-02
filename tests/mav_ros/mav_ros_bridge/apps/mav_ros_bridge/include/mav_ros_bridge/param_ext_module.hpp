// ======================================================================
//  ParamExtModule: extended params (PARAM_EXT_*)
//    param/ext_request_read (sub) -> PARAM_EXT_REQUEST_READ (320)
//    param/ext_request_list (sub) -> PARAM_EXT_REQUEST_LIST (321)
//    param/ext_set          (sub) -> PARAM_EXT_SET (323)
//    param/ext_value        (pub) <- PARAM_EXT_VALUE (322)  
//    param/ext_ack          (pub) <- PARAM_EXT_ACK (324)    
// ======================================================================
#ifndef MAV_ROS_BRIDGE_PARAM_EXT_MODULE_HPP
#define MAV_ROS_BRIDGE_PARAM_EXT_MODULE_HPP

#include <mav_ros_bridge_msgs/msg/param_ext_ack.hpp>
#include <mav_ros_bridge_msgs/msg/param_ext_request_list.hpp>
#include <mav_ros_bridge_msgs/msg/param_ext_request_read.hpp>
#include <mav_ros_bridge_msgs/msg/param_ext_set.hpp>
#include <mav_ros_bridge_msgs/msg/param_ext_value.hpp>

#include "mav_ros_bridge/common.hpp"

namespace mav_ros_bridge {

class ParamExtModule {
public:
    ParamExtModule(rclcpp::Node &node, Connection &conn, DeviceIds &ids);
    void handle_mavlink(const mavlink_message_t &msg); // receive thread

private:
    using ParamExtRequestRead = mav_ros_bridge_msgs::msg::ParamExtRequestRead;
    using ParamExtRequestList = mav_ros_bridge_msgs::msg::ParamExtRequestList;
    using ParamExtSet         = mav_ros_bridge_msgs::msg::ParamExtSet;
    using ParamExtValue       = mav_ros_bridge_msgs::msg::ParamExtValue;
    using ParamExtAck         = mav_ros_bridge_msgs::msg::ParamExtAck;

    // ROS -> MAVLink
    void request_read_callback(const ParamExtRequestRead &ros_data);
    void request_list_callback(const ParamExtRequestList &ros_data);
    void set_callback(const ParamExtSet &ros_data);

    // MAVLink -> ROS
    void handle_param_ext_value(const mavlink_message_t &msg); // 322
    void handle_param_ext_ack(const mavlink_message_t &msg);   // 324

    rclcpp::Node &node;
    Connection &conn;
    DeviceIds &ids;

    rclcpp::Subscription<ParamExtRequestRead>::SharedPtr request_read_sub;
    rclcpp::Subscription<ParamExtRequestList>::SharedPtr request_list_sub;
    rclcpp::Subscription<ParamExtSet>::SharedPtr set_sub;
    rclcpp::Publisher<ParamExtValue>::SharedPtr value_pub;
    rclcpp::Publisher<ParamExtAck>::SharedPtr ack_pub;
};

} // namespace mav_ros_bridge

#endif // MAV_ROS_BRIDGE_PARAM_EXT_MODULE_HPP
