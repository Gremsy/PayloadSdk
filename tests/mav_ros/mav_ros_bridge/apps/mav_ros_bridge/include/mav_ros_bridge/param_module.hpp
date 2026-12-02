// ======================================================================
//  ParamModule: standard params
//    param/request_read (sub) -> PARAM_REQUEST_READ (20)
//    param/request_list (sub) -> PARAM_REQUEST_LIST (21)
//    param/set          (sub) -> PARAM_SET (23)
//    param/value        (pub) <- PARAM_VALUE (22)
// ======================================================================
#ifndef MAV_ROS_BRIDGE_PARAM_MODULE_HPP
#define MAV_ROS_BRIDGE_PARAM_MODULE_HPP

#include <mav_ros_bridge_msgs/msg/param_request_list.hpp>
#include <mav_ros_bridge_msgs/msg/param_request_read.hpp>
#include <mav_ros_bridge_msgs/msg/param_set.hpp>
#include <mav_ros_bridge_msgs/msg/param_value.hpp>

#include "mav_ros_bridge/common.hpp"

namespace mav_ros_bridge {

class ParamModule {
public:
    ParamModule(rclcpp::Node &node, Connection &conn, DeviceIds &ids);
    void handle_mavlink(const mavlink_message_t &msg); // receive thread

private:
    using ParamRequestRead = mav_ros_bridge_msgs::msg::ParamRequestRead;
    using ParamRequestList = mav_ros_bridge_msgs::msg::ParamRequestList;
    using ParamSet         = mav_ros_bridge_msgs::msg::ParamSet;
    using ParamValue       = mav_ros_bridge_msgs::msg::ParamValue;

    // ROS -> MAVLink
    void request_read_callback(const ParamRequestRead &ros_data);
    void request_list_callback(const ParamRequestList &ros_data);
    void set_callback(const ParamSet &ros_data);

    // MAVLink -> ROS
    void handle_param_value(const mavlink_message_t &msg); // 22

    rclcpp::Node &node;
    Connection &conn;
    DeviceIds &ids;

    rclcpp::Subscription<ParamRequestRead>::SharedPtr request_read_sub;
    rclcpp::Subscription<ParamRequestList>::SharedPtr request_list_sub;
    rclcpp::Subscription<ParamSet>::SharedPtr set_sub;
    rclcpp::Publisher<ParamValue>::SharedPtr value_pub;
};

} // namespace mav_ros_bridge

#endif // MAV_ROS_BRIDGE_PARAM_MODULE_HPP
