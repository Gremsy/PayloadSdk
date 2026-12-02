// ======================================================================
//    status/statustext                  <- STATUSTEXT (253)  
//    status/debug                       <- DEBUG (254)
//    status/component_information_basic <- COMPONENT_INFORMATION_BASIC (396) 
//    status/distance_sensor             <- DISTANCE_SENSOR (132)
//    status/v2_extension                <- V2_EXTENSION (248)
// ======================================================================
#ifndef MAV_ROS_BRIDGE_STATUS_MODULE_HPP
#define MAV_ROS_BRIDGE_STATUS_MODULE_HPP

#include <mav_ros_bridge_msgs/msg/statustext.hpp>
#include <mav_ros_bridge_msgs/msg/debug.hpp>
#include <mav_ros_bridge_msgs/msg/component_information_basic.hpp>
#include <mav_ros_bridge_msgs/msg/distance_sensor.hpp>
#include <mav_ros_bridge_msgs/msg/v2_extension.hpp>

#include "mav_ros_bridge/common.hpp"

namespace mav_ros_bridge {

class StatusModule {
public:
    StatusModule(rclcpp::Node &node, Connection &conn, DeviceIds &ids);
    void handle_mavlink(const mavlink_message_t &msg); // receive thread

private:
    void handle_statustext(const mavlink_message_t &msg);                  // 253
    void handle_debug(const mavlink_message_t &msg);                       // 254
    void handle_component_information_basic(const mavlink_message_t &msg); // 396
    void handle_distance_sensor(const mavlink_message_t &msg);             // 132
    void handle_v2_extension(const mavlink_message_t &msg);                // 248

    rclcpp::Node &node;
    Connection &conn;
    DeviceIds &ids;

    rclcpp::Publisher<mav_ros_bridge_msgs::msg::Statustext>::SharedPtr statustext_pub;
    rclcpp::Publisher<mav_ros_bridge_msgs::msg::Debug>::SharedPtr debug_pub;
    rclcpp::Publisher<mav_ros_bridge_msgs::msg::ComponentInformationBasic>::SharedPtr component_pub;
    rclcpp::Publisher<mav_ros_bridge_msgs::msg::DistanceSensor>::SharedPtr distance_pub;
    rclcpp::Publisher<mav_ros_bridge_msgs::msg::V2Extension>::SharedPtr v2_extension_pub;
};

} // namespace mav_ros_bridge

#endif // MAV_ROS_BRIDGE_STATUS_MODULE_HPP
