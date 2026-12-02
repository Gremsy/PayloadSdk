// ======================================================================
//    position/global_position_int (sub) -> GLOBAL_POSITION_INT (33)
//    position/gps_raw_int         (sub) -> GPS_RAW_INT (24)
//    system_time                  (sub) -> SYSTEM_TIME (2)
// ======================================================================
#ifndef MAV_ROS_BRIDGE_POSITION_MODULE_HPP
#define MAV_ROS_BRIDGE_POSITION_MODULE_HPP

#include <mav_ros_bridge_msgs/msg/global_position_int.hpp>
#include <mav_ros_bridge_msgs/msg/gps_raw_int.hpp>
#include <mav_ros_bridge_msgs/msg/system_time.hpp>

#include "mav_ros_bridge/common.hpp"

namespace mav_ros_bridge {

class PositionModule {
public:
    PositionModule(rclcpp::Node &node, Connection &conn, DeviceIds &ids);

private:
    void global_position_int_callback(const mav_ros_bridge_msgs::msg::GlobalPositionInt &ros_data);
    void gps_raw_int_callback(const mav_ros_bridge_msgs::msg::GpsRawInt &ros_data);
    void system_time_callback(const mav_ros_bridge_msgs::msg::SystemTime &ros_data);

    rclcpp::Node &node;
    Connection &conn;
    DeviceIds &ids;

    rclcpp::Subscription<mav_ros_bridge_msgs::msg::GlobalPositionInt>::SharedPtr global_position_sub;
    rclcpp::Subscription<mav_ros_bridge_msgs::msg::GpsRawInt>::SharedPtr gps_raw_sub;
    rclcpp::Subscription<mav_ros_bridge_msgs::msg::SystemTime>::SharedPtr system_time_sub;
};

} // namespace mav_ros_bridge

#endif // MAV_ROS_BRIDGE_POSITION_MODULE_HPP
