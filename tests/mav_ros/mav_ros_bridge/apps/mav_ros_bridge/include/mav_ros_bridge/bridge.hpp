#ifndef MAV_ROS_BRIDGE_BRIDGE_HPP
#define MAV_ROS_BRIDGE_BRIDGE_HPP

#include <memory>

#include <mav_ros_bridge_msgs/msg/device_ids.hpp>

#include "mav_ros_bridge/common.hpp"
#include "mav_ros_bridge/camera_module.hpp"
#include "mav_ros_bridge/command_module.hpp"
#include "mav_ros_bridge/gimbal_module.hpp"
#include "mav_ros_bridge/param_module.hpp"
#include "mav_ros_bridge/param_ext_module.hpp"
#include "mav_ros_bridge/position_module.hpp"
#include "mav_ros_bridge/status_module.hpp"

namespace mav_ros_bridge {

class Bridge : public rclcpp::Node {
public:
    explicit Bridge(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());
    ~Bridge() override;

private:
    void send_heartbeat();
    void on_mavlink(const mavlink_message_t &msg); // receive thread
    void update_ids(const mavlink_message_t &msg); // track payload / gimbal / camera IDs
    void publish_device_ids();                     // current IDs -> topic device_ids

    std::unique_ptr<Connection> conn;
    DeviceIds ids;

    std::unique_ptr<GimbalModule> gimbal;
    std::unique_ptr<CameraModule> camera;
    std::unique_ptr<CommandModule> command;
    std::unique_ptr<ParamModule> param;
    std::unique_ptr<ParamExtModule> param_ext;
    std::unique_ptr<StatusModule> status;
    std::unique_ptr<PositionModule> position;

    rclcpp::Publisher<mav_ros_bridge_msgs::msg::DeviceIds>::SharedPtr device_ids_pub;
    rclcpp::TimerBase::SharedPtr heartbeat_timer;
};

} // namespace mav_ros_bridge

#endif // MAV_ROS_BRIDGE_BRIDGE_HPP
