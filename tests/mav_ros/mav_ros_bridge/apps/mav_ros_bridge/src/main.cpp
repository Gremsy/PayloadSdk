#include <rclcpp/rclcpp.hpp>

#include "mav_ros_bridge/bridge.hpp"

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    try {
        auto node = std::make_shared<mav_ros_bridge::Bridge>();
        rclcpp::spin(node);
    } catch (const std::exception &e) {
        RCLCPP_FATAL(rclcpp::get_logger("mav_ros_bridge"), "%s", e.what());
    }
    rclcpp::shutdown();
    return 0;
}
