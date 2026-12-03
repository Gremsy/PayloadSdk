#include "mav_ros_bridge/bridge.hpp"

#include <chrono>
#include <stdexcept>

namespace mav_ros_bridge {

Bridge::Bridge(const rclcpp::NodeOptions &options) : Node("mav_ros_bridge", options) {
    // ---------------- Parameters (config/mav_ros_bridge.yaml) ----------------
    const std::string url    = declare_parameter("connection_url", "udp://:14570@127.0.0.1:14566");
    ids.bridge_system_id     = declare_parameter("bridge_system_id", 1);
    ids.bridge_component_id  = declare_parameter("bridge_component_id", int(MAV_COMP_ID_ONBOARD_COMPUTER));
    ids.payload_system_id    = declare_parameter("payload_system_id", 1);
    ids.payload_component_id = declare_parameter("payload_component_id", int(MAV_COMP_ID_USER2));
    ids.gimbal_system_id     = declare_parameter("gimbal_system_id", 1);
    ids.gimbal_component_id  = declare_parameter("gimbal_component_id", int(MAV_COMP_ID_GIMBAL));
    ids.camera_system_id     = declare_parameter("camera_system_id", 1);
    ids.camera_component_id  = declare_parameter("camera_component_id", int(MAV_COMP_ID_CAMERA));

    // ---------------- Connection ----------------
    std::string error;
    conn = Connection::open_url(url, error);
    if (!conn) {
        throw std::runtime_error("Cannot open connection: " + error);
    }

    // ---------------- Device IDs for clients (latched) ----------------
    device_ids_pub = create_publisher<mav_ros_bridge_msgs::msg::DeviceIds>("device_ids", latched_qos());
    publish_device_ids();

    // ---------------- Modules ----------------
    gimbal    = std::make_unique<GimbalModule>(*this, *conn, ids);
    camera    = std::make_unique<CameraModule>(*this, *conn, ids);
    command   = std::make_unique<CommandModule>(*this, *conn, ids);
    param     = std::make_unique<ParamModule>(*this, *conn, ids);
    param_ext = std::make_unique<ParamExtModule>(*this, *conn, ids);
    status    = std::make_unique<StatusModule>(*this, *conn, ids);
    position  = std::make_unique<PositionModule>(*this, *conn, ids);

    // ---------------- Start receiving ----------------
    conn->start_receive([this](const mavlink_message_t &msg) { on_mavlink(msg); });

    // HEARTBEAT at 1 Hz 
    heartbeat_timer = create_wall_timer(std::chrono::seconds(1), [this]() { send_heartbeat(); });

    RCLCPP_INFO(get_logger(), "Ready: %s", conn->description().c_str());
    RCLCPP_INFO(get_logger(), "  bridge : system_id=%u component_id=%u", ids.bridge_system_id.load(), ids.bridge_component_id.load());
    RCLCPP_INFO(get_logger(), "  payload: system_id=%u component_id=%u", ids.payload_system_id.load(), ids.payload_component_id.load());
    RCLCPP_INFO(get_logger(), "  gimbal : system_id=%u component_id=%u", ids.gimbal_system_id.load(), ids.gimbal_component_id.load());
    RCLCPP_INFO(get_logger(), "  camera : system_id=%u component_id=%u", ids.camera_system_id.load(), ids.camera_component_id.load());
}

Bridge::~Bridge() {
    conn->close(); // stop the receive thread before modules are destroyed
}

void Bridge::send_heartbeat() {
    mavlink_heartbeat_t mav_data = {};

    mav_data.type          = MAV_TYPE_ONBOARD_CONTROLLER;
    mav_data.autopilot     = MAV_AUTOPILOT_INVALID;
    mav_data.system_status = MAV_STATE_ACTIVE;

    mavlink_message_t msg;
    mavlink_msg_heartbeat_encode(ids.bridge_system_id, ids.bridge_component_id, &msg, &mav_data);
    conn->send(msg);
}

// Current IDs -> topic device_ids
void Bridge::publish_device_ids() {
    mav_ros_bridge_msgs::msg::DeviceIds ros_data;
    ros_data.bridge_system_id     = ids.bridge_system_id;
    ros_data.bridge_component_id  = ids.bridge_component_id;
    ros_data.payload_system_id    = ids.payload_system_id;
    ros_data.payload_component_id = ids.payload_component_id;
    ros_data.gimbal_system_id     = ids.gimbal_system_id;
    ros_data.gimbal_component_id  = ids.gimbal_component_id;
    ros_data.camera_system_id     = ids.camera_system_id;
    ros_data.camera_component_id  = ids.camera_component_id;
    ros_data.payload_found        = ids.payload_found;
    device_ids_pub->publish(ros_data);
}

// Receive thread: dispatch MAVLink messages to the modules
void Bridge::on_mavlink(const mavlink_message_t &msg) {
    update_ids(msg);
    gimbal->handle_mavlink(msg);
    camera->handle_mavlink(msg);
    command->handle_mavlink(msg);
    param->handle_mavlink(msg);
    param_ext->handle_mavlink(msg);
    status->handle_mavlink(msg);
}

// Track device IDs 
// On change -> log + republish device_ids.
void Bridge::update_ids(const mavlink_message_t &msg) {
    bool changed = false;

    // fixed component_id (payload_component_id)
    if (msg.compid == ids.payload_component_id) {
        if (ids.payload_system_id != msg.sysid) {
            ids.payload_system_id = msg.sysid;
            RCLCPP_INFO(get_logger(), "Payload -> system_id=%u component_id=%u", msg.sysid, msg.compid);
            changed = true;
        }

        if (!ids.payload_found) {
            ids.payload_found = true;
            RCLCPP_INFO(get_logger(), "Payload found: system_id=%u component_id=%u", msg.sysid, msg.compid);
            changed = true;
        }
    }

    if (is_gimbal_component(msg.compid)) {
        if (ids.gimbal_system_id != msg.sysid || ids.gimbal_component_id != msg.compid) {
            ids.gimbal_system_id    = msg.sysid;
            ids.gimbal_component_id = msg.compid;
            RCLCPP_INFO(get_logger(), "Gimbal -> system_id=%u component_id=%u", msg.sysid, msg.compid);
            changed = true;
        }
    }

    if (is_camera_component(msg.compid)) {
        if (ids.camera_system_id != msg.sysid || ids.camera_component_id != msg.compid) {
            ids.camera_system_id    = msg.sysid;
            ids.camera_component_id = msg.compid;
            RCLCPP_INFO(get_logger(), "Camera -> system_id=%u component_id=%u", msg.sysid, msg.compid);
            changed = true;
        }
    }

    if (changed) {
        publish_device_ids();
    }
}

} // namespace mav_ros_bridge
