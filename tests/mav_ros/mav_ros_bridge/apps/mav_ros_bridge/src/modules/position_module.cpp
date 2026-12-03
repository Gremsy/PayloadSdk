#include "mav_ros_bridge/position_module.hpp"

#include <functional>

namespace mav_ros_bridge {

using namespace mav_ros_bridge_msgs::msg;

PositionModule::PositionModule(rclcpp::Node &node, Connection &conn, DeviceIds &ids) : node(node), conn(conn), ids(ids) {
    using std::placeholders::_1;
    global_position_sub = node.create_subscription<GlobalPositionInt>("position/global_position_int", 10, std::bind(&PositionModule::global_position_int_callback, this, _1));
    gps_raw_sub         = node.create_subscription<GpsRawInt>("position/gps_raw_int", 10, std::bind(&PositionModule::gps_raw_int_callback, this, _1));
    system_time_sub     = node.create_subscription<SystemTime>("system_time", 10, std::bind(&PositionModule::system_time_callback, this, _1));
}

// position/global_position_int -> GLOBAL_POSITION_INT (33)
void PositionModule::global_position_int_callback(const GlobalPositionInt &ros_data) {
    mavlink_global_position_int_t mav_data = {};

    mav_data.time_boot_ms = ros_data.time_boot_ms;
    mav_data.lat          = ros_data.lat;
    mav_data.lon          = ros_data.lon;
    mav_data.alt          = ros_data.alt;
    mav_data.relative_alt = ros_data.relative_alt;
    mav_data.vx           = ros_data.vx;
    mav_data.vy           = ros_data.vy;
    mav_data.vz           = ros_data.vz;
    mav_data.hdg          = ros_data.hdg;

    mavlink_message_t msg;
    mavlink_msg_global_position_int_encode(ids.bridge_system_id, ids.bridge_component_id, &msg, &mav_data);
    conn.send(msg);
}

// position/gps_raw_int -> GPS_RAW_INT (24)
void PositionModule::gps_raw_int_callback(const GpsRawInt &ros_data) {
    mavlink_gps_raw_int_t mav_data = {};

    mav_data.time_usec          = ros_data.time_usec;
    mav_data.fix_type           = ros_data.fix_type;
    mav_data.lat                = ros_data.lat;
    mav_data.lon                = ros_data.lon;
    mav_data.alt                = ros_data.alt;
    mav_data.eph                = ros_data.eph;
    mav_data.epv                = ros_data.epv;
    mav_data.vel                = ros_data.vel;
    mav_data.cog                = ros_data.cog;
    mav_data.satellites_visible = ros_data.satellites_visible;
    mav_data.alt_ellipsoid      = ros_data.alt_ellipsoid;
    mav_data.h_acc              = ros_data.h_acc;
    mav_data.v_acc              = ros_data.v_acc;
    mav_data.vel_acc            = ros_data.vel_acc;
    mav_data.hdg_acc            = ros_data.hdg_acc;
    mav_data.yaw                = ros_data.yaw;

    mavlink_message_t msg;
    mavlink_msg_gps_raw_int_encode(ids.bridge_system_id, ids.bridge_component_id, &msg, &mav_data);
    conn.send(msg);
}

// system_time -> SYSTEM_TIME (2)
void PositionModule::system_time_callback(const SystemTime &ros_data) {
    mavlink_system_time_t mav_data = {};

    mav_data.time_unix_usec = ros_data.time_unix_usec;
    mav_data.time_boot_ms   = ros_data.time_boot_ms;

    mavlink_message_t msg;
    mavlink_msg_system_time_encode(ids.bridge_system_id, ids.bridge_component_id, &msg, &mav_data);
    conn.send(msg);
}

} // namespace mav_ros_bridge
