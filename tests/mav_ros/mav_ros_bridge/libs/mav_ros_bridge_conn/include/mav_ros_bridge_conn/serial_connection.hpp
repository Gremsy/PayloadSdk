#ifndef MAV_ROS_BRIDGE_CONN_SERIAL_CONNECTION_HPP
#define MAV_ROS_BRIDGE_CONN_SERIAL_CONNECTION_HPP

#include <string>

#include "mav_ros_bridge_conn/connection.hpp"

namespace mav_ros_bridge_conn {

class SerialConnection : public Connection {
public:
    SerialConnection(const std::string &device, int baudrate);
    ~SerialConnection() override;

    std::string description() const override;

protected:
    ssize_t read_bytes(uint8_t *buf, size_t len) override;
    ssize_t write_bytes(const uint8_t *buf, size_t len) override;

private:
    std::string device;
    int baudrate;
};

} // namespace mav_ros_bridge_conn

#endif // MAV_ROS_BRIDGE_CONN_SERIAL_CONNECTION_HPP
