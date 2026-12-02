// MAVLink over UDP
#ifndef MAV_ROS_BRIDGE_CONN_UDP_CONNECTION_HPP
#define MAV_ROS_BRIDGE_CONN_UDP_CONNECTION_HPP

#include <netinet/in.h>

#include <mutex>
#include <string>

#include "mav_ros_bridge_conn/connection.hpp"

namespace mav_ros_bridge_conn {

class UdpConnection : public Connection {
public:
    UdpConnection(const std::string &bind_ip, uint16_t bind_port, const std::string &remote_ip, uint16_t remote_port);
    ~UdpConnection() override;

    std::string description() const override;

protected:
    ssize_t read_bytes(uint8_t *buf, size_t len) override;
    ssize_t write_bytes(const uint8_t *buf, size_t len) override;

private:
    std::string bind_ip, remote_ip;
    uint16_t bind_port, remote_port;
    mutable std::mutex remote_mutex;
    sockaddr_in remote_addr{};
    bool remote_known = false;
};

} // namespace mav_ros_bridge_conn

#endif // MAV_ROS_BRIDGE_CONN_UDP_CONNECTION_HPP
