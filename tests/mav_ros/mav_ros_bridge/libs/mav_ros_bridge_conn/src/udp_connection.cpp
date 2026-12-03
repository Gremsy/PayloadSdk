#include "mav_ros_bridge_conn/udp_connection.hpp"

#include <arpa/inet.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>

namespace mav_ros_bridge_conn {

UdpConnection::UdpConnection(const std::string &bind_ip, uint16_t bind_port, const std::string &remote_ip, uint16_t remote_port)
    : bind_ip(bind_ip), remote_ip(remote_ip), bind_port(bind_port), remote_port(remote_port) {
    fd = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0) {
        error_message = std::string("socket(): ") + std::strerror(errno);
        return;
    }

    sockaddr_in local{};
    local.sin_family      = AF_INET;
    local.sin_port        = htons(bind_port);
    local.sin_addr.s_addr = htonl(INADDR_ANY);
    if (!bind_ip.empty() && ::inet_pton(AF_INET, bind_ip.c_str(), &local.sin_addr) != 1) {
        error_message = "Invalid bind IP: " + bind_ip;
        close();
        return;
    }
    if (::bind(fd, reinterpret_cast<sockaddr *>(&local), sizeof(local)) < 0) {
        error_message = "bind port " + std::to_string(bind_port) + ": " + std::strerror(errno);
        close();
        return;
    }

    if (!remote_ip.empty()) {
        remote_addr.sin_family = AF_INET;
        remote_addr.sin_port   = htons(remote_port);
        if (::inet_pton(AF_INET, remote_ip.c_str(), &remote_addr.sin_addr) != 1) {
            error_message = "Invalid remote IP: " + remote_ip;
            close();
            return;
        }
        remote_known = true;
    }
}

UdpConnection::~UdpConnection() {
    close(); // stop the receive thread before subclass members are destroyed
}

std::string UdpConnection::description() const {
    std::string s = "udp " + bind_ip + ":" + std::to_string(bind_port) + " -> ";
    return s + (remote_ip.empty() ? std::string("(last sender)") : remote_ip + ":" + std::to_string(remote_port));
}

ssize_t UdpConnection::read_bytes(uint8_t *buf, size_t len) {
    sockaddr_in from{};
    socklen_t from_len = sizeof(from);
    const ssize_t n    = ::recvfrom(fd, buf, len, 0, reinterpret_cast<sockaddr *>(&from), &from_len);
    if (n > 0 && remote_ip.empty()) {
        // No remote configured: reply to the sender
        std::lock_guard<std::mutex> lock(remote_mutex);
        remote_addr  = from;
        remote_known = true;
    }
    return n;
}

ssize_t UdpConnection::write_bytes(const uint8_t *buf, size_t len) {
    sockaddr_in to;
    {
        std::lock_guard<std::mutex> lock(remote_mutex);
        if (!remote_known) {
            return -1; // destination unknown yet
        }
        to = remote_addr;
    }
    return ::sendto(fd, buf, len, 0, reinterpret_cast<const sockaddr *>(&to), sizeof(to));
}

} // namespace mav_ros_bridge_conn
