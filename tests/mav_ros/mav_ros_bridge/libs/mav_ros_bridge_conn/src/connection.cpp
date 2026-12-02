#include "mav_ros_bridge_conn/connection.hpp"

#include <poll.h>
#include <unistd.h>

#include <cstdlib>

#include "mav_ros_bridge_conn/serial_connection.hpp"
#include "mav_ros_bridge_conn/udp_connection.hpp"

namespace mav_ros_bridge_conn {

namespace {
// "ip:port" -> ip, port. ip may be empty (":14570")
bool split_host_port(const std::string &s, std::string &host, uint16_t &port) {
    const auto colon = s.rfind(':');
    if (colon == std::string::npos) {
        return false;
    }
    host         = s.substr(0, colon);
    const long p = std::strtol(s.c_str() + colon + 1, nullptr, 10);
    if (p <= 0 || p > 65535) {
        return false;
    }
    port = static_cast<uint16_t>(p);
    return true;
}
} // namespace

std::unique_ptr<Connection> Connection::open_url(const std::string &url, std::string &error) {
    std::unique_ptr<Connection> conn;

    if (url.rfind("udp://", 0) == 0) {
        // udp://[bind_ip]:bind_port[@remote_ip:remote_port]
        const std::string rest = url.substr(6);
        const auto at          = rest.find('@');
        std::string bind_ip, remote_ip;
        uint16_t bind_port = 0, remote_port = 0;
        if (!split_host_port(rest.substr(0, at), bind_ip, bind_port)) {
            error = "Invalid UDP URL (expected udp://[ip]:port@ip:port): " + url;
            return nullptr;
        }
        if (at != std::string::npos && !split_host_port(rest.substr(at + 1), remote_ip, remote_port)) {
            error = "Invalid UDP remote address: " + url;
            return nullptr;
        }
        conn = std::make_unique<UdpConnection>(bind_ip, bind_port, remote_ip, remote_port);
    } else if (url.rfind("serial://", 0) == 0) {
        // serial:///dev/ttyUSB0:921600
        const std::string rest = url.substr(9);
        const auto colon       = rest.rfind(':');
        const int baud         = (colon == std::string::npos) ? 57600 : std::atoi(rest.c_str() + colon + 1);
        conn                   = std::make_unique<SerialConnection>(rest.substr(0, colon), baud);
    } else {
        error = "Unsupported URL (only udp:// or serial://): " + url;
        return nullptr;
    }

    if (!conn->is_open()) {
        error = conn->last_error();
        return nullptr;
    }
    return conn;
}

Connection::~Connection() {
    close();
}

void Connection::start_receive(ReceiveCallback callback) {
    if (!is_open() || running) {
        return;
    }
    receive_callback = std::move(callback);
    running          = true;
    rx_thread        = std::thread(&Connection::receive_loop, this);
}

void Connection::close() {
    running = false;
    if (rx_thread.joinable()) {
        rx_thread.join();
    }
    if (fd >= 0) {
        ::close(fd);
        fd = -1;
    }
}

bool Connection::send(const mavlink_message_t &message) {
    if (!is_open()) {
        return false;
    }
    uint8_t buf[MAVLINK_MAX_PACKET_LEN];
    const uint16_t len = mavlink_msg_to_send_buffer(buf, &message);

    std::lock_guard<std::mutex> lock(send_mutex);
    return write_bytes(buf, len) == len;
}

void Connection::receive_loop() {
    uint8_t buf[2048];
    mavlink_message_t msg;
    mavlink_status_t status;

    while (running) {
        // Wait at most 100 ms so 'running' is checked and the loop can exit
        pollfd pfd{fd, POLLIN, 0};
        if (::poll(&pfd, 1, 100) <= 0) {
            continue;
        }
        const ssize_t n = read_bytes(buf, sizeof(buf));
        for (ssize_t i = 0; i < n; i++) {
            if (mavlink_frame_char_buffer(&rx_buffer, &rx_status, buf[i], &msg, &status) == MAVLINK_FRAMING_OK && receive_callback) {
                receive_callback(msg);
            }
        }
    }
}

} // namespace mav_ros_bridge_conn
