#ifndef MAV_ROS_BRIDGE_CONN_CONNECTION_HPP
#define MAV_ROS_BRIDGE_CONN_CONNECTION_HPP

#include <sys/types.h>

#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include <common/mavlink.h>

namespace mav_ros_bridge_conn {

class Connection {
public:
    // Called for every valid MAVLink message (runs in the receive thread)
    using ReceiveCallback = std::function<void(const mavlink_message_t &)>;

    // Create and open a connection from a URL. On failure returns nullptr, reason in 'error'
    static std::unique_ptr<Connection> open_url(const std::string &url, std::string &error);

    virtual ~Connection();
    Connection(const Connection &)            = delete;
    Connection &operator=(const Connection &) = delete;

    // Start the receive thread; callback runs in this thread
    void start_receive(ReceiveCallback callback);

    // Stop the receive thread and close the connection
    void close();

    // Send an encoded MAVLink message (thread-safe)
    bool send(const mavlink_message_t &message);

    bool is_open() const { return fd >= 0; }
    const std::string &last_error() const { return error_message; }

    // Short description, e.g. "udp :14570 -> 192.168.144.25:14566"
    virtual std::string description() const = 0;

protected:
    Connection() = default;

    // Implemented by subclasses: read / write bytes on fd
    virtual ssize_t read_bytes(uint8_t *buf, size_t len)        = 0;
    virtual ssize_t write_bytes(const uint8_t *buf, size_t len) = 0;

    int fd = -1;
    std::string error_message;

private:
    void receive_loop();

    std::mutex send_mutex;
    std::thread rx_thread;
    std::atomic<bool> running{false};
    ReceiveCallback receive_callback;

    // Per-connection parse buffer (not the shared MAVLINK_COMM_x channels)
    mavlink_message_t rx_buffer{};
    mavlink_status_t rx_status{};
};

} // namespace mav_ros_bridge_conn

#endif // MAV_ROS_BRIDGE_CONN_CONNECTION_HPP
