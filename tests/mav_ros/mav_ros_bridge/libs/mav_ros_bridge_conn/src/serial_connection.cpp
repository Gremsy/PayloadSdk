#include "mav_ros_bridge_conn/serial_connection.hpp"

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>

namespace mav_ros_bridge_conn {

namespace {
speed_t to_speed(int baud) {
    switch (baud) {
        case 9600:    return B9600;
        case 19200:   return B19200;
        case 38400:   return B38400;
        case 57600:   return B57600;
        case 115200:  return B115200;
        case 230400:  return B230400;
        case 460800:  return B460800;
        case 500000:  return B500000;
        case 921600:  return B921600;
        case 1000000: return B1000000;
        case 1500000: return B1500000;
        case 2000000: return B2000000;
        case 3000000: return B3000000;
        default:      return 0;
    }
}
} // namespace

SerialConnection::SerialConnection(const std::string &device, int baudrate) : device(device), baudrate(baudrate) {
    const speed_t speed = to_speed(baudrate);
    if (speed == 0) {
        error_message = "Unsupported baudrate: " + std::to_string(baudrate);
        return;
    }

    fd = ::open(device.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0) {
        error_message = "Cannot open " + device + ": " + std::strerror(errno);
        return;
    }

    termios tio{};
    if (::tcgetattr(fd, &tio) != 0) {
        error_message = "tcgetattr " + device + ": " + std::strerror(errno);
        close();
        return;
    }
    ::cfmakeraw(&tio); // raw bytes, no special character handling
    tio.c_cflag |= (CLOCAL | CREAD);
    tio.c_cflag &= ~(CSTOPB | PARENB | CRTSCTS); // 8N1, no flow control
    tio.c_cc[VMIN]  = 0;
    tio.c_cc[VTIME] = 0;
    ::cfsetispeed(&tio, speed);
    ::cfsetospeed(&tio, speed);
    if (::tcsetattr(fd, TCSANOW, &tio) != 0) {
        error_message = "tcsetattr " + device + ": " + std::strerror(errno);
        close();
        return;
    }
    ::tcflush(fd, TCIOFLUSH);
}

SerialConnection::~SerialConnection() {
    close();
}

std::string SerialConnection::description() const {
    return "serial " + device + " @ " + std::to_string(baudrate);
}

ssize_t SerialConnection::read_bytes(uint8_t *buf, size_t len) {
    return ::read(fd, buf, len);
}

ssize_t SerialConnection::write_bytes(const uint8_t *buf, size_t len) {
    // Write the whole packet (serial port may accept only part each time)
    size_t done = 0;
    while (done < len) {
        const ssize_t n = ::write(fd, buf + done, len - done);
        if (n > 0) {
            done += static_cast<size_t>(n);
        } else if (n < 0 && errno == EAGAIN) {
            ::tcdrain(fd);
        } else {
            return -1;
        }
    }
    return static_cast<ssize_t>(done);
}

} // namespace mav_ros_bridge_conn
