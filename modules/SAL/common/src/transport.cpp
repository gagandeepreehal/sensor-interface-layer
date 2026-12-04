#include "sensor_interface/capture.hpp"

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <fcntl.h>
#include <memory>
#include <netdb.h>
#include <poll.h>
#include <stdexcept>
#include <system_error>
#include <sys/socket.h>
#include <termios.h>
#include <unistd.h>

namespace sensor_interface {
namespace {

class Descriptor {
public:
    explicit Descriptor(int fd) : fd_(fd) {}
    ~Descriptor() { if (fd_ >= 0) close(fd_); }
    Descriptor(const Descriptor&) = delete;
    Descriptor& operator=(const Descriptor&) = delete;
    int get() const { return fd_; }
private:
    int fd_;
};

std::system_error io_error(const std::string& context, int number = errno) {
    return std::system_error(number, std::generic_category(), context);
}

using Clock = std::chrono::steady_clock;
using Milliseconds = std::chrono::milliseconds;
constexpr auto tcp_timeout = Milliseconds(5000);

bool ready(int fd, short events, const RunPredicate& running,
           std::optional<Clock::time_point> deadline) {
    while (running()) {
        int interval = 250;
        if (deadline) {
            const auto remaining = std::chrono::ceil<Milliseconds>(*deadline - Clock::now());
            if (remaining.count() <= 0) throw io_error("TCP timed out", ETIMEDOUT);
            interval = static_cast<int>(std::min<std::int64_t>(interval, remaining.count()));
        }
        pollfd request{fd, events, 0};
        const int status = poll(&request, 1, interval);
        if (status > 0) return running();
        if (status < 0 && errno != EINTR) throw io_error("poll");
    }
    return false;
}

void read_stream(int fd, bool serial, Protocol protocol,
                 const RunPredicate& running, const MessageSink& sink) {
    ProtocolDecoder decoder(protocol);
    std::array<std::uint8_t, 4096> bytes{};
    while (running()) {
        const auto active = serial ? ready(fd, POLLIN, running, std::nullopt)
            : ready(fd, POLLIN, running, Clock::now() + tcp_timeout);
        if (!active) break;
        const auto size = read(fd, bytes.data(), bytes.size());
        if (size > 0) {
            decoder.push(bytes.data(), static_cast<std::size_t>(size), sink, serial);
        } else if (size == 0) {
            if (!serial) decoder.finish(sink);
            break;
        } else if (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
            throw io_error("read sensor stream");
        }
    }
}

speed_t serial_speed(int baudrate) {
    switch (baudrate) {
        case 1200: return B1200;
        case 2400: return B2400;
        case 4800: return B4800;
        case 9600: return B9600;
        case 19200: return B19200;
        case 38400: return B38400;
        case 57600: return B57600;
        case 115200: return B115200;
#ifdef B230400
        case 230400: return B230400;
#endif
#ifdef B460800
        case 460800: return B460800;
#endif
#ifdef B500000
        case 500000: return B500000;
#endif
#ifdef B576000
        case 576000: return B576000;
#endif
#ifdef B921600
        case 921600: return B921600;
#endif
#ifdef B1000000
        case 1000000: return B1000000;
#endif
        default: throw std::invalid_argument("baudrate is unavailable on this platform");
    }
}

}  // namespace

void read_tcp(const std::string& host, std::uint16_t port, Protocol protocol,
              const RunPredicate& running, const MessageSink& sink) {
    addrinfo hints{};
    hints.ai_family = AF_UNSPEC;
    hints.ai_socktype = SOCK_STREAM;
    addrinfo* result = nullptr;
    const int status = getaddrinfo(host.c_str(), std::to_string(port).c_str(), &hints, &result);
    if (status) throw std::runtime_error(std::string("resolve ") + host + ": " + gai_strerror(status));
    const std::unique_ptr<addrinfo, decltype(&freeaddrinfo)> addresses(result, freeaddrinfo);

    int last_error = ECONNREFUSED;
    for (const addrinfo* address = addresses.get(); address && running(); address = address->ai_next) {
        Descriptor fd(socket(address->ai_family, address->ai_socktype, address->ai_protocol));
        if (fd.get() < 0 || fcntl(fd.get(), F_SETFD, FD_CLOEXEC) < 0
            || fcntl(fd.get(), F_SETFL, O_NONBLOCK) < 0) {
            last_error = errno;
            continue;
        }
        if (connect(fd.get(), address->ai_addr, address->ai_addrlen) < 0) {
            last_error = errno;
            if (last_error != EINPROGRESS) continue;
            try {
                if (!ready(fd.get(), POLLOUT, running, Clock::now() + tcp_timeout)) return;
            } catch (const std::system_error& error) {
                last_error = error.code().value();
                continue;
            }
            socklen_t length = sizeof(last_error);
            if (getsockopt(fd.get(), SOL_SOCKET, SO_ERROR, &last_error, &length) < 0) {
                last_error = errno;
            }
            if (last_error) continue;
        }

        read_stream(fd.get(), false, protocol, running, sink);
        return;
    }
    if (running()) throw io_error("connect to " + host, last_error);
}

void read_serial(const std::string& path, int baudrate, Protocol protocol,
                 const RunPredicate& running, const MessageSink& sink) {
    const auto speed = serial_speed(baudrate);
    Descriptor fd(open(path.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC));
    if (fd.get() < 0) throw io_error("open " + path);
    termios configuration{};
    if (tcgetattr(fd.get(), &configuration) < 0) throw io_error("read settings for " + path);
    cfmakeraw(&configuration);
    configuration.c_cflag &= ~(CSIZE | PARENB | CSTOPB | CRTSCTS);
    configuration.c_cflag |= CS8 | CLOCAL | CREAD;
    configuration.c_cc[VMIN] = 1;
    configuration.c_cc[VTIME] = 0;
    if (cfsetispeed(&configuration, speed) < 0 || cfsetospeed(&configuration, speed) < 0
        || tcsetattr(fd.get(), TCSANOW, &configuration) < 0) {
        throw io_error("configure " + path);
    }
    read_stream(fd.get(), true, protocol, running, sink);
}

}  // namespace sensor_interface
