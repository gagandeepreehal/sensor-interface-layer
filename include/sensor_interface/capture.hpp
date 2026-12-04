#pragma once

#include <cstdint>
#include <deque>
#include <functional>
#include <map>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace sensor_interface {

using Bytes = std::vector<std::uint8_t>;
// Fields contains comma-separated JSON object members. pack adds the v1 header
// and prepends its length. Callback data is borrowed for the duration of the call.
using MessageSink = std::function<void(const std::string& fields, const Bytes& payload)>;
using RunPredicate = std::function<bool()>;

std::uint64_t monotonic_ns();
std::string json_string(std::string_view value);
std::string json_number(double value);
Bytes pack(std::string_view fields, const Bytes& payload = {});

struct FrameStamp {
    std::string camera;
    std::uint64_t sequence;
    std::uint64_t host_ns;
};

class Synchronizer {
public:
    Synchronizer(std::vector<std::string> cameras, std::uint64_t tolerance_ns,
                 std::size_t queue_size = 8);
    std::optional<std::vector<FrameStamp>> push(FrameStamp frame);
    std::map<std::string, std::uint64_t> dropped() const;

private:
    struct CameraQueue {
        std::deque<FrameStamp> frames;
        std::optional<std::uint64_t> last_ns;
        std::uint64_t dropped = 0;
    };
    std::vector<std::string> order_;
    std::map<std::string, CameraQueue> queues_;
    const std::uint64_t tolerance_ns_;
    const std::size_t queue_size_;
    mutable std::mutex mutex_;
};

std::string encode_camera(const FrameStamp& frame);
std::string encode_group(const std::vector<FrameStamp>& group);

struct GnssFix {
    std::uint64_t host_ns;
    std::string utc_time_of_day;
    int quality;
    std::optional<double> latitude_deg;
    std::optional<double> longitude_deg;
    std::optional<double> altitude_msl_m;
    int satellites;
    std::optional<double> hdop;
};

std::optional<GnssFix> parse_gga(std::string_view line, std::uint64_t host_ns);
std::string encode_fix(const GnssFix& fix);

enum class Protocol { nmea, gsof, mip };

class ProtocolDecoder {
public:
    explicit ProtocolDecoder(Protocol protocol) : protocol_(protocol) {}
    void push(const std::uint8_t* data, std::size_t size, const MessageSink& sink,
              bool ignore_invalid_nmea = false);
    void finish(const MessageSink& sink);

private:
    void line(const MessageSink& sink, bool ignore_invalid_nmea);

    Protocol protocol_;
    Bytes pending_;
    bool discarding_line_ = false;
};

void read_tcp(const std::string& host, std::uint16_t port, Protocol protocol,
              const RunPredicate& running, const MessageSink& sink);
void read_serial(const std::string& path, int baudrate, Protocol protocol,
                 const RunPredicate& running, const MessageSink& sink);

}  // namespace sensor_interface
