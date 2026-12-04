#include "protocol.hpp"

#include <cmath>

namespace sensor_interface::detail {

std::optional<std::string> decode_gsof(const Bytes& packet) {
    if (packet.size() < 9 || packet[5] > packet[6]) return std::nullopt;
    std::string fields = "\"host_ns\":" + std::to_string(monotonic_ns())
        + ",\"transaction\":" + std::to_string(packet[4])
        + ",\"page\":" + std::to_string(packet[5])
        + ",\"last_page\":" + std::to_string(packet[6]);
    std::string records;
    std::string position;
    std::string time;
    const std::size_t end = packet.size() - 2;
    for (std::size_t offset = 7; offset + 2 <= end;) {
        const auto type = packet[offset++];
        const std::size_t size = packet[offset++];
        if (offset + size > end) break;
        const auto* data = packet.data() + offset;
        if (!records.empty()) records += ',';
        records += std::to_string(type);
        if (type == 2 && size == 24) {
            const auto lat = wire_float<double, std::uint64_t>(data) * degrees_per_radian;
            const auto lon = wire_float<double, std::uint64_t>(data + 8) * degrees_per_radian;
            const auto altitude = wire_float<double, std::uint64_t>(data + 16);
            if (std::isfinite(lat) && std::isfinite(lon) && std::isfinite(altitude)) {
                position = ",\"latitude_deg\":" + json_number(lat)
                    + ",\"longitude_deg\":" + json_number(lon)
                    + ",\"ellipsoid_height_m\":" + json_number(altitude);
            }
        } else if (type == 1 && size >= 10) {
            time = ",\"gps_time_of_week_ms\":" + std::to_string(big_endian<std::uint32_t>(data))
                + ",\"gps_week\":" + std::to_string(big_endian<std::uint16_t>(data + 4))
                + ",\"satellites\":" + std::to_string(data[6])
                + ",\"position_flags\":[" + std::to_string(data[7]) + ','
                + std::to_string(data[8]) + ']';
        }
        offset += size;
    }
    return fields + ",\"records\":[" + records + ']' + position + time;
}

}  // namespace sensor_interface::detail
