#include "protocol.hpp"

#include <cmath>

namespace sensor_interface::detail {

std::string encode_vector(const std::optional<std::array<double, 3>>& vector) {
    if (!vector) return "null";
    return '[' + json_number((*vector)[0]) + ',' + json_number((*vector)[1])
        + ',' + json_number((*vector)[2]) + ']';
}

std::optional<std::string> decode_mip(const Bytes& packet) {
    if (packet[2] != 0x80) return std::nullopt;
    std::optional<std::array<double, 3>> acceleration;
    std::optional<std::array<double, 3>> gyro;
    const std::size_t end = packet.size() - 2;
    for (std::size_t offset = 4; offset + 2 <= end;) {
        const auto size = packet[offset];
        const auto type = packet[offset + 1];
        if (size < 2 || offset + size > end) break;
        if (size == 14 && (type == 4 || type == 5)) {
            std::array<double, 3> vector{};
            const auto factor = type == 4 ? gravity : 1.0;
            for (std::size_t i = 0; i < vector.size(); ++i) {
                vector[i] = factor * wire_float<float, std::uint32_t>(packet.data() + offset + 2 + 4 * i);
            }
            if (std::isfinite(vector[0]) && std::isfinite(vector[1]) && std::isfinite(vector[2])) {
                (type == 4 ? acceleration : gyro) = vector;
            }
        }
        offset += size;
    }

    if (!acceleration && !gyro) return std::nullopt;
    return "\"host_ns\":" + std::to_string(monotonic_ns())
        + ",\"acceleration_mps2\":" + encode_vector(acceleration)
        + ",\"angular_velocity_rad_s\":" + encode_vector(gyro);
}

}  // namespace sensor_interface::detail
