#pragma once

#include "sensor_interface/capture.hpp"

#include <array>
#include <cstring>
#include <limits>

namespace sensor_interface::detail {

constexpr double gravity = 9.80665;
constexpr double degrees_per_radian = 57.29577951308232;

template <typename Unsigned>
Unsigned big_endian(const std::uint8_t* data) {
    Unsigned number = 0;
    for (std::size_t i = 0; i < sizeof(number); ++i) {
        number = static_cast<Unsigned>((number << 8) | data[i]);
    }
    return number;
}

template <typename Floating, typename Unsigned>
Floating wire_float(const std::uint8_t* data) {
    static_assert(sizeof(Floating) == sizeof(Unsigned) && std::numeric_limits<Floating>::is_iec559);
    const auto bits = big_endian<Unsigned>(data);
    Floating value{};
    std::memcpy(&value, &bits, sizeof(value));
    return value;
}

std::string encode_vector(const std::optional<std::array<double, 3>>& vector);
std::optional<std::string> decode_mip(const Bytes& packet);
std::optional<std::string> decode_gsof(const Bytes& packet);

}  // namespace sensor_interface::detail
