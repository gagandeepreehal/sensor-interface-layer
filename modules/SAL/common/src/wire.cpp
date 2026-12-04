#include "sensor_interface/capture.hpp"

#include <charconv>
#include <chrono>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace sensor_interface {

std::uint64_t monotonic_ns() {
    using namespace std::chrono;
    return duration_cast<nanoseconds>(steady_clock::now().time_since_epoch()).count();
}

std::string json_string(std::string_view value) {
    std::string result{"\""};
    constexpr char hex[] = "0123456789abcdef";
    for (const unsigned char byte : value) {
        if (byte == '"' || byte == '\\') {
            result += '\\';
            result += static_cast<char>(byte);
        } else if (byte < 0x20) {
            result += "\\u00";
            result += hex[byte >> 4];
            result += hex[byte & 0x0f];
        } else {
            result += static_cast<char>(byte);
        }
    }
    return result + '"';
}

std::string json_number(double value) {
    if (!std::isfinite(value)) throw std::invalid_argument("JSON numbers must be finite");
    char buffer[64];
    const auto result = std::to_chars(buffer, buffer + sizeof(buffer), value);
    if (result.ec != std::errc{}) throw std::runtime_error("cannot format JSON number");
    return {buffer, result.ptr};
}

Bytes pack(std::string_view fields, const Bytes& payload) {
    std::string header = "{\"version\":1";
    if (!fields.empty()) {
        header += ',';
        header += fields;
    }
    header += '}';
    if (header.size() > std::numeric_limits<std::uint32_t>::max()) {
        throw std::length_error("message header exceeds the v1 framing limit");
    }
    const auto size = static_cast<std::uint32_t>(header.size());
    Bytes message;
    message.reserve(4 + header.size() + payload.size());
    for (const int shift : {24, 16, 8, 0}) {
        message.push_back(static_cast<std::uint8_t>(size >> shift));
    }
    message.insert(message.end(), header.begin(), header.end());
    message.insert(message.end(), payload.begin(), payload.end());
    return message;
}

}  // namespace sensor_interface
