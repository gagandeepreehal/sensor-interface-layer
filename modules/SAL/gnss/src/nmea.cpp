#include "sensor_interface/capture.hpp"

#include <charconv>
#include <cmath>
#include <locale>
#include <sstream>
#include <stdexcept>

namespace sensor_interface {
namespace {

int integer(std::string_view field, int base = 10) {
    int number{};
    const auto result = std::from_chars(field.data(), field.data() + field.size(), number, base);
    if (result.ec != std::errc{} || result.ptr != field.data() + field.size()) {
        throw std::invalid_argument("invalid NMEA integer");
    }
    return number;
}

double decimal(std::string_view field) {
    std::istringstream stream{std::string(field)};
    stream.imbue(std::locale::classic());
    double value{};
    if (!(stream >> std::noskipws >> value) || !stream.eof() || !std::isfinite(value)) {
        throw std::invalid_argument("invalid NMEA decimal");
    }
    return value;
}

double degrees(std::string_view field, std::string_view hemisphere, bool latitude) {
    const auto positive = latitude ? "N" : "E";
    const auto negative = latitude ? "S" : "W";
    if (hemisphere != positive && hemisphere != negative) {
        throw std::invalid_argument("invalid NMEA hemisphere");
    }
    const double value = decimal(field);
    const double whole = std::floor(value / 100);
    const double minutes = value - whole * 100;
    const double result = whole + minutes / 60;
    if (result < 0 || result > (latitude ? 90 : 180) || minutes >= 60) {
        throw std::invalid_argument("invalid NMEA coordinate");
    }
    return hemisphere == negative ? -result : result;
}

std::string nullable(std::optional<double> value) {
    return value ? json_number(*value) : "null";
}

}  // namespace

std::optional<GnssFix> parse_gga(std::string_view line, std::uint64_t host_ns) {
    constexpr std::string_view whitespace = " \t\r\n\v\f";
    const auto first = line.find_first_not_of(whitespace);
    if (first == std::string_view::npos) return std::nullopt;
    line = line.substr(first, line.find_last_not_of(whitespace) - first + 1);
    if (line.size() < 6 || line.front() != '$' || line.substr(3, 3) != "GGA") {
        return std::nullopt;
    }

    const auto end = line.find('*');
    if (end == std::string_view::npos || line.size() - end != 3) {
        throw std::invalid_argument("invalid NMEA checksum");
    }
    std::string_view sentence = line.substr(0, end);
    unsigned int checksum = 0;
    for (const unsigned char character : sentence.substr(1)) {
        if (character > 127) throw std::invalid_argument("NMEA must contain ASCII");
        checksum ^= character;
    }
    if (integer(line.substr(end + 1), 16) != static_cast<int>(checksum)) {
        throw std::invalid_argument("invalid NMEA checksum");
    }

    std::vector<std::string_view> fields;
    while (true) {
        const auto comma = sentence.find(',');
        fields.push_back(sentence.substr(0, comma));
        if (comma == std::string_view::npos) break;
        sentence.remove_prefix(comma + 1);
    }
    if (fields.size() < 11) throw std::invalid_argument("truncated GGA");

    GnssFix fix{host_ns, std::string(fields[1]), integer(fields[6]), {}, {}, {},
                fields[7].empty() ? 0 : integer(fields[7]), {}};
    if (fix.quality) {
        fix.latitude_deg = degrees(fields[2], fields[3], true);
        fix.longitude_deg = degrees(fields[4], fields[5], false);
        if (!fields[9].empty()) {
            if (fields[10] != "M") throw std::invalid_argument("invalid GGA altitude units");
            fix.altitude_msl_m = decimal(fields[9]);
        }
    }
    if (!fields[8].empty()) {
        fix.hdop = decimal(fields[8]);
        if (*fix.hdop < 0) throw std::invalid_argument("invalid GGA HDOP");
    }
    return fix;
}

std::string encode_fix(const GnssFix& fix) {
    return "\"host_ns\":" + std::to_string(fix.host_ns)
        + ",\"utc_time_of_day\":" + json_string(fix.utc_time_of_day)
        + ",\"quality\":" + std::to_string(fix.quality)
        + ",\"latitude_deg\":" + nullable(fix.latitude_deg)
        + ",\"longitude_deg\":" + nullable(fix.longitude_deg)
        + ",\"altitude_msl_m\":" + nullable(fix.altitude_msl_m)
        + ",\"satellites\":" + std::to_string(fix.satellites)
        + ",\"hdop\":" + nullable(fix.hdop);
}

}  // namespace sensor_interface
