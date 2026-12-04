#pragma once

#include "sensor_interface/ouster.hpp"

#include <algorithm>
#include <cctype>
#include <filesystem>
#include <stdexcept>

namespace sensor_interface::detail {

inline std::string source_extension(const std::string& source) {
    auto extension = std::filesystem::path(source).extension().string();
    std::transform(extension.begin(), extension.end(), extension.begin(),
                   [](unsigned char letter) { return std::tolower(letter); });
    return extension;
}

inline void validate_ouster_options(const OusterOptions& options, bool pcap, bool osf = false) {
    if (!pcap && !options.metadata.empty()) {
        throw std::invalid_argument("--metadata is for PCAP sources");
    }
    if ((pcap || osf) && (options.lidar_port || options.imu_port)) {
        throw std::invalid_argument("UDP port options apply to live sources");
    }
}

template <typename Options>
void configure_ouster_ports(Options& target, const OusterOptions& options) {
    if (options.lidar_port) target.lidar_port = *options.lidar_port;
    if (options.imu_port) target.imu_port = *options.imu_port;
}

}  // namespace sensor_interface::detail
