#pragma once

#include "sensor_interface/capture.hpp"

namespace ouster {
class LidarScan;
}

namespace sensor_interface {

struct OusterOptions {
    std::string metadata;
    std::optional<std::uint16_t> lidar_port;
    std::optional<std::uint16_t> imu_port;
};

using OusterScanSink = std::function<void(std::uint64_t, const ouster::LidarScan&)>;

void read_ouster_scans(const std::string& source, const OusterOptions& options,
                       const RunPredicate& running, const OusterScanSink& sink);
void publish_ouster_range(const std::string& source, const OusterOptions& options,
                          const RunPredicate& running, const MessageSink& sink);
void read_ouster_imu(const std::string& source, const OusterOptions& options,
                     const RunPredicate& running, const MessageSink& sink);

}  // namespace sensor_interface
