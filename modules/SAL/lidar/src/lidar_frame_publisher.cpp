#include "ouster_source.hpp"

#include <ouster/lidar_scan.h>
#include <ouster/osf/osf_scan_source.h>
#include <ouster/pcap_scan_source.h>
#include <ouster/sensor_scan_source.h>

#include <memory>

namespace sensor_interface {

void read_ouster_scans(const std::string& source, const OusterOptions& options,
                       const RunPredicate& running, const OusterScanSink& sink) {
    const auto extension = detail::source_extension(source);
    const bool pcap = extension == ".pcap";
    const bool osf = extension == ".osf";
    detail::validate_ouster_options(options, pcap, osf);
    std::unique_ptr<ouster::core::ScanSource> reader;
    if (osf) {
        reader = std::make_unique<ouster::osf::OsfScanSource>(source);
    } else if (pcap) {
        reader = std::make_unique<ouster::pcap::PcapScanSource>(source, [&](auto& config) {
            if (!options.metadata.empty()) config.meta = std::vector<std::string>{options.metadata};
        });
    } else {
        reader = std::make_unique<ouster::sensor::SensorScanSource>(source, [&](auto& config) {
            detail::configure_ouster_ports(config, options);
        });
    }
    for (const auto& scans : *reader) {
        if (!running()) break;
        for (const auto& scan : scans) {
            if (scan && running()) sink(monotonic_ns(), *scan);
        }
    }
}

void publish_ouster_range(const std::string& source, const OusterOptions& options,
                          const RunPredicate& running, const MessageSink& sink) {
    read_ouster_scans(source, options, running, [&](std::uint64_t time, const ouster::LidarScan& scan) {
        const auto timestamps = scan.timestamp();
        const auto range = scan.field<std::uint32_t>(ouster::sensor::ChanField::RANGE);
        std::string columns;
        for (Eigen::Index i = 0; i < timestamps.size(); ++i) {
            if (i) columns += ',';
            columns += std::to_string(timestamps(i));
        }
        Bytes payload;
        payload.reserve(static_cast<std::size_t>(range.size()) * sizeof(std::uint32_t));
        for (Eigen::Index row = 0; row < range.rows(); ++row) {
            for (Eigen::Index col = 0; col < range.cols(); ++col) {
                for (const unsigned shift : {0, 8, 16, 24}) {
                    payload.push_back(static_cast<std::uint8_t>(range(row, col) >> shift));
                }
            }
        }
        sink("\"host_ns\":" + std::to_string(time)
            + ",\"sensor_column_ns\":[" + columns + "],\"shape\":["
            + std::to_string(range.rows()) + ',' + std::to_string(range.cols())
            + "],\"encoding\":\"range_mm_uint32_le\"", payload);
    });
}

}  // namespace sensor_interface
