#include "ouster_source.hpp"
#include "protocol.hpp"

#include <ouster/packet.h>
#include <ouster/pcap_packet_source.h>
#include <ouster/sensor_packet_source.h>

#include <cmath>
#include <memory>

namespace sensor_interface {

void read_ouster_imu(const std::string& source, const OusterOptions& options,
                     const RunPredicate& running, const MessageSink& sink) {
    const auto extension = detail::source_extension(source);
    if (extension == ".osf") throw std::invalid_argument("Ouster IMU requires live UDP or PCAP");
    const bool pcap = extension == ".pcap";
    detail::validate_ouster_options(options, pcap);
    std::unique_ptr<ouster::core::PacketSource> reader;
    if (pcap) {
        reader = std::make_unique<ouster::pcap::PcapPacketSource>(source, [&](auto& config) {
            if (!options.metadata.empty()) config.meta = std::vector<std::string>{options.metadata};
        });
    } else {
        reader = std::make_unique<ouster::sensor::SensorPacketSource>(source, [&](auto& config) {
            detail::configure_ouster_ports(config, options);
        });
    }
    const auto finite = [](double number) { return std::isfinite(number); };
    for (const auto& value : *reader) {
        if (!running()) break;
        const auto& [index, packet] = value;
        if (!packet || packet->type() != ouster::sensor::PacketType::Imu) continue;
        const auto& imu = packet->as<ouster::sensor::ImuPacket>();
        const std::array<double, 3> accel{imu.la_x() * detail::gravity,
                                         imu.la_y() * detail::gravity,
                                         imu.la_z() * detail::gravity};
        const std::array<double, 3> gyro{imu.av_x() / detail::degrees_per_radian,
                                        imu.av_y() / detail::degrees_per_radian,
                                        imu.av_z() / detail::degrees_per_radian};
        if (!std::all_of(accel.begin(), accel.end(), finite)
            || !std::all_of(gyro.begin(), gyro.end(), finite)) continue;
        sink("\"host_ns\":" + std::to_string(monotonic_ns())
            + ",\"acceleration_mps2\":" + detail::encode_vector(accel)
            + ",\"angular_velocity_rad_s\":" + detail::encode_vector(gyro)
            + ",\"sensor_index\":" + std::to_string(index)
            + ",\"host_packet_ns\":" + std::to_string(packet->host_timestamp), {});
    }
}

}  // namespace sensor_interface
