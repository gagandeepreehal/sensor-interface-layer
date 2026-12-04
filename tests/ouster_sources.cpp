#include "sensor_interface/ouster.hpp"

#include <algorithm>
#include <filesystem>
#include <iostream>
#include <stdexcept>

using namespace sensor_interface;

void check(bool ok, const char* message) {
    if (!ok) throw std::runtime_error(message);
}

int main(int argc, char** argv) {
    try {
        check(argc == 2, "expected path to the Ouster SDK v0.15.0 tests directory");
        const std::filesystem::path fixtures = argv[1];
        const auto osf = fixtures / "osfs/OS-0-128_v3.0.1_1024x10_20241017_141645.osf";
        const auto pcap = fixtures / "pcaps/OS-2-32-U0_v2.0.0_1024x10.pcap";
        const auto imu = fixtures / "pcaps/OS-1-128_767798045_1024x10_20230712_120049.pcap";
        const RunPredicate running = [] { return true; };
        for (const auto& source : {osf, pcap}) {
            int scans = 0;
            publish_ouster_range(source.string(), {}, running,
                [&](const std::string& fields, const Bytes& payload) {
                    const auto rows = source == osf ? 128 : 32;
                    check(fields.find("\"encoding\":\"range_mm_uint32_le\"") != std::string::npos
                          && fields.find("\"sensor_column_ns\":[") != std::string::npos
                          && fields.find("\"shape\":[" + std::to_string(rows) + ",1024]")
                              != std::string::npos
                          && payload.size() == static_cast<std::size_t>(rows * 1024 * 4)
                          && std::any_of(payload.begin(), payload.end(), [](auto byte) { return byte != 0; }),
                          "range payload does not match v1 shape, size, and encoding");
                    ++scans;
                });
            check(scans > 0, "fixture did not produce any scans");
            std::cout << source.filename() << " yielded " << scans << " scan(s)\n";
        }
        int packets = 0;
        read_ouster_imu(imu.string(), {}, running, [&](const std::string& fields, const Bytes& data) {
            check(fields.find("\"acceleration_mps2\":[") != std::string::npos
                  && fields.find("\"angular_velocity_rad_s\":[") != std::string::npos
                  && fields.find("\"sensor_index\":0") != std::string::npos
                  && fields.find("\"host_packet_ns\":") != std::string::npos
                  && data.empty(), "incorrect Ouster IMU message");
            ++packets;
        });
        check(packets > 0, "fixture did not produce any IMU packets");
        std::cout << imu.filename() << " yielded " << packets << " IMU packet(s)\n";
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
