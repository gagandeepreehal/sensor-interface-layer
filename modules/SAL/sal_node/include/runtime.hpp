#pragma once

#include "sensor_interface/camera.hpp"
#include "sensor_interface/ouster.hpp"

namespace sensor_interface {

struct Settings {
    std::string command;
    std::string topic;
    std::vector<CameraDevice> devices;
    std::uint64_t skew_ns = 15'000'000;
    std::string source;
    std::uint16_t port = 0;
    int baudrate = 0;
    OusterOptions ouster;
    bool help = false;
};

Settings parse_cli(int argc, char** argv);
void print_help(const std::string& command);
void read_custom(const std::string& source, const RunPredicate& running, const MessageSink& sink);

}  // namespace sensor_interface
