#include "runtime.hpp"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <iostream>
#include <limits>
#include <locale>
#include <sstream>
#include <stdexcept>

namespace sensor_interface {
namespace {

struct Command {
    const char* name;
    const char* arguments;
    const char* topic;
    std::size_t positional;
};

constexpr Command commands[] = {
    {"cameras", "--device NAME PATH --device NAME PATH [--skew-ms MS]", "sensors/camera", 0},
    {"trimble", "HOST PORT", "sensors/gnss", 2},
    {"nmea-tcp", "HOST PORT", "sensors/gnss", 2},
    {"trimble-gsof", "HOST PORT", "sensors/gnss/gsof", 2},
    {"nmea-serial", "DEVICE --baudrate BAUD", "sensors/gnss/nmea", 1},
    {"microstrain", "DEVICE --baudrate BAUD", "sensors/imu/microstrain", 1},
    {"ouster", "SOURCE [--metadata JSON] [--lidar-port PORT] [--imu-port PORT]", "sensors/lidar", 1},
    {"ouster-imu", "SOURCE [--metadata JSON] [--lidar-port PORT] [--imu-port PORT]", "sensors/imu/ouster", 1},
    {"custom", "LIBRARY[:FUNCTION]", "", 1},
    {"synthetic-cameras", "[--skew-ms MS]", "sensors/camera", 0},
};

const Command& definition(const std::string& name) {
    for (const auto& command : commands) {
        if (name == command.name) return command;
    }
    throw std::invalid_argument("unknown command " + name);
}

int number(const std::string& text, const std::string& field, int limit) {
    int value{};
    const auto parse = std::from_chars(text.data(), text.data() + text.size(), value);
    if (parse.ec != std::errc{} || parse.ptr != text.data() + text.size()
        || value <= 0 || value > limit) {
        throw std::invalid_argument("invalid " + field + " " + text);
    }
    return value;
}

std::uint64_t parse_skew(const std::string& text) {
    long double millis{};
    std::istringstream stream(text);
    stream.imbue(std::locale::classic());
    if (!(stream >> std::noskipws >> millis) || !stream.eof() || millis < 0 || millis > 1.0e12L) {
        throw std::invalid_argument("invalid nonnegative camera skew " + text);
    }
    return static_cast<std::uint64_t>(std::round(millis * 1.0e6L));
}

}  // namespace

void print_help(const std::string& command) {
    std::cout << "Publish sensor streams to eCAL for the stock HDF5 recorder.\n\n";
    if (!command.empty()) {
        const auto& spec = definition(command);
        std::cout << "Usage: sensor-interface-layer " << spec.name << ' ' << spec.arguments
                  << (*spec.topic ? " [--topic TOPIC]" : " --topic TOPIC") << '\n';
        if (*spec.topic) std::cout << "Default topic: " << spec.topic << '\n';
        return;
    }
    std::cout << "Usage: sensor-interface-layer COMMAND [OPTIONS]\n\nCommands\n";
    for (const auto& spec : commands) {
        std::cout << "  " << spec.name << ' ' << spec.arguments << '\n';
    }
}

Settings parse_cli(int argc, char** argv) {
    Settings settings;
    if (argc == 1) throw std::invalid_argument("provide a subcommand (see --help)");
    settings.command = argv[1];
    const auto help = [](std::string_view argument) { return argument == "-h" || argument == "--help"; };
    if (help(settings.command)) {
        settings.command.clear();
        settings.help = true;
        return settings;
    }
    const auto& spec = definition(settings.command);
    settings.topic = spec.topic;
    const bool cameras = settings.command == "cameras";
    const bool synthetic = settings.command == "synthetic-cameras";
    if (synthetic) settings.skew_ns = 25'000'000;
    const bool serial = settings.command == "nmea-serial" || settings.command == "microstrain";
    const bool ouster = settings.command == "ouster" || settings.command == "ouster-imu";

    std::vector<std::string> positional;
    for (int i = 2; i < argc; ++i) {
        const std::string arg = argv[i];
        const auto value = [&]() -> std::string {
            if (++i == argc) throw std::invalid_argument(arg + " needs a value");
            return argv[i];
        };
        if (help(arg)) {
            settings.help = true;
            return settings;
        }
        if (arg == "--topic") {
            settings.topic = value();
        } else if (arg == "--device" && cameras) {
            const auto name = value();
            settings.devices.emplace_back(name, value());
        } else if (arg == "--skew-ms" && (cameras || synthetic)) {
            settings.skew_ns = parse_skew(value());
        } else if (arg == "--baudrate" && serial) {
            settings.baudrate = number(value(), "baudrate", std::numeric_limits<int>::max());
        } else if (arg == "--metadata" && ouster) {
            settings.ouster.metadata = value();
        } else if (arg == "--lidar-port" && ouster) {
            settings.ouster.lidar_port = number(value(), "LiDAR UDP port", 65535);
        } else if (arg == "--imu-port" && ouster) {
            settings.ouster.imu_port = number(value(), "IMU UDP port", 65535);
        } else if (!arg.empty() && arg[0] == '-') {
            throw std::invalid_argument("unrecognized option " + arg);
        } else {
            positional.push_back(arg);
        }
    }
    if (positional.size() != spec.positional) {
        throw std::invalid_argument("expected " + std::string(spec.arguments));
    }
    if (settings.topic.empty()) throw std::invalid_argument("--topic requires a nonempty topic");
    if (cameras && settings.devices.size() < 2) {
        throw std::invalid_argument("cameras requires at least two --device NAME PATH options");
    }
    if (serial && settings.baudrate == 0) throw std::invalid_argument("--baudrate is required");
    if (synthetic) {
        settings.devices = {{"front", "left"}, {"rear", "right"}};
    }
    if (!positional.empty()) {
        settings.source = positional[0];
        if (settings.source.empty()) throw std::invalid_argument("source must be nonempty");
    }
    if (positional.size() == 2) settings.port = number(positional[1], "TCP port", 65535);
    return settings;
}

}  // namespace sensor_interface
