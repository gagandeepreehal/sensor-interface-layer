#include "runtime.hpp"

#include <iostream>
#include <stdexcept>

#if defined(SENSOR_INTERFACE_WITH_ECAL)
#include <ecal/ecal.h>

#include <atomic>
#include <csignal>
#include <memory>

#if defined(SENSOR_INTERFACE_WITH_OPENCV)
#include "camera_sources.hpp"
#endif
#endif

namespace sensor_interface {
namespace {

#if defined(SENSOR_INTERFACE_WITH_ECAL)
std::atomic<bool> stop_requested{false};
static_assert(std::atomic<bool>::is_always_lock_free);

void request_stop(int) {
    stop_requested.store(true);
}

class EcalSession {
public:
    EcalSession() {
        eCAL::Initialize("sensor-acquisition");
        std::signal(SIGINT, request_stop);
        std::signal(SIGTERM, request_stop);
    }
    ~EcalSession() { eCAL::Finalize(); }
    EcalSession(const EcalSession&) = delete;
    EcalSession& operator=(const EcalSession&) = delete;
};

void send(eCAL::CPublisher& publisher, const std::string& fields, const Bytes& payload) {
    const auto encoded = pack(fields, payload);
    publisher.Send(encoded.data(), encoded.size());
}

void run(const Settings& settings) {
    const auto& command = settings.command;
    const EcalSession session;
    const RunPredicate running = [] { return !stop_requested.load() && eCAL::Ok(); };

    if (command == "cameras" || command == "synthetic-cameras") {
#if defined(SENSOR_INTERFACE_WITH_OPENCV)
#if !defined(__linux__)
        if (command == "cameras") throw std::runtime_error("V4L2 capture requires Linux");
#endif
        std::map<std::string, std::unique_ptr<eCAL::CPublisher>> publishers;
        publishers.emplace("groups", std::make_unique<eCAL::CPublisher>(settings.topic + "/groups"));
        for (const auto& device : settings.devices) {
            if (device.first.empty() || publishers.count(device.first)) {
                throw std::invalid_argument("camera names must be nonempty, unique and avoid 'groups'");
            }
            publishers.emplace(device.first,
                               std::make_unique<eCAL::CPublisher>(settings.topic + '/' + device.first));
        }
        const auto counts = capture_cameras(settings.devices, settings.skew_ns, running,
            command == "cameras" ? capture_v4l2 : capture_synthetic,
            [&](const std::string& stream, const std::string& fields, const Bytes& payload) {
                send(*publishers.at(stream), fields, payload);
            });
        std::cout << "Unpaired frames evicted";
        for (const auto& [camera, count] : counts) std::cout << ' ' << camera << '=' << count;
        std::cout << '\n';
        return;
#else
        throw std::runtime_error("camera capture requires a build with -DSENSOR_INTERFACE_WITH_OPENCV=ON");
#endif
    }

    eCAL::CPublisher publisher(settings.topic);
    const MessageSink sink = [&](const std::string& fields, const Bytes& payload) {
        send(publisher, fields, payload);
    };
    if (command == "trimble" || command == "nmea-tcp" || command == "trimble-gsof") {
        read_tcp(settings.source, settings.port,
                 command == "trimble-gsof" ? Protocol::gsof : Protocol::nmea, running, sink);
    } else if (command == "nmea-serial" || command == "microstrain") {
        read_serial(settings.source, settings.baudrate,
                    command == "microstrain" ? Protocol::mip : Protocol::nmea, running, sink);
    } else if (command == "custom") {
        read_custom(settings.source, running, sink);
    } else {
#if defined(SENSOR_INTERFACE_WITH_OUSTER)
        if (command == "ouster") publish_ouster_range(settings.source, settings.ouster, running, sink);
        else read_ouster_imu(settings.source, settings.ouster, running, sink);
#else
        throw std::runtime_error("Ouster capture requires a build with -DSENSOR_INTERFACE_WITH_OUSTER=ON");
#endif
    }
}
#else
void run(const Settings&) {
    throw std::runtime_error("publishing requires a build with -DSENSOR_INTERFACE_WITH_ECAL=ON");
}
#endif

}  // namespace
}  // namespace sensor_interface

int main(int argc, char** argv) {
    try {
        const auto settings = sensor_interface::parse_cli(argc, argv);
        if (settings.help) sensor_interface::print_help(settings.command);
        else sensor_interface::run(settings);
        return 0;
    } catch (const std::invalid_argument& error) {
        std::cerr << error.what() << '\n';
        return 2;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
