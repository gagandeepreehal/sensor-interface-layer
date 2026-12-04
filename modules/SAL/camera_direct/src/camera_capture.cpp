#include "sensor_interface/camera.hpp"

#include <atomic>
#include <exception>
#include <set>
#include <stdexcept>
#include <thread>

namespace sensor_interface {

std::map<std::string, std::uint64_t> capture_cameras(
    const std::vector<CameraDevice>& devices, std::uint64_t tolerance_ns,
    const RunPredicate& running, const CameraSource& source, const TopicSink& sink) {
    std::vector<std::string> names;
    std::set<std::string> paths;
    for (const auto& device : devices) {
        if (device.first == "groups" || device.second.empty() || !paths.insert(device.second).second) {
            throw std::invalid_argument("camera names must avoid 'groups' and device paths must be nonempty and unique");
        }
        names.push_back(device.first);
    }
    Synchronizer sync(std::move(names), tolerance_ns);
    std::atomic<bool> stopped{false};
    const RunPredicate active = [&] { return !stopped.load() && running(); };
    std::exception_ptr failure;
    std::mutex dispatch;
    std::vector<std::thread> threads;
    threads.reserve(devices.size());
    try {
        for (const auto& device : devices) {
            threads.emplace_back([&, device] {
                try {
                    source(device, active, [&](FrameStamp frame, const Bytes& data) {
                        if (frame.camera != device.first) {
                            throw std::invalid_argument("camera source emitted a different device name");
                        }
                        std::lock_guard<std::mutex> lock(dispatch);
                        if (!active()) return;
                        sink(frame.camera, encode_camera(frame), data);
                        if (auto group = sync.push(std::move(frame))) {
                            sink("groups", encode_group(*group), {});
                        }
                    });
                } catch (...) {
                    stopped.store(true);
                    std::lock_guard<std::mutex> lock(dispatch);
                    if (!failure) failure = std::current_exception();
                }
            });
        }
    } catch (...) {
        stopped.store(true);
        for (auto& thread : threads) thread.join();
        throw;
    }
    for (auto& thread : threads) thread.join();
    if (failure) std::rethrow_exception(failure);
    return sync.dropped();
}

}  // namespace sensor_interface
