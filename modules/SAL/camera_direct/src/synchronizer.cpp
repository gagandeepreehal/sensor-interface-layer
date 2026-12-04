#include "sensor_interface/capture.hpp"

#include <algorithm>
#include <stdexcept>

namespace sensor_interface {
namespace {

std::string frame_fields(const FrameStamp& frame) {
    return "\"camera\":" + json_string(frame.camera)
        + ",\"sequence\":" + std::to_string(frame.sequence)
        + ",\"host_ns\":" + std::to_string(frame.host_ns);
}

}  // namespace

Synchronizer::Synchronizer(std::vector<std::string> cameras, std::uint64_t tolerance_ns,
                           std::size_t queue_size)
    : order_(std::move(cameras)), tolerance_ns_(tolerance_ns), queue_size_(queue_size) {
    if (order_.size() < 2 || queue_size_ == 0) {
        throw std::invalid_argument("pairing needs at least two cameras and a nonempty queue");
    }
    for (const auto& name : order_) {
        if (name.empty() || !queues_.try_emplace(name).second) {
            throw std::invalid_argument("camera names must be nonempty and unique");
        }
    }
}

std::optional<std::vector<FrameStamp>> Synchronizer::push(FrameStamp frame) {
    std::lock_guard<std::mutex> lock(mutex_);
    auto& queue = queues_.at(frame.camera);
    if (queue.last_ns && frame.host_ns < *queue.last_ns) {
        throw std::invalid_argument("camera timestamps must arrive in order");
    }
    queue.last_ns = frame.host_ns;
    if (queue.frames.size() == queue_size_) {
        queue.frames.pop_front();
        ++queue.dropped;
    }
    queue.frames.push_back(std::move(frame));

    while (true) {
        CameraQueue* earliest = nullptr;
        std::uint64_t newest_ns = 0;
        for (const auto& name : order_) {
            auto& candidate = queues_.at(name);
            if (candidate.frames.empty()) return std::nullopt;
            const auto time = candidate.frames.front().host_ns;
            if (!earliest || time < earliest->frames.front().host_ns) earliest = &candidate;
            newest_ns = std::max(newest_ns, time);
        }
        if (newest_ns - earliest->frames.front().host_ns <= tolerance_ns_) break;
        earliest->frames.pop_front();
        ++earliest->dropped;
    }

    std::vector<FrameStamp> group;
    group.reserve(order_.size());
    for (const auto& name : order_) {
        auto& frames = queues_.at(name).frames;
        group.push_back(std::move(frames.front()));
        frames.pop_front();
    }
    return group;
}

std::map<std::string, std::uint64_t> Synchronizer::dropped() const {
    std::lock_guard<std::mutex> lock(mutex_);
    std::map<std::string, std::uint64_t> counts;
    for (const auto& camera : queues_) counts.emplace(camera.first, camera.second.dropped);
    return counts;
}

std::string encode_camera(const FrameStamp& frame) {
    return frame_fields(frame) + ",\"encoding\":\"jpeg\"";
}

std::string encode_group(const std::vector<FrameStamp>& group) {
    if (group.empty()) throw std::invalid_argument("cannot encode an empty camera group");
    auto minimum = group.front().host_ns;
    auto maximum = minimum;
    std::string text = "\"frames\":[";
    for (std::size_t i = 0; i < group.size(); ++i) {
        const auto& frame = group[i];
        if (i) text += ',';
        text += '{' + frame_fields(frame) + '}';
        minimum = std::min(minimum, frame.host_ns);
        maximum = std::max(maximum, frame.host_ns);
    }
    return text + "],\"skew_ns\":" + std::to_string(maximum - minimum);
}

}  // namespace sensor_interface
