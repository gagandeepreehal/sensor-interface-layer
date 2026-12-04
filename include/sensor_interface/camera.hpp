#pragma once

#include "sensor_interface/capture.hpp"

#include <utility>

namespace sensor_interface {

using CameraDevice = std::pair<std::string, std::string>;
using FrameSink = std::function<void(FrameStamp, const Bytes&)>;
using CameraSource = std::function<void(const CameraDevice&, const RunPredicate&, const FrameSink&)>;
using TopicSink = std::function<void(const std::string&, const std::string&, const Bytes&)>;

// One worker invokes source per device. Source and running can be called
// concurrently. Frame callbacks are valid for the duration of source. The
// topic sink is serialized and receives the camera name or "groups".
std::map<std::string, std::uint64_t> capture_cameras(
    const std::vector<CameraDevice>& devices, std::uint64_t tolerance_ns,
    const RunPredicate& running, const CameraSource& source, const TopicSink& sink);

}  // namespace sensor_interface
