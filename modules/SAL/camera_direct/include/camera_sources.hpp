#pragma once

#include "sensor_interface/camera.hpp"

namespace sensor_interface {

void capture_v4l2(const CameraDevice& device, const RunPredicate& running, const FrameSink& sink);
void capture_synthetic(const CameraDevice& device, const RunPredicate& running, const FrameSink& sink);

}  // namespace sensor_interface
