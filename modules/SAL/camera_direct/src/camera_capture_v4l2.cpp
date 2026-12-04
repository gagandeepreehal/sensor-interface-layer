#include "camera_sources.hpp"

#include <opencv2/imgcodecs.hpp>
#include <opencv2/videoio.hpp>

#include <chrono>
#include <stdexcept>
#include <thread>

namespace sensor_interface {
namespace {

Bytes jpeg(const cv::Mat& image) {
    Bytes encoded;
    if (!cv::imencode(".jpg", image, encoded)) throw std::runtime_error("JPEG encoding failed");
    return encoded;
}

}  // namespace

void capture_v4l2(const CameraDevice& device, const RunPredicate& running, const FrameSink& sink) {
    cv::VideoCapture capture(device.second, cv::CAP_V4L2);
    if (!capture.isOpened()) throw std::runtime_error("cannot open " + device.second);
    cv::Mat image;
    for (std::uint64_t sequence = 0; running(); ++sequence) {
        if (!capture.read(image)) throw std::runtime_error("capture failed for " + device.second);
        const auto timestamp = monotonic_ns();
        sink({device.first, sequence, timestamp}, jpeg(image));
    }
}

void capture_synthetic(const CameraDevice& device, const RunPredicate& running, const FrameSink& sink) {
    const auto color = cv::Scalar::all(device.first == "front" ? 50 : 200);
    const auto encoded = jpeg(cv::Mat(48, 64, CV_8UC3, color));
    for (std::uint64_t sequence = 0; sequence < 300 && running(); ++sequence) {
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        sink({device.first, sequence, monotonic_ns()}, encoded);
    }
}

}  // namespace sensor_interface
