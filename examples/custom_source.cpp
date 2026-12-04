#include "sensor_interface/custom.h"

#include <chrono>
#include <string>
#include <thread>

extern "C" int sensor_interface_read_v1(
    void* context, int (*running)(void*),
    int (*emit)(void*, const char*, const uint8_t*, size_t)) {
    using namespace std::chrono;
    try {
        for (int i = 0; i < 150 && running(context); ++i) {
            std::this_thread::sleep_for(milliseconds(100));
            const auto now = duration_cast<nanoseconds>(steady_clock::now().time_since_epoch()).count();
            const std::string fields = "\"host_ns\":" + std::to_string(now)
                + ",\"acceleration_mps2\":[0,0,9.80665],\"angular_velocity_rad_s\":[0,0,0]"
                  ",\"axes\":\"sensor_xyz\"";
            if (!emit(context, fields.c_str(), nullptr, 0)) break;
        }
    } catch (...) {
        return 1;
    }
    return 0;
}
