#include "runtime.hpp"
#include "sensor_interface/custom.h"

#include <dlfcn.h>
#include <exception>
#include <stdexcept>

namespace sensor_interface {
namespace {

struct Callbacks {
    const RunPredicate& running;
    const MessageSink& sink;
    std::exception_ptr error = nullptr;
};

int plugin_running(void* context) {
    auto& state = *static_cast<Callbacks*>(context);
    if (state.error) return 0;
    try {
        return state.running() ? 1 : 0;
    } catch (...) {
        state.error = std::current_exception();
        return 0;
    }
}

int plugin_emit(void* context, const char* fields, const std::uint8_t* bytes, std::size_t size) {
    auto& state = *static_cast<Callbacks*>(context);
    if (!plugin_running(context)) return 0;
    try {
        if (!fields || (!bytes && size)) throw std::invalid_argument("invalid custom sample");
        state.sink(fields, size ? Bytes(bytes, bytes + size) : Bytes{});
        return 1;
    } catch (...) {
        state.error = std::current_exception();
        return 0;
    }
}

}  // namespace

void read_custom(const std::string& source, const RunPredicate& running, const MessageSink& sink) {
    const auto separator = source.rfind(':');
    const auto path = source.substr(0, separator);
    const auto name = separator == std::string::npos
        ? "sensor_interface_read_v1" : source.substr(separator + 1);
    struct Library {
        void* handle;
        ~Library() { if (handle) dlclose(handle); }
    };
    const Library library{dlopen(path.c_str(), RTLD_NOW | RTLD_LOCAL)};
    if (!library.handle) throw std::runtime_error(dlerror());
    dlerror();
    const auto factory = reinterpret_cast<sensor_interface_source_v1>(dlsym(library.handle, name.c_str()));
    if (const auto* error = dlerror()) throw std::runtime_error(error);
    if (!factory) throw std::runtime_error("custom source function resolved to null");

    Callbacks callbacks{running, sink};
    const int result = factory(&callbacks, plugin_running, plugin_emit);
    if (callbacks.error) std::rethrow_exception(callbacks.error);
    if (result) throw std::runtime_error("custom source failed with code " + std::to_string(result));
}

}  // namespace sensor_interface
