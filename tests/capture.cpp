#include "sensor_interface/camera.hpp"

#include <arpa/inet.h>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <fcntl.h>
#include <iostream>
#include <stdexcept>
#include <sys/socket.h>
#include <termios.h>
#include <thread>
#include <unistd.h>

using namespace sensor_interface;

void check(bool ok, const char* message) {
    if (!ok) throw std::runtime_error(message);
}

void pairing() {
    Synchronizer sync({"front", "rear"}, 5);
    check(!sync.push({"front", 0, 100}), "paired without a rear frame");
    check(!sync.push({"rear", 0, 110}), "paired outside tolerance");
    const auto group = sync.push({"front", 1, 115});
    check(group && (*group)[0].sequence == 1 && (*group)[1].host_ns == 110,
          "did not pair queue heads in camera order at tolerance boundary");
    check(sync.dropped().at("front") == 1 && sync.dropped().at("rear") == 0,
          "did not count the evicted head");
    const auto message = encode_group(*group);
    check(message.find("\"skew_ns\":5") != std::string::npos, "wrong skew");
    Synchronizer bounded({"front", "rear"}, 5, 1);
    bounded.push({"front", 0, 100});
    bounded.push({"front", 1, 101});
    check(bounded.dropped().at("front") == 1, "queue overflow lost eviction");
}

void camera_workers() {
    int frames = 0;
    int groups = 0;
    const auto dropped = capture_cameras(
        {{"front", "left"}, {"rear", "right"}}, 5, [] { return true; },
        [](const CameraDevice& camera, const RunPredicate&, const FrameSink& send) {
            send({camera.first, 0, 100}, {0xff, 0xd8});
            send({camera.first, 1, 105}, {0xff, 0xd8});
        },
        [&](const std::string& stream, const std::string& fields, const Bytes& data) {
            if (stream == "groups") {
                check(fields.find("\"skew_ns\":0") != std::string::npos && data.empty(),
                      "published incorrect synchronized group");
                ++groups;
            } else {
                check(data == Bytes{0xff, 0xd8}, "changed frames from custom capture source");
                ++frames;
            }
        });
    check(frames == 4 && groups == 2 && dropped.at("front") == 0,
          "did not publish individual frames and both groups");
}

constexpr auto gga = "$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*47";

void framing_and_gga() {
    const auto message = pack("\"host_ns\":7", {0, 0xff, 0x12});
    const std::string header = "{\"version\":1,\"host_ns\":7}";
    check(message.size() == header.size() + 7, "wrong wire record length");
    check(message[0] == 0 && message[1] == 0 && message[2] == 0
          && message[3] == header.size(), "wrong big-endian header length");
    check(std::string(message.begin() + 4, message.end() - 3) == header
          && message[message.size() - 2] == 0xff, "changed JSON or binary data");
    const auto fix = parse_gga(gga, 8);
    check(fix && std::abs(*fix->latitude_deg - 48.1173) < 1e-8
          && std::abs(*fix->longitude_deg - 11.5166666666667) < 1e-8
          && fix->quality == 1 && fix->satellites == 8
          && fix->altitude_msl_m == 545.4 && fix->host_ns == 8, "wrong GGA decode");
    const auto invalid = parse_gga("$GPGGA,123519,,,,,0,00,,,,,,*47", 8);
    check(invalid && !invalid->latitude_deg && !invalid->altitude_msl_m,
          "no-fix sentence should have null coordinates and altitude");
    check(encode_fix(*invalid).find("\"latitude_deg\":null") != std::string::npos,
          "missing coordinates must serialize as null");
    bool rejected = false;
    try { parse_gga(std::string(gga).substr(0, std::string(gga).size() - 2) + "00", 8); }
    catch (const std::invalid_argument&) { rejected = true; }
    check(rejected, "corrupt GGA checksum accepted");
}

void loopback() {
    const int listener = socket(AF_INET, SOCK_STREAM, 0);
    check(listener >= 0, "socket failed");
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    check(bind(listener, reinterpret_cast<sockaddr*>(&address), sizeof(address)) == 0,
          "loopback bind failed");
    check(listen(listener, 1) == 0, "listen failed");
    socklen_t length = sizeof(address);
    check(getsockname(listener, reinterpret_cast<sockaddr*>(&address), &length) == 0,
          "getsockname failed");
    std::thread writer([&] {
        const int peer = accept(listener, nullptr, nullptr);
        if (peer < 0) return;
        const std::string line = std::string(gga) + "\r\n";
        send(peer, line.data(), 10, 0);
        send(peer, line.data() + 10, line.size() - 10, 0);
        close(peer);
        close(listener);
    });
    int fixes = 0;
    try {
        read_tcp("127.0.0.1", ntohs(address.sin_port), Protocol::nmea, [] { return true; },
                 [&](const std::string& fields, const Bytes& bytes) {
            check(fields.find("\"quality\":1") != std::string::npos && bytes.empty(),
                  "wrong replayed fix");
            ++fixes;
        });
    } catch (...) {
        writer.join();
        throw;
    }
    writer.join();
    check(fixes == 1, "TCP replay must emit exactly one fix");
}

void serial_replay() {
    const int writer = posix_openpt(O_RDWR | O_NOCTTY);
    check(writer >= 0, "pseudo-terminal open failed");
    check(grantpt(writer) == 0 && unlockpt(writer) == 0, "pseudo-terminal setup failed");
    const std::string device = ptsname(writer);
    const int tty = open(device.c_str(), O_RDWR | O_NOCTTY);
    check(tty >= 0, "pseudo-terminal slave open failed");
    std::atomic<bool> running{true};
    int fixes = 0;
    std::exception_ptr failure;
    std::thread worker([&] {
        try {
            read_serial(device, 115200, Protocol::nmea, [&] { return running.load(); },
                        [&](const std::string& fields, const Bytes& payload) {
                check(fields.find("\"quality\":1") != std::string::npos && payload.empty(),
                      "serial emitted an unexpected fix");
                ++fixes;
                running.store(false);
            });
        } catch (...) {
            failure = std::current_exception();
            running.store(false);
        }
    });
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    termios state{};
    bool raw_mode = false;
    while (running.load() && std::chrono::steady_clock::now() < deadline) {
        if (tcgetattr(tty, &state) == 0 && !(state.c_lflag & ICANON)) {
            raw_mode = true;
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    const std::string sample = "$GPGGA,123519,,,,,0,00,,,,,,*00\r\n" + std::string(gga) + "\r\n";
    const auto written = raw_mode ? write(writer, sample.data(), sample.size()) : -1;
    while (running.load() && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    running.store(false);
    worker.join();
    close(tty);
    close(writer);
    if (failure) std::rethrow_exception(failure);
    check(raw_mode && written == static_cast<ssize_t>(sample.size()) && fixes == 1,
          "serial reader did not skip the corrupt GGA and decode the next fix");
}

void sensor_packets() {
    // MIP descriptor set 0x80, scaled accelerometer field 0x04: 0.25, -0.5, 1.0 g.
    const Bytes mip{0x75, 0x65, 0x80, 0x0e, 0x0e, 0x04, 0x3e, 0x80, 0, 0,
                    0xbf, 0, 0, 0, 0x3f, 0x80, 0, 0, 0xb6, 0x95};
    auto corrupt = mip;
    corrupt.back() ^= 1;
    ProtocolDecoder decoder(Protocol::mip);
    const auto check_mip = [](const std::string& fields, const Bytes& bytes) {
        check(fields.find("\"acceleration_mps2\":[2.4516625,-4.903325,9.80665]")
                != std::string::npos, "wrong MIP acceleration units");
        check(fields.find("\"angular_velocity_rad_s\":null") != std::string::npos
              && bytes.empty(), "wrong MIP message shape");
    };
    int count = 0;
    const auto sink = [&](const std::string& meta, const Bytes& body) { check_mip(meta, body); ++count; };
    decoder.push(corrupt.data(), corrupt.size(), sink);
    const Bytes tail{0x19, 0x75};
    decoder.push(tail.data(), tail.size(), sink);
    decoder.push(mip.data() + 1, 7, sink);
    decoder.push(mip.data() + 8, mip.size() - 8, sink);
    check(count == 1, "MIP stream lost a split packet or emitted a corrupt packet");

    // Trimble record 2 with WGS84 (0.5 rad, -0.25 rad, 12.3 m).
    const Bytes gsof{2, 0, 0x40, 29, 7, 1, 2, 2, 24, 0x3f, 0xe0, 0, 0, 0, 0, 0, 0,
                     0xbf, 0xd0, 0, 0, 0, 0, 0, 0, 0x40, 0x28, 0x99, 0x99,
                     0x99, 0x99, 0x99, 0x9a, 0x2e, 3};
    ProtocolDecoder reports(Protocol::gsof);
    count = 0;
    const auto report_sink = [&](const std::string& fields, const Bytes& raw) {
        check(fields.find("\"transaction\":7,\"page\":1,\"last_page\":2") != std::string::npos
              && fields.find("\"records\":[2]") != std::string::npos, "wrong GSOF page");
        check(fields.find("\"latitude_deg\":28.64") != std::string::npos
              && fields.find("\"longitude_deg\":-14.32") != std::string::npos
              && fields.find("\"ellipsoid_height_m\":12.3") != std::string::npos,
              "wrong GSOF position");
        check(raw == gsof, "GSOF raw page changed");
        ++count;
    };
    reports.push(gsof.data(), 3, report_sink);
    reports.push(gsof.data() + 3, 7, report_sink);
    reports.push(gsof.data() + 10, gsof.size() - 10, report_sink);
    auto bad_gsof = gsof;
    bad_gsof[bad_gsof.size() - 2] ^= 1;
    reports.push(bad_gsof.data(), bad_gsof.size(), report_sink);
    check(count == 1, "GSOF stream lost a split packet or emitted a corrupt page");
}

int main() {
    try {
        pairing();
        camera_workers();
        framing_and_gga();
        loopback();
        serial_replay();
        sensor_packets();
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
