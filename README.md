# Sensor interface layer

A standalone C++17 sensor acquisition library and CLI. Capture GMSL cameras
exposed through V4L2, receive GNSS and IMU streams, or read Ouster LiDAR. The CLI
publishes v1 binary messages to eCAL for recording with the stock HDF5 recorder.

## Build

Use a POSIX host, a C++17 toolchain with floating-point `std::to_chars`,
and CMake 3.20 or later. The base build has
camera pairing, GNSS and MIP decoders, TCP and serial readers, and the wire
format. It also builds both CLI entry points, `sensor-interface-layer` and
`sensor-acquisition`.

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel
ctest --test-dir build --output-on-failure
```

On a Linux sensing host, install the **eCAL 6.1 C++ SDK and recorder** and
enable `SENSOR_INTERFACE_WITH_ECAL` to run the CLI publishers. For the eCAL
Debian package, also install `libprotobuf-dev` and `protobuf-compiler` for
CMake discovery. Add OpenCV 4
with `core`, `imgcodecs` and `videoio` for cameras. Add the native Ouster
SDK 0.15.0 with sensor, PCAP and OSF support for LiDAR and its built-in IMU.
Enable the adapters you plan to use.

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release \
  -DSENSOR_INTERFACE_WITH_ECAL=ON \
  -DSENSOR_INTERFACE_WITH_OPENCV=ON \
  -DSENSOR_INTERFACE_WITH_OUSTER=ON
cmake --build build --parallel
cmake --install build --prefix "$HOME/.local"
```

Set `CMAKE_PREFIX_PATH` if a dependency uses a local install prefix. To build
Ouster SDK v0.15.0 from its public source, install its development dependencies
and configure with the sensor, PCAP and OSF options. For Ubuntu 22.04,
install `libeigen3-dev`, `libcurl4-openssl-dev`, `libpcap-dev`,
`libtins-dev`, `libpng-dev`, `libflatbuffers-dev`, `flatbuffers-compiler`
and `libglfw3-dev` for CMake package discovery. The v0.15.0 CMake project
uses `PACKAGE_VERSION` when generating its package version file.

```sh
cmake -S ouster-sdk -B ouster-build -DCMAKE_BUILD_TYPE=Release \
  -DPACKAGE_VERSION=0.15.0 -DBUILD_SENSOR=ON -DBUILD_PCAP=ON -DBUILD_OSF=ON \
  -DBUILD_VIZ=OFF -DBUILD_MAPPING=OFF
cmake --build ouster-build --parallel
cmake --install ouster-build --prefix "$HOME/.local"
```

[eCAL C++ setup](https://eclipse-ecal.github.io/ecal/v6.1/getting_started/howto/setup/cpp.html) ·
[Ouster SDK v0.15.0](https://github.com/ouster-lidar/ouster-sdk/tree/v0.15.0)

## Cameras and HDF5

Install the vendor driver and verify that the cameras supply frames through
Linux V4L2. Use the device paths for your rig.

```sh
sensor-interface-layer cameras --device front /dev/video0 --device rear /dev/video1 --skew-ms 15
```

Open eCAL Recorder and select `sensors/camera/front`, `sensors/camera/rear`
and `sensors/camera/groups`. After stopping the recording, open the
measurement in eCAL Player and Monitor to check all three topics. For a timed
headless recording, start the publishers and run:

```sh
mkdir -p recordings
ecal_rec --record 10 --meas-root-dir "$PWD/recordings" --meas-name camera-test \
  --whitelist sensors/camera/front,sensors/camera/rear,sensors/camera/groups
```

Each camera runs in its own capture thread. Individual frames publish as
they arrive. The pairing queue consumes one frame per camera when its heads
fall within the tolerance. It evicts older unmatched heads and reports counts
on exit. The group references frames by camera, sequence and host time, with
the measured skew in nanoseconds.

Camera timestamps measure when OpenCV returns each frame on one host
monotonic clock. Driver buffering, JPEG encoding and scheduling affect
observed skew. For exposure synchronization or multi-host time alignment,
supply a source with a verified common capture clock and validate with a
physical timing target.

Run `sensor-interface-layer synthetic-cameras` as the publisher to send two
generated JPEG streams through the same capture and recorder path.
On Linux, `bash tests/record-camera.sh "$PWD/build/sensor-interface-layer"`
exercises eCAL and checks the HDF5 topics with `h5ls`. For containers
requiring local shared-memory registration, copy [examples/ecal.yaml](examples/ecal.yaml)
to the working directory of both publisher and recorder. Physical sensor
acceptance is performed on the sensing host.

[Neousys GMSL hardware](https://www.neousys-tech.com/en/product/feature/gmsl-camera/gmsl2) ·
[SENSING World camera setup](https://wiki.sensing-world.com/docs/1_1_Serdes_Camera/GMSL_Camera/Getting_Started/Employing_Camera) ·
[eCAL recording guide](https://eclipse-ecal.github.io/ecal/v6.1/getting_started/recorder.html)

## GNSS, IMU and LiDAR

| Hardware or input | Capture path |
|---|---|
| SENSING World GMSL cameras and Neousys GMSL capture setups, including the PCIe-GL26 | `cameras` reads vendor-configured V4L2 streams. Install the board driver and configure camera formats and boot settings on the host. |
| Trimble BX992 GNSS | `trimble` reads NMEA GGA over TCP. `trimble-gsof` decodes position/time when available and preserves complete validated GSOF pages. |
| MicroStrain 3DM-CV7-AHRS | `microstrain` reads USB serial MIP. Configure scaled accelerometer and gyroscope output on the device first. The adapter reports m/s² and rad/s. AHRS filter outputs and device setup are separate vendor functions. |
| Ouster OS1-128 LiDAR and integrated IMU | `ouster` reads live scans, compatible OSF or PCAP. `ouster-imu` reads the live UDP stream or PCAP. For live capture, configure independent packet sources if the SDK cannot share UDP ports. |
| Other GNSS and IMU hardware | `nmea-tcp` and `nmea-serial` accept GGA receivers. Use the native source hook for other devices or formats. |

```sh
sensor-interface-layer trimble RECEIVER_HOST PORT
sensor-interface-layer trimble-gsof RECEIVER_HOST PORT
sensor-interface-layer microstrain /dev/ttyACM0 --baudrate BAUD
sensor-interface-layer nmea-serial /dev/ttyUSB0 --baudrate BAUD
sensor-interface-layer ouster LIDAR_HOST
sensor-interface-layer ouster capture.osf
sensor-interface-layer ouster capture.pcap --metadata capture.json
sensor-interface-layer ouster-imu capture.pcap --metadata capture.json
```

Use the configured receiver port and baud rate. GGA includes fix quality, raw
UTC time of day, satellite count, HDOP and altitude above mean sea level.
Quality zero gives an invalid fix with absent coordinates. The GSOF adapter
retains transaction and page identifiers so an application can decode further
records, including attitude or uncertainty, when the receiver supplies them.

Keep the matching Ouster metadata JSON beside each PCAP or pass `--metadata`.
Select compatible captures for SDK 0.15.0. Newer OSF encodings may require a
newer SDK. The eCAL LiDAR topic carries the first-return range image and column
timestamps. Use the native scan API for additional fields and Ouster metadata
for XYZ projection. Keep the sensor timestamp mode with the measurement when
comparing clocks. Live capture also accepts `--lidar-port` and `--imu-port`.
To run the offline Ouster tests, configure with
`-DSENSOR_INTERFACE_OUSTER_FIXTURES=/path/to/ouster-sdk/tests` against the
public v0.15.0 source checkout.

[Trimble port configuration](https://receiverhelp.trimble.com/oem-gnss/help-io-config-configuration.html) ·
[Trimble GSOF records](https://receiverhelp.trimble.com/oem-gnss/gsof-messages-gsof.html) ·
[MicroStrain MIP sensor data](https://lord-microstrain.github.io/mip_sdk_documentation/latest/group__sensor__data__c.html) ·
[Ouster native API](https://docs.ouster.com/sdk-docs/0.15.0/cpp/api.html)

## Native interfaces and samples

The CMake package exports `SensorInterface::capture`. Link
`SensorInterface::ouster` for access to the complete SDK scan when the
Ouster adapter is enabled.

```cmake
find_package(SensorInterface CONFIG REQUIRED)
target_link_libraries(my_capture PRIVATE SensorInterface::capture)
```

```cpp
#include <sensor_interface/capture.hpp>

#include <iostream>

int main() {
    using namespace sensor_interface;
    read_tcp("receiver-host", 5017, Protocol::nmea, [] { return true; },
             [](const std::string& fields, const Bytes& payload) {
                 const auto message = pack(fields, payload);
                 std::cout << message.size() << '\n';
             });
}
```

[The sample NMEA stream](examples/data/fix.nmea) can be sent over loopback with
`nc -l 5017 < examples/data/fix.nmea`. The test suite replays a split GGA
sentence over TCP and tests MIP and GSOF framing using
[synthetic packet examples](examples/data/sensor-packets.txt).

Custom cameras can pass a `CameraSource` to `capture_cameras` and use the
same capture threads, queue pairing and output. Other adapters can publish
through the native [custom source ABI](include/sensor_interface/custom.h).
For example on Linux, after building with eCAL enabled:

```sh
sensor-interface-layer custom ./build/libexample-imu-source.so --topic sensors/imu/custom
```

The sample [C++ adapter](examples/custom_source.cpp) emits a simulated
stationary IMU. A source can export `sensor_interface_read_v1` or use
`LIBRARY:FUNCTION` to select another exported entry point. When migrating a
Python `module:factory` adapter, implement the same sensor reads in the native
source and emit the same metadata and bytes. Include the sensor's units, axes
and timestamp basis in custom metadata.

## Message format and source layout

All topics use [wire format v1](docs/wire-format.md). A four-byte big-endian
length precedes the UTF-8 JSON header and optional bytes. Use `--topic` to
isolate rigs or sessions. The capture interfaces accept callbacks and can be
reused with another publisher.

The source is organized under [modules/SAL](modules/SAL) by camera capture,
GNSS, IMU, LiDAR and the command entry point. Vendor drivers, vehicle CAN
integration and board setup belong to the sensing host.

## License

Project-owned code is available under the [MIT License](LICENSE).
