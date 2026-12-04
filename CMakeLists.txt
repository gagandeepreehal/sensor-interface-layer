cmake_minimum_required(VERSION 3.20)
project(SensorInterfaceLayer VERSION 0.1.0 LANGUAGES CXX)

include(CTest)
include(GNUInstallDirs)
include(CMakePackageConfigHelpers)

option(SENSOR_INTERFACE_WITH_ECAL "Build publishers against the eCAL 6.1 SDK" OFF)
option(SENSOR_INTERFACE_WITH_OPENCV "Build V4L2 and synthetic camera sources with OpenCV" OFF)
option(SENSOR_INTERFACE_WITH_OUSTER "Build LiDAR and IMU readers with Ouster SDK 0.15.0" OFF)

if(NOT UNIX)
    message(FATAL_ERROR "Sensor Interface Layer requires a POSIX host")
endif()
find_package(Threads REQUIRED)
if(SENSOR_INTERFACE_WITH_ECAL)
    find_package(eCAL 6.1...<6.2 CONFIG REQUIRED)
endif()
if(SENSOR_INTERFACE_WITH_OPENCV)
    find_package(OpenCV 4 CONFIG REQUIRED COMPONENTS core imgcodecs videoio)
endif()
if(SENSOR_INTERFACE_WITH_OUSTER)
    find_package(OusterSDK 0.15.0 EXACT CONFIG REQUIRED COMPONENTS Static)
endif()

add_subdirectory(modules/SAL)

if(BUILD_TESTING)
    set(SENSOR_INTERFACE_OUSTER_FIXTURES "" CACHE PATH "Ouster SDK v0.15.0 tests directory")
    add_executable(sensor-interface-tests tests/capture.cpp)
    target_link_libraries(sensor-interface-tests PRIVATE SensorInterface::capture)
    add_test(NAME capture-protocols COMMAND sensor-interface-tests)
    add_test(NAME cli-help COMMAND sensor-interface-layer --help)
    add_test(NAME previous-cli-alias COMMAND sensor-acquisition --help)
    add_test(NAME camera-command-help COMMAND sensor-interface-layer cameras --help)
    add_test(NAME invalid-port COMMAND sensor-interface-layer trimble 127.0.0.1 65536)
    set_tests_properties(capture-protocols PROPERTIES TIMEOUT 10)
    set_tests_properties(invalid-port PROPERTIES WILL_FAIL TRUE)
    if(SENSOR_INTERFACE_WITH_OUSTER AND SENSOR_INTERFACE_OUSTER_FIXTURES)
        add_executable(sensor-ouster-tests tests/ouster_sources.cpp)
        target_link_libraries(sensor-ouster-tests PRIVATE SensorInterface::ouster)
        add_test(NAME ouster-fixtures COMMAND sensor-ouster-tests "${SENSOR_INTERFACE_OUSTER_FIXTURES}")
    endif()
endif()

install(FILES include/sensor_interface/camera.hpp include/sensor_interface/capture.hpp
              include/sensor_interface/custom.h
        DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/sensor_interface)
if(SENSOR_INTERFACE_WITH_OUSTER)
    install(FILES include/sensor_interface/ouster.hpp DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/sensor_interface)
endif()
install(EXPORT SensorInterfaceTargets NAMESPACE SensorInterface::
        DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/SensorInterface)
configure_package_config_file(cmake/SensorInterfaceConfig.cmake.in
    ${CMAKE_CURRENT_BINARY_DIR}/SensorInterfaceConfig.cmake
    INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/SensorInterface)
write_basic_package_version_file(
    ${CMAKE_CURRENT_BINARY_DIR}/SensorInterfaceConfigVersion.cmake
    COMPATIBILITY SameMajorVersion)
install(FILES
    ${CMAKE_CURRENT_BINARY_DIR}/SensorInterfaceConfig.cmake
    ${CMAKE_CURRENT_BINARY_DIR}/SensorInterfaceConfigVersion.cmake
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/SensorInterface)

add_library(example-imu-source MODULE examples/custom_source.cpp)
target_compile_features(example-imu-source PRIVATE cxx_std_17)
target_link_libraries(example-imu-source PRIVATE SensorInterface::capture)
