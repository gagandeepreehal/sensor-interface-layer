add_library(sensor_ouster STATIC src/lidar_frame_publisher.cpp src/ouster_imu.cpp)
add_library(SensorInterface::ouster ALIAS sensor_ouster)
set_target_properties(sensor_ouster PROPERTIES EXPORT_NAME ouster)
target_include_directories(sensor_ouster PRIVATE include ../common/include)
target_link_libraries(sensor_ouster
    PUBLIC sensor_capture OusterSDK::ouster_client Eigen3::Eigen
    PRIVATE OusterSDK::ouster_sensor OusterSDK::ouster_pcap OusterSDK::ouster_osf)
target_compile_options(sensor_ouster PRIVATE -Wall -Wextra -Wpedantic)
install(TARGETS sensor_ouster EXPORT SensorInterfaceTargets)
