add_library(sensor_capture STATIC)
add_library(SensorInterface::capture ALIAS sensor_capture)
set_target_properties(sensor_capture PROPERTIES EXPORT_NAME capture)
target_compile_features(sensor_capture PUBLIC cxx_std_17)
target_include_directories(sensor_capture
    PUBLIC
        $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
    PRIVATE common/include)
target_link_libraries(sensor_capture PUBLIC Threads::Threads)
target_compile_options(sensor_capture PRIVATE -Wall -Wextra -Wpedantic)

add_subdirectory(common)
add_subdirectory(gnss)
add_subdirectory(imu)
add_subdirectory(camera_direct)
if(SENSOR_INTERFACE_WITH_OUSTER)
    add_subdirectory(lidar)
endif()
add_subdirectory(sal_node)
install(TARGETS sensor_capture EXPORT SensorInterfaceTargets)
