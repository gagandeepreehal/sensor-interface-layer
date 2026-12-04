target_sources(sensor_capture PRIVATE src/synchronizer.cpp src/camera_capture.cpp)

if(SENSOR_INTERFACE_WITH_OPENCV)
    add_library(sensor_camera STATIC src/camera_capture_v4l2.cpp)
    target_include_directories(sensor_camera PUBLIC include)
    target_link_libraries(sensor_camera PUBLIC sensor_capture PRIVATE ${OpenCV_LIBS})
    target_compile_options(sensor_camera PRIVATE -Wall -Wextra -Wpedantic)
endif()
