# 来源：radar_station/CMakeLists.txt 与 radar_station/trt/CMakeLists.txt，
# 合并为单一宿主机构建目标；只保留海康相机（Aravis）分支，去掉串口、标定和录像入口。
cmake_minimum_required(VERSION 3.18)
project(et3_camera_pipeline C CXX CUDA)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Release" CACHE STRING "" FORCE)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_CUDA_FLAGS -use_fast_math)
# 与参考工程保持一致：只生成 compute_52 PTX，由较新的驱动 JIT 到本机架构。
if(NOT DEFINED CMAKE_CUDA_ARCHITECTURES)
    set(CMAKE_CUDA_ARCHITECTURES 52)
endif()

find_package(OpenCV REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(ARAVIS REQUIRED aravis-0.8)

list(APPEND CMAKE_MODULE_PATH ${CMAKE_CURRENT_SOURCE_DIR}/third_party/trt)
find_package(CUDA REQUIRED)
find_package(TensorRT REQUIRED)

file(GLOB_RECURSE TRTYOLO_SOURCES
    ${CMAKE_CURRENT_SOURCE_DIR}/third_party/trt/trtyolo/core/*.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/third_party/trt/trtyolo/utils/*.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/third_party/trt/trtyolo/infer/*.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/third_party/trt/trtyolo/infer/*.cu
    ${CMAKE_CURRENT_SOURCE_DIR}/third_party/trt/plugin/common/*.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/third_party/trt/plugin/common/*.cu
    ${CMAKE_CURRENT_SOURCE_DIR}/third_party/trt/plugin/efficientRotatedNMSPlugin/*.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/third_party/trt/plugin/efficientRotatedNMSPlugin/*.cu
    ${CMAKE_CURRENT_SOURCE_DIR}/third_party/trt/plugin/efficientIdxNMSPlugin/*.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/third_party/trt/plugin/efficientIdxNMSPlugin/*.cu
)
file(GLOB_RECURSE BYTETRACK_SOURCES
    ${CMAKE_CURRENT_SOURCE_DIR}/third_party/bytetrack/src/*.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/third_party/bytetrack/src/*.c
)
file(GLOB PIPELINE_SOURCES ${CMAKE_CURRENT_SOURCE_DIR}/src/*.cpp)

add_executable(et3_camera_pipeline
    ${PIPELINE_SOURCES}
    ${TRTYOLO_SOURCES}
    ${BYTETRACK_SOURCES}
)

# 离线回归：ByteTrack 空帧缓冲期与低置信度更新，不依赖相机。
add_executable(et3_bytetrack_regression
    tests/bytetrack_regression.cpp
    ${BYTETRACK_SOURCES}
)
target_include_directories(et3_bytetrack_regression PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/third_party/bytetrack/include
    ${OpenCV_INCLUDE_DIRS}
    ${EIGEN3_INCLUDE_DIR}
)
target_link_libraries(et3_bytetrack_regression PRIVATE ${OpenCV_LIBS})

add_executable(et3_ground_projection_regression tests/ground_projection_regression.cpp)
target_include_directories(et3_ground_projection_regression PRIVATE include ${OpenCV_INCLUDE_DIRS})
target_link_libraries(et3_ground_projection_regression PRIVATE ${OpenCV_LIBS})

target_include_directories(et3_camera_pipeline PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/third_party/bytetrack/include
    ${CMAKE_CURRENT_SOURCE_DIR}/third_party/trt
    ${CMAKE_CURRENT_SOURCE_DIR}/third_party/trt/trtyolo
    ${CMAKE_CURRENT_SOURCE_DIR}/third_party/trt/plugin
    ${OpenCV_INCLUDE_DIRS}
    ${EIGEN3_INCLUDE_DIR}
    ${ARAVIS_INCLUDE_DIRS}
    ${TensorRT_INCLUDE_DIRS}
    ${CUDA_INCLUDE_DIRS}
)
target_link_directories(et3_camera_pipeline PRIVATE ${ARAVIS_LIBRARY_DIRS})
target_link_libraries(et3_camera_pipeline PRIVATE
    ${OpenCV_LIBS}
    ${ARAVIS_LIBRARIES}
    ${TensorRT_LIBS}
    ${CUDA_LIBRARIES}
)

# 可选 ROS 2 图像输入（camera.source=ros2）。宿主机的 ROS 2 环境由
# scripts/camera-pipeline.sh 在编译/启动前 source；找不到时只保留 Aravis 模式。
find_package(rclcpp QUIET)
find_package(sensor_msgs QUIET)
if(rclcpp_FOUND AND sensor_msgs_FOUND)
    target_compile_definitions(et3_camera_pipeline PRIVATE ET3_HAVE_ROS2=1)
    target_link_libraries(et3_camera_pipeline PRIVATE rclcpp::rclcpp ${sensor_msgs_TARGETS})
    message(STATUS "ROS2 image input enabled")
else()
    message(STATUS "ROS2 image input disabled (rclcpp/sensor_msgs not found)")
endif()

install(TARGETS et3_camera_pipeline RUNTIME DESTINATION bin)
install(DIRECTORY config DESTINATION share/et3_camera_pipeline)
