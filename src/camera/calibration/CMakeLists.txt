# 来源：沿用 radar_station/calibration 的 OpenCV 依赖，独立编译本工程求解工具。
cmake_minimum_required(VERSION 3.10)
project(et3_camera_calibration LANGUAGES CXX)
find_package(OpenCV REQUIRED COMPONENTS core imgcodecs imgproc calib3d)
add_executable(intrinsic_solver intrinsic_solver.cpp)
target_compile_features(intrinsic_solver PRIVATE cxx_std_17)
target_include_directories(intrinsic_solver PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(intrinsic_solver PRIVATE ${OpenCV_LIBS})
