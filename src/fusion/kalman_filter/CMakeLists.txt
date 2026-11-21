# 来源：T-DT_Radar/src/fusion/kalman_filter/CMakeLists.txt 的 ament 库结构，
# 改写为 ROS 1 catkin 可执行节点；滤波器头文件保留在 include/。
cmake_minimum_required(VERSION 3.0.2)
project(et3_fusion)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(catkin REQUIRED COMPONENTS
    roscpp
    std_msgs
    geometry_msgs
    visualization_msgs
    et3_radar_msgs
    et3_vision_interface
    et3_radio_interface
)
find_package(Eigen3 REQUIRED)

catkin_package(
    INCLUDE_DIRS include
    CATKIN_DEPENDS roscpp std_msgs geometry_msgs visualization_msgs
                   et3_radar_msgs et3_vision_interface et3_radio_interface
)

include_directories(include ${catkin_INCLUDE_DIRS} ${EIGEN3_INCLUDE_DIR})

add_executable(fusion src/kalman_filter.cpp)
add_dependencies(fusion ${catkin_EXPORTED_TARGETS})
target_link_libraries(fusion ${catkin_LIBRARIES})

install(TARGETS fusion RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY include launch config DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
