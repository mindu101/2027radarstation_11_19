# 来源：T-DT_Radar/src/interface/vision_interface/CMakeLists.txt 的 ROS 2 ament 结构，
# 改写为 ROS 1 catkin 消息包，仅保留本工程融合需要的消息。
cmake_minimum_required(VERSION 3.0.2)
project(et3_vision_interface)

find_package(catkin REQUIRED COMPONENTS message_generation std_msgs)

add_message_files(FILES
    CameraObservation.msg
    CameraObservationArray.msg
    FusionTarget.msg
    FusionTargetArray.msg
    MatchInfo.msg
)
generate_messages(DEPENDENCIES std_msgs)

catkin_package(CATKIN_DEPENDS message_runtime std_msgs)
