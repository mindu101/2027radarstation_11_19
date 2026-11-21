# 来源：T-DT_Radar/src/interface/radio_interface/CMakeLists.txt 的 ROS 2 结构，
# 改写为 ROS 1 catkin 消息包，只保留敌方位置数组。
cmake_minimum_required(VERSION 3.0.2)
project(et3_radio_interface)

find_package(catkin REQUIRED COMPONENTS message_generation std_msgs)

add_message_files(FILES Position.msg)
generate_messages(DEPENDENCIES std_msgs)

catkin_package(CATKIN_DEPENDS message_runtime std_msgs)
