# 来源：按 catkin 构建约定编译和安装本包的节点或消息。
cmake_minimum_required(VERSION 3.0.2)
project(et3_serial_receiver)
find_package(catkin REQUIRED COMPONENTS rospy diagnostic_msgs std_msgs visualization_msgs message_generation et3_vision_interface et3_radio_interface)
catkin_python_setup()
add_message_files(FILES MatchStatus.msg MatchResult.msg RadioFieldPositions.msg
    RefereeState.msg RadioState.msg RadioPassword.msg ArmorFortify.msg RobotInteraction.msg)
generate_messages(DEPENDENCIES std_msgs)
catkin_package(CATKIN_DEPENDS rospy diagnostic_msgs std_msgs visualization_msgs message_runtime et3_vision_interface et3_radio_interface)
catkin_install_python(PROGRAMS scripts/serial_receiver.py scripts/referee_link.py DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY config launch rviz DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
