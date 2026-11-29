# 来源：本工程 src/camera/hikrobot 的 catkin 包结构；桥节点只需要 rospy 和消息包。
cmake_minimum_required(VERSION 3.0.2)
project(et3_camera_bridge)
find_package(catkin REQUIRED COMPONENTS rospy et3_vision_interface)
catkin_package(CATKIN_DEPENDS rospy et3_vision_interface)
catkin_install_python(PROGRAMS scripts/camera_bridge.py DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY launch config rviz DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
