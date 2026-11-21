# 来源：沿用本工程的 catkin 包结构，安装海康取流脚本与独立启动入口。
cmake_minimum_required(VERSION 3.0.2)
project(et3_hikrobot)
find_package(catkin REQUIRED)
catkin_package()
catkin_install_python(PROGRAMS scripts/hikrobot_camera.py DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY launch DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
