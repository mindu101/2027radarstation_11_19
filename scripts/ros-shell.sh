#!/usr/bin/env bash
# 来源：按 Noetic 工作空间的叠加顺序加载驱动和本工程环境。
# VS Code 集成终端自动加载本工程与驱动的 ROS 环境。
source /opt/ros/noetic/setup.bash
source /opt/radar_ws/devel/setup.bash
if [[ -f /work/et3_ws/devel/setup.bash ]]; then
  source /work/et3_ws/devel/setup.bash
fi
exec bash --norc -i
