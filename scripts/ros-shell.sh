#!/usr/bin/env bash
# VS Code 集成终端自动加载本工程与驱动的 ROS 环境。
source /opt/ros/noetic/setup.bash
source /opt/radar_ws/devel/setup.bash
if [[ -f /work/et3_ws/devel/setup.bash ]]; then
  source /work/et3_ws/devel/setup.bash
fi
exec bash --norc -i
