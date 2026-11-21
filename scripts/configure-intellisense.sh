#!/usr/bin/env bash
# 来源：使用 catkin_make 的编译数据库生成本工程的 C++ 索引。
# 只在 Noetic 容器内执行；编译数据库与头文件路径必须和编辑器所在容器一致。
set -eo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
if [[ ! -f /opt/ros/noetic/setup.bash || "$root" != /work/et3_ws ]]; then
  echo '请在本工程 Dev Container 中运行；工作目录应挂载为 /work/et3_ws。' >&2
  exit 1
fi
source /opt/ros/noetic/setup.bash
source /opt/radar_ws/devel/setup.bash
cd "$root"
# 宿主机 CMake Tools 可能生成不同绝对路径的缓存；保留旧缓存再重建，不删除源代码或 devel。
if [[ -f build/CMakeCache.txt ]]; then
  cached_source=$(sed -n 's/^CMAKE_HOME_DIRECTORY:INTERNAL=//p' build/CMakeCache.txt)
  if [[ -n "$cached_source" && "$cached_source" != "$root/src" ]]; then
    mkdir -p .logs
    backup=".logs/build-before-container-$(date +%Y%m%d-%H%M%S)"
    echo "旧缓存来自 $cached_source，备份到 $backup。"
    mv build "$backup"
  fi
fi
# 实际构建可同时生成自定义消息头文件，仅配置 CMake 会漏掉新建工程的消息头。
catkin_make -j2 -l2 -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
test -s build/compile_commands.json
test -f devel/include/et3_radar_msgs/TargetStateArray.h
echo '智能感知已就绪：build/compile_commands.json + devel/include。'
