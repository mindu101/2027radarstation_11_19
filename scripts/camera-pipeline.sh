#!/usr/bin/env bash
# 来源：radar_station/radar.sh 的构建/运行方式与本工程 scripts/container.sh 的命令风格。
# 相机检测在宿主机运行（容器没有 OpenCV/CUDA/TensorRT），结果写入 .logs/camera/state.json，
# 容器内的 et3_camera_bridge 再转成 ROS 观测话题。
set -euo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
# 相机流程在宿主机运行；ROS2 图像输入（camera.source=ros2）需要 rclcpp/sensor_msgs 的
# 编译与运行环境。这里在构建和启动前 source 当前 ROS 2 发行版，不改变 Aravis 模式。
if [[ -n "${ROS_DISTRO:-}" && -f "/opt/ros/${ROS_DISTRO}/setup.bash" ]]; then
  set +u
  # shellcheck disable=SC1090
  source "/opt/ros/${ROS_DISTRO}/setup.bash"
  set -u
elif [[ -f /opt/ros/jazzy/setup.bash ]]; then
  set +u
  # shellcheck disable=SC1091
  source /opt/ros/jazzy/setup.bash
  set -u
fi
source_dir="$root/src/camera/pipeline"
build_dir="$root/.cache/camera_pipeline"
binary="$build_dir/et3_camera_pipeline"
config="$root/src/camera/pipeline/config/camera_pipeline.yaml"
log_dir="$root/.logs/camera"
pid_file="$log_dir/pipeline.pid"
mkdir -p "$log_dir"

build() {
  echo "[camera] 配置 $build_dir"
  cmake_args=(-S "$source_dir" -B "$build_dir" -DCMAKE_BUILD_TYPE=Release)
  # 允许用环境变量覆盖 TensorRT 路径；未设置时 FindTensorRT.cmake 自行搜索。
  [[ -n "${ET3_TENSORRT_INCLUDE:-}" ]] && cmake_args+=("-DTensorRT_INCLUDE_DIRS=$ET3_TENSORRT_INCLUDE")
  [[ -n "${ET3_TENSORRT_LIBRARY_NVINFER:-}" ]] && cmake_args+=("-DTensorRT_LIBRARY_NVINFER=$ET3_TENSORRT_LIBRARY_NVINFER")
  [[ -n "${ET3_TENSORRT_LIBRARY_NVINFER_PLUGIN:-}" ]] && cmake_args+=("-DTensorRT_LIBRARY_NVINFER_PLUGIN=$ET3_TENSORRT_LIBRARY_NVINFER_PLUGIN")
  [[ -n "${ET3_TENSORRT_LIBRARY_NVONNXPARSER:-}" ]] && cmake_args+=("-DTensorRT_LIBRARY_NVONNXPARSER=$ET3_TENSORRT_LIBRARY_NVONNXPARSER")
  cmake "${cmake_args[@]}" >"$log_dir/build.log" 2>&1 || { tail -40 "$log_dir/build.log"; exit 1; }
  cmake --build "$build_dir" -j"${ET3_CAMERA_BUILD_JOBS:-2}" >>"$log_dir/build.log" 2>&1 \
    || { tail -40 "$log_dir/build.log"; exit 1; }
  echo "[camera] 构建完成 $binary"
}

needs_build() {
  [[ ! -x "$binary" ]] && return 0
  [[ -n "$(find "$source_dir" -type f \( -name '*.cpp' -o -name '*.hpp' -o -name '*.h' -o -name '*.cu' -o -name 'CMakeLists.txt' \) -newer "$binary" -print -quit)" ]]
}

start() {
  if needs_build; then build; fi
  if [[ -f "$pid_file" ]] && kill -0 "$(cat "$pid_file")" 2>/dev/null; then
    echo "[camera] 已在运行（PID $(cat "$pid_file")）"
    return 0
  fi
  rm -f "$pid_file"
  if [[ ! -f "$root/src/camera/calibration/data/laboratory.yaml" ]]; then
    echo "[camera] 警告：尚未导入标定文件，检测框能发布但 map 坐标无效。"
    echo "[camera] 先运行 ./scripts/camera_calibration.py import"
  fi
  local previous_sequence
  previous_sequence=$(python3 -c 'import json,sys
try:
    print(json.load(open(sys.argv[1])).get("sequence", -1))
except Exception:
    print(-1)' "$log_dir/state.json" 2>/dev/null || echo -1)
  local start_epoch log_offset
  start_epoch=$(date +%s)
  log_offset=$(stat -c %s "$log_dir/pipeline.log" 2>/dev/null || echo 0)
  cd "$root"
  # 在独立会话中启动：关闭启动脚本的锁 FD（9），避免相机进程一直占着 flock；
  # 同时脱离当前终端/进程组，启动脚本退出后相机继续运行。
  # bash 先写入自己的 PID 再 exec，确保 pid 文件指向真正的相机进程。
  setsid bash -c 'echo $$ >"$1"; exec "$2" "$3"' _ "$pid_file" "$binary" "$config" \
    >>"$log_dir/pipeline.log" 2>&1 < /dev/null 9>&- &
  local pid
  for _ in $(seq 1 50); do
    [[ -s "$pid_file" ]] && break
    sleep .1
  done
  pid=$(cat "$pid_file" 2>/dev/null || true)
  if [[ -z "$pid" ]]; then
    echo "[camera] 启动器没有写出 PID，日志末尾：" >&2
    tail -20 "$log_dir/pipeline.log" >&2
    rm -f "$pid_file"
    exit 1
  fi
  # 进程存活不等于相机已经出图：设备未打开时程序会一直重试。
  # 必须等到本次启动之后写出新的 state.json（序号变化）才算就绪。
  local ready_timeout="${ET3_CAMERA_READY_TIMEOUT:-45}"
  local attempt sequence mtime
  for ((attempt = 1; attempt <= ready_timeout; ++attempt)); do
    sleep 1
    if ! kill -0 "$pid" 2>/dev/null; then
      echo "[camera] 进程已退出，本次启动日志末尾：" >&2
      tail -c +$((log_offset + 1)) "$log_dir/pipeline.log" | tail -20 >&2
      rm -f "$pid_file"
      exit 1
    fi
    if [[ -f "$log_dir/state.json" ]]; then
      mtime=$(stat -c %Y "$log_dir/state.json")
      sequence=$(python3 -c 'import json,sys
try:
    print(json.load(open(sys.argv[1])).get("sequence", -1))
except Exception:
    print(-1)' "$log_dir/state.json" 2>/dev/null || echo -1)
      if (( mtime >= start_epoch )) && [[ "$sequence" != "$previous_sequence" ]]; then
        echo "[camera] 已就绪 PID $pid，state.json 序号 $sequence，日志 $log_dir/pipeline.log"
        return 0
      fi
    fi
  done
  echo "[camera] ${ready_timeout}s 内没有收到新快照，停止相机进程。本次启动日志末尾：" >&2
  tail -c +$((log_offset + 1)) "$log_dir/pipeline.log" | tail -20 >&2
  kill -INT "$pid" 2>/dev/null || true
  sleep 1
  kill -KILL "$pid" 2>/dev/null || true
  rm -f "$pid_file"
  exit 1
}

stop() {
  if [[ -f "$pid_file" ]]; then
    pid=$(cat "$pid_file")
    if kill -0 "$pid" 2>/dev/null; then
      kill -INT "$pid" 2>/dev/null || true
      for _ in $(seq 20); do kill -0 "$pid" 2>/dev/null || break; sleep .1; done
      kill -KILL "$pid" 2>/dev/null || true
    fi
    rm -f "$pid_file"
  fi
  echo "[camera] 已停止"
}

status() {
  if [[ -f "$pid_file" ]] && kill -0 "$(cat "$pid_file")" 2>/dev/null; then
    echo "[camera] 运行中 PID $(cat "$pid_file")"
  else
    echo "[camera] 未运行"
    return 1
  fi
  if [[ -f "$log_dir/state.json" ]]; then
    age=$(( $(date +%s) - $(stat -c %Y "$log_dir/state.json") ))
    echo "[camera] state.json 年龄 ${age}s"
  else
    echo "[camera] 尚无 state.json"
  fi
}

case "${1:-start}" in
  build) build ;;
  start) start ;;
  stop) stop ;;
  restart) stop; start ;;
  status) status ;;
  test)
    if needs_build; then build; fi
    "$build_dir/et3_bytetrack_regression"
    exec "$build_dir/et3_ground_projection_regression"
    ;;
  *) echo "用法：$0 {build|start|stop|restart|status|test}" >&2; exit 2 ;;
esac
