#!/usr/bin/env bash
# 来源：radar_station/radar.sh 的构建/运行方式与本工程 scripts/container.sh 的命令风格。
# 相机检测在宿主机运行（容器没有 OpenCV/CUDA/TensorRT），结果写入 .logs/camera/state.json，
# 容器内的 et3_camera_bridge 再转成 ROS 观测话题。
set -euo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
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
  cd "$root"
  nohup "$binary" "$config" >>"$log_dir/pipeline.log" 2>&1 &
  echo $! >"$pid_file"
  sleep 1
  if ! kill -0 "$(cat "$pid_file")" 2>/dev/null; then
    echo "[camera] 启动失败，日志末尾：" >&2
    tail -20 "$log_dir/pipeline.log" >&2
    rm -f "$pid_file"
    exit 1
  fi
  echo "[camera] 已启动 PID $(cat "$pid_file")，日志 $log_dir/pipeline.log"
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
  *) echo "用法：$0 {build|start|stop|restart|status}" >&2; exit 2 ;;
esac
