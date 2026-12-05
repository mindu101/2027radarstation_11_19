#!/usr/bin/env bash
# 来源：本工程 start.sh 的雷达链路编排，裁掉激光雷达/驱动/背景部分；
# 用于 camera_radio 模式：海康相机 + 只读无线电 + 裁判链路 + 融合，无线电优先。
set -euo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
export LOCAL_UID=$(id -u) LOCAL_GID=$(id -g)
export ET3_ROS_MASTER_URI=${ET3_ROS_MASTER_URI:-http://127.0.0.1:11321}
ET3=(docker compose -f "$root/docker/compose.yaml")
if [[ -n "${ET3_RADIO_TTY:-}" && -n "${ET3_REFEREE_TTY:-}" \
      && "${ET3_RADIO_TTY}" -ef "${ET3_REFEREE_TTY}" ]]; then
  echo '无线电接收与裁判上报需要两个不同的串口。' >&2
  exit 2
fi
if [[ -n "${ET3_RADIO_TTY:-}" ]]; then
  ET3+=(-f "$root/docker/serial-radio.compose.yaml")
fi
if [[ -n "${ET3_REFEREE_TTY:-}" ]]; then
  ET3+=(-f "$root/docker/serial-referee.compose.yaml")
fi
radio_receiver=false
referee_report=false
if [[ -n "${ET3_RADIO_TTY:-}" ]]; then radio_receiver=true; fi
if [[ -n "${ET3_REFEREE_TTY:-}" ]]; then referee_report=true; fi

action=start
rviz=true
build=true
for arg in "$@"; do
  case "$arg" in
    start|restart|stop|status) action=$arg ;;
    --headless) rviz=false ;;
    --no-build) build=false ;;
    -h|--help)
      echo "用法：$0 [start|restart|stop|status] [--headless] [--no-build]"
      echo '相机+无线电模式：不启动激光雷达和驱动；无线电有效时优先，否则使用相机。'
      echo '默认打开 RViz 和 Qt 监控界面；--headless 不打开窗口。'
      echo '切换模式请修改 et3.yaml 的 fusion.input_mode: camera_radio | camera_lidar。'
      exit 0 ;;
    *) echo "未知参数：$arg" >&2; exit 2 ;;
  esac
done
mkdir -p "$root/.logs/live"
exec 9>"$root/.logs/live/camera_radio.lock"
flock -n 9 || { echo '另一个相机+无线电启动/停止操作正在执行。' >&2; exit 1; }

global_config="$root/src/lidar/localization/config/et3.yaml"
mode=$(/usr/bin/python3 -c 'import sys,yaml
try:
    print((yaml.safe_load(open(sys.argv[1])) or {}).get("fusion", {}).get("input_mode", "camera_lidar"))
except Exception:
    print("camera_lidar")' "$global_config")
if [[ "$action" != stop && "$action" != status && "$mode" != camera_radio ]]; then
  echo "et3.yaml 的 fusion.input_mode=$mode，不是 camera_radio。请先修改 YAML，或使用 ./start.sh。" >&2
  exit 2
fi

docker info >/dev/null
run_ros() {
  "${ET3[@]}" exec -T et3 bash -lc '
    set -e
    source /opt/ros/noetic/setup.bash
    source /work/et3_ws/devel/setup.bash
    exec "$@"
  ' et3-camera-radio "$@"
}
stop_pipeline() {
  "$root/scripts/camera-dashboard.sh" stop
  "$root/scripts/camera-pipeline.sh" stop || true
  if [[ -n "$("${ET3[@]}" ps --status running -q et3)" ]]; then
    "${ET3[@]}" exec -T et3 python3 /work/et3_ws/scripts/stop_pipeline.py
  fi
}

if [[ "$action" == stop ]]; then
  stop_pipeline
  echo '相机+无线电链路已停止。'
  exit 0
fi

if [[ "$action" == status ]]; then
  "${ET3[@]}" ps
  "$root/scripts/camera-pipeline.sh" status || true
  "$root/scripts/camera-dashboard.sh" status || true
  if [[ -n "$("${ET3[@]}" ps --status running -q et3)" ]]; then
    run_ros timeout --signal=INT 8s rosnode list >/dev/null 2>&1 || true
    if run_ros timeout --signal=INT 8s rostopic echo -n1 /radar/fusion/targets >/dev/null 2>&1; then
      echo '[fusion] 正在发布 /radar/fusion/targets'
    else
      echo '[fusion] 尚未收到 /radar/fusion/targets'
    fi
  fi
  exit 0
fi

if [[ "$rviz" == true ]]; then
  if [[ -z "${DISPLAY:-}" ]] || ! command -v xauth >/dev/null; then
    echo '桌面环境不可用；无窗口启动请加 --headless。' >&2
    exit 1
  fi
fi
stop_pipeline
if [[ "$build" == true ]]; then
  echo '[1/3] 容器内增量编译……（日志 .logs/live/camera_radio_build.log）'
  if ! "$root/scripts/container.sh" build >"$root/.logs/live/camera_radio_build.log" 2>&1; then
    tail -60 "$root/.logs/live/camera_radio_build.log"
    exit 1
  fi
else
  "${ET3[@]}" up -d et3
fi
if [[ "$rviz" == true ]]; then
  auth=$(mktemp "$root/.logs/live/xauth.XXXXXX")
  trap 'rm -f -- "$auth"' EXIT
  chmod 600 "$auth"
  xauth nlist "$DISPLAY" | sed 's/^..../ffff/' | xauth -f "$auth" nmerge -
  [[ -s "$auth" ]] || { echo '未取得 X11 授权；请从桌面终端运行或加 --headless。' >&2; exit 1; }
  "${ET3[@]}" cp "$auth" et3:/tmp/et3.xauthority
  rm -f -- "$auth"
fi
echo '[2/3] 启动相机桥、串口与融合……'
"${ET3[@]}" exec -d et3 bash -lc '
  set -e
  source /opt/ros/noetic/setup.bash
  source /work/et3_ws/devel/setup.bash
  exec roslaunch --port=11321 et3_camera_bridge camera_radio.launch \
    "rviz:=$1" "radio_receiver:=$2" "referee_report:=$3" \
    > /work/et3_ws/.logs/live/camera_radio.log 2>&1
' et3-camera-radio-launch "$rviz" "$radio_receiver" "$referee_report"
fail_and_stop() {
  echo "$1" >&2
  stop_pipeline
  exit 1
}
echo '[3/3] 启动宿主相机并等待快照……'
if ! "$root/scripts/camera-pipeline.sh" start; then
  fail_and_stop '相机启动失败，已停止本次已启动的 ROS 链路。'
fi
if ! run_ros timeout --signal=INT 10s rostopic echo -n1 /radar/camera/observations >/dev/null; then
  fail_and_stop '相机桥没有发布 /radar/camera/observations；检查 .logs/live/camera_radio.log。'
fi
if ! run_ros timeout --signal=INT 10s rostopic echo -n1 /radar/fusion/targets >/dev/null; then
  fail_and_stop '融合节点没有发布 /radar/fusion/targets；检查 .logs/live/camera_radio.log。'
fi
if [[ "$rviz" == true ]]; then
  echo '[dashboard] 打开 Qt 监控界面……'
  if ! "$root/scripts/camera-dashboard.sh" start; then
    echo '处理链路已启动，但 Qt 监控界面启动失败；可单独运行 ./scripts/camera-dashboard.sh start 重试。' >&2
    exit 1
  fi
fi
echo "启动成功。日志：$root/.logs/live/camera_radio.log"
echo '停止：./start.sh stop（或 ./scripts/start-camera-radio.sh stop）'
