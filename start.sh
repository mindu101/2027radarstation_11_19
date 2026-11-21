#!/usr/bin/env bash
# 实机一键启动。复用原驱动；所有 ROS 命令、编译与检查仍在 Noetic 容器内执行。
set -euo pipefail
ROOT=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
RADAR_ROOT=/home/mindu/radar/radar_docker
export LOCAL_UID=$(id -u) LOCAL_GID=$(id -g)
export ET3_ROS_MASTER_URI=http://127.0.0.1:11321
ET3=(docker compose -f "$ROOT/docker/compose.yaml")
DRIVER=(docker compose --project-directory "$RADAR_ROOT" -f "$RADAR_ROOT/compose.yaml")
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
      echo '默认：增量编译、确保真实点云、重启本工程处理链路、采集背景、打开 RViz。'
      echo 'stop 只停止本工程处理节点；雷达驱动及其 Master 保留。'
      exit 0 ;;
    *) echo "未知参数：$arg" >&2; exit 2 ;;
  esac
done
mkdir -p "$ROOT/.logs/live"
exec 9>"$ROOT/.logs/live/start.lock"
flock -n 9 || { echo '另一个启动/停止操作正在执行。' >&2; exit 1; }
docker info >/dev/null
run_ros() {
  "${ET3[@]}" exec -T et3 bash -lc 'set -e; source /opt/ros/noetic/setup.bash; source /work/et3_ws/devel/setup.bash; exec "$@"' et3-live "$@"
}
stop_pipeline() {
  if [[ -n "$("${ET3[@]}" ps --status running -q et3)" ]]; then
    "${ET3[@]}" exec -T et3 python3 /work/et3_ws/scripts/stop_pipeline.py
  fi
}
if [[ "$action" == stop ]]; then
  stop_pipeline
  echo '本工程处理链路已停止；驱动保留。'
  exit 0
fi
if [[ "$action" == status ]]; then
  "${DRIVER[@]}" ps
  "${ET3[@]}" ps
  run_ros python3 /work/et3_ws/scripts/live_check.py raw --timeout 8
  run_ros python3 /work/et3_ws/scripts/live_check.py pipeline --timeout 8
  exit 0
fi
# 先检查桌面前置条件，避免启动到最后才发现无法打开窗口。
if [[ "$rviz" == true ]]; then
  if [[ -z "${DISPLAY:-}" ]] || ! command -v xauth >/dev/null; then
    echo '桌面环境不可用；无窗口启动请加 --headless。' >&2
    exit 1
  fi
fi
# 先结束旧链路：旧 roslaunch 可能同时拥有 Master，后面必须重新检查驱动注册。
stop_pipeline
if [[ "$build" == true ]]; then
  echo '[1/4] 容器内增量编译……（日志 .logs/live/build.log）'
  if ! "$ROOT/scripts/container.sh" build >"$ROOT/.logs/live/build.log" 2>&1; then
    tail -60 "$ROOT/.logs/live/build.log"; exit 1
  fi
else
  "${ET3[@]}" up -d et3
fi
if [[ "$rviz" == true ]]; then
  auth=$(mktemp "$ROOT/.logs/live/xauth.XXXXXX")
  trap 'rm -f -- "$auth"' EXIT
  chmod 600 "$auth"
  xauth nlist "$DISPLAY" | sed 's/^..../ffff/' | xauth -f "$auth" nmerge -
  [[ -s "$auth" ]] || { echo '未取得 X11 授权；请从桌面终端运行或加 --headless。' >&2; exit 1; }
  "${ET3[@]}" cp "$auth" et3:/tmp/et3.xauthority
  rm -f -- "$auth"
fi
echo '[2/4] 检查驱动与真实点云……'
if [[ -z "$("${DRIVER[@]}" ps --status running -q radar)" ]]; then
  # 沿用原工程已有的网卡/VPN 直连设置流程，必要时由该脚本请求 sudo。
  "$RADAR_ROOT/radar.sh" up
fi
# 容器 healthy 并不保证在当前 Master 注册；旧 Master 重建后须重新启动驱动。
if ! "${ET3[@]}" exec -T et3 python3 -c '
import socket,xmlrpc.client
socket.setdefaulttimeout(2)
try:
    code,_,state=xmlrpc.client.ServerProxy("http://127.0.0.1:11321").getSystemState("/et3_start")
    ok=code==1 and any(t=="/ws_points_raw" and "/scan_frame" in ns for t,ns in state[0])
except Exception:
    ok=False
raise SystemExit(0 if ok else 1)
'; then
  echo '驱动未注册到当前 Master，重启驱动以恢复连接。'
  "${DRIVER[@]}" restart radar
fi
if ! run_ros python3 /work/et3_ws/scripts/live_check.py raw --timeout 20; then
  echo "没有真实点云，未启动处理链路。排查命令：$RADAR_ROOT/radar.sh logs" >&2
  exit 1
fi
echo '[3/4] 启动处理链路；前 4 秒采集背景，请保持目标区尽量空置。'
"${ET3[@]}" exec -d et3 bash -lc 'set -e; source /opt/ros/noetic/setup.bash; source /work/et3_ws/devel/setup.bash; exec roslaunch --port=11321 et3_localization radar.launch "rviz:=$1" > /work/et3_ws/.logs/live/launch.log 2>&1' et3-launch "$rviz"
echo '[4/4] 等待背景固定、双频前景与跟踪输出……'
if ! run_ros python3 /work/et3_ws/scripts/live_check.py pipeline --timeout 30; then
  tail -60 "$ROOT/.logs/live/launch.log"
  echo '链路检查未通过，日志保留在 .logs/live/launch.log。' >&2
  exit 1
fi
echo "启动成功。日志：$ROOT/.logs/live/launch.log"
echo "停止处理：$ROOT/start.sh stop；重新采集背景：$ROOT/start.sh restart --no-build"
