#!/usr/bin/env bash
# ET3 相机 + 融合 Qt 监控界面启动器（容器内运行，使用宿主 X11）。
# 前置：相机/融合链路已启动（./scripts/start-camera-radio.sh 或 ./start.sh）。
set -euo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
ET3=(docker compose -f "$root/docker/compose.yaml")
log_dir="$root/.logs/live"
log="$log_dir/camera_dashboard.log"
mkdir -p "$log_dir"
pattern='[p]ython3 /work/et3_ws/scripts/camera_dashboard.py'

container_running() {
  [[ -n "$("${ET3[@]}" ps --status running -q et3)" ]]
}

dashboard_running() {
  "${ET3[@]}" exec -T et3 pgrep -f "$pattern" >/dev/null
}

stop_dashboard() {
  if container_running && dashboard_running; then
    "${ET3[@]}" exec -T et3 pkill -f "$pattern" || true
    for ((i=0; i<20; i++)); do
      if ! dashboard_running; then return 0; fi
      sleep 0.25
    done
    echo '[dashboard] 旧监控界面未退出。' >&2
    return 1
  fi
}

action="${1:-start}"
case "$action" in
  start) ;;
  stop)
    stop_dashboard
    echo '[dashboard] 已停止'
    exit 0 ;;
  status)
    if container_running && dashboard_running; then
      echo '[dashboard] 正在运行'
    else
      echo '[dashboard] 未运行'
    fi
    exit 0 ;;
  -h|--help)
    echo "用法：$0 [start|stop|status]"
    exit 0 ;;
  *)
    echo "未知参数：$action" >&2
    exit 2 ;;
esac

if [[ -z "${DISPLAY:-}" ]]; then
  echo '没有 DISPLAY；请在桌面终端运行。' >&2
  exit 1
fi
if ! command -v xauth >/dev/null; then
  echo '缺少 xauth，无法向容器传递 X11 授权。' >&2
  exit 1
fi
if ! container_running; then
  echo '[dashboard] 启动 et3 容器……'
  "${ET3[@]}" up -d et3
fi

# 与 start-camera-radio.sh 相同的方式生成临时 Xauthority，避免使用宿主 ~/.Xauthority。
auth=$(mktemp "$log_dir/xauth.XXXXXX")
trap 'rm -f -- "$auth"' EXIT
chmod 600 "$auth"
xauth nlist "$DISPLAY" | sed 's/^..../ffff/' | xauth -f "$auth" nmerge -
[[ -s "$auth" ]] || { echo '未取得 X11 授权。' >&2; exit 1; }
"${ET3[@]}" cp "$auth" et3:/tmp/et3.xauthority >/dev/null

# 重启时重新读取当前配置，并避免产生重复窗口。
stop_dashboard
: > "$log"
"${ET3[@]}" exec -d \
  -e "ET3_DASHBOARD_CAMERA=${ET3_DASHBOARD_CAMERA:-true}" \
  -e "DISPLAY=$DISPLAY" \
  -e XAUTHORITY=/tmp/et3.xauthority \
  -e QT_X11_NO_MITSHM=1 \
  et3 bash -lc '
    set -e
    exec >/work/et3_ws/.logs/live/camera_dashboard.log 2>&1
    source /opt/ros/noetic/setup.bash
    source /work/et3_ws/devel/setup.bash
    exec python3 /work/et3_ws/scripts/camera_dashboard.py
  '

# docker exec -d 成功只表示命令已提交，等待 Qt 窗口创建完成再报告成功。
for ((i=0; i<60; i++)); do
  if grep -Fxq '[dashboard] Qt window ready' "$log" && dashboard_running; then
    echo "[dashboard] 已启动；日志：$log"
    echo '[dashboard] 停止：./scripts/camera-dashboard.sh stop'
    exit 0
  fi
  sleep 0.5
done
echo "[dashboard] Qt 窗口未就绪；日志：$log" >&2
tail -30 "$log" >&2
stop_dashboard || true
exit 1
