#!/usr/bin/env bash
# ET3 相机 + 融合 Qt 监控界面启动器（容器内运行，使用宿主 X11）。
# 前置：相机/融合链路已启动（./scripts/start-camera-radio.sh 或 ./start.sh）。
set -euo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
ET3=(docker compose -f "$root/docker/compose.yaml")
log_dir="$root/.logs/live"
mkdir -p "$log_dir"

action="${1:-start}"
case "$action" in
  start) ;;
  stop)
    "${ET3[@]}" exec -T et3 bash -lc \
      'pkill -f "[p]ython3 /work/et3_ws/scripts/camera_dashboard.py" || true' 2>/dev/null || true
    echo '[dashboard] 已停止'
    exit 0 ;;
  status)
    "${ET3[@]}" exec -T et3 bash -lc \
      'pgrep -af "[p]ython3 /work/et3_ws/scripts/camera_dashboard.py" || echo "[dashboard] 未运行"'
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
if [[ -z "$("${ET3[@]}" ps --status running -q et3 2>/dev/null)" ]]; then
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
rm -f -- "$auth"
trap - EXIT

"${ET3[@]}" exec -d \
  -e "DISPLAY=$DISPLAY" \
  -e XAUTHORITY=/tmp/et3.xauthority \
  -e QT_X11_NO_MITSHM=1 \
  et3 bash -lc '
    source /opt/ros/noetic/setup.bash
    source /work/et3_ws/devel/setup.bash
    exec python3 /work/et3_ws/scripts/camera_dashboard.py \
      >/work/et3_ws/.logs/live/camera_dashboard.log 2>&1
  ' >/dev/null 2>&1

echo "[dashboard] 已启动；日志：$log_dir/camera_dashboard.log"
echo '[dashboard] 停止：./scripts/camera-dashboard.sh stop'
