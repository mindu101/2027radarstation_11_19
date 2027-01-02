#!/usr/bin/env bash
# 来源：复用 radar_docker 的驱动与网络脚本，编排本工程实机启动和就绪检查。
# 实机一键启动。复用原驱动；所有 ROS 命令、编译与检查仍在 Noetic 容器内执行。
set -euo pipefail
ROOT=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
# 由全局 et3.yaml 的 fusion.input_mode 选择链路：camera_radio 走相机+无线电，不启动雷达。
PIPELINE_MODE=$(/usr/bin/python3 -c 'import sys,yaml
try:
    print((yaml.safe_load(open(sys.argv[1])) or {}).get("fusion", {}).get("input_mode", "camera_lidar"))
except Exception:
    print("camera_lidar")' "$ROOT/src/lidar/localization/config/et3.yaml")
if [[ "$PIPELINE_MODE" == "camera_radio" ]]; then
  exec "$ROOT/scripts/start-camera-radio.sh" "$@"
fi
RADAR_ROOT=${ET3_RADAR_DOCKER:-/home/mindu/radar/radar_docker}
export LOCAL_UID=$(id -u) LOCAL_GID=$(id -g)
export ET3_ROS_MASTER_URI=http://127.0.0.1:11321
ET3=(docker compose -f "$ROOT/docker/compose.yaml")
# 接收口和上报口可以独立挂载；只有两者都设置时才检查是否指向同一设备。
if [[ -n "${ET3_RADIO_TTY:-}" && -n "${ET3_REFEREE_TTY:-}"       && "${ET3_RADIO_TTY}" -ef "${ET3_REFEREE_TTY}" ]]; then
  echo '无线电接收与裁判上报需要两个不同的串口。' >&2
  exit 2
fi
if [[ -n "${ET3_RADIO_TTY:-}" ]]; then
  ET3+=(-f "$ROOT/docker/serial-radio.compose.yaml")
fi
if [[ -n "${ET3_REFEREE_TTY:-}" ]]; then
  ET3+=(-f "$ROOT/docker/serial-referee.compose.yaml")
fi
DRIVER=(docker compose --project-directory "$RADAR_ROOT" -f "$RADAR_ROOT/compose.yaml")
action=start
rviz=true
use_camera=true
build=true
# 无串口实验室：不设置任何 TTY 变量时，不启动无线电/裁判节点。
radio_receiver=false
referee_report=false
if [[ -n "${ET3_RADIO_TTY:-}" ]]; then radio_receiver=true; fi
if [[ -n "${ET3_REFEREE_TTY:-}" ]]; then referee_report=true; fi
for arg in "$@"; do
  case "$arg" in
    start|restart|stop|status) action=$arg ;;
    --no-camera) use_camera=false ;;
    --headless) rviz=false ;;
    --no-build) build=false ;;
    -h|--help)
      echo "用法：$0 [start|restart|stop|status] [--headless] [--no-build] [--no-camera]"
      echo '默认：增量编译、确保真实点云、重启本工程处理链路、采集背景、打开 RViz 和 Qt 监控界面。'
      echo 'stop 停止本工程处理节点和监控界面；雷达驱动及其 Master 保留。'
      exit 0 ;;
    *) echo "未知参数：$arg" >&2; exit 2 ;;
  esac
done
mkdir -p "$ROOT/.logs/live"
exec 9>"$ROOT/.logs/live/start.lock"
flock -n 9 || { echo '另一个启动/停止操作正在执行。' >&2; exit 1; }
docker info >/dev/null
# 外层 timeout 同时覆盖 rospy.init_node 等待 Master 的阶段，防止设备/ROS 故障时一直卡住。
run_ros() {
  "${ET3[@]}" exec -T et3 bash -lc '
    set -e
    source /opt/ros/noetic/setup.bash
    source /work/et3_ws/devel/setup.bash
    exec "$@"
  ' et3-live "$@"
}
stop_pipeline() {
  "$ROOT/scripts/camera-dashboard.sh" stop
  "$ROOT/scripts/camera-pipeline.sh" stop || true
  "${ET3[@]}" stop camera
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
  "$ROOT/scripts/camera-pipeline.sh" status || true
  "$ROOT/scripts/camera-dashboard.sh" status || true
  if [[ -n "$("${ET3[@]}" ps --status running -q camera)" ]]; then
    run_ros timeout --signal=INT 15s python3 /work/et3_ws/scripts/live_check.py camera --timeout 8
  fi
  run_ros timeout --signal=INT 15s python3 /work/et3_ws/scripts/live_check.py raw --timeout 8
  run_ros timeout --signal=INT 15s python3 /work/et3_ws/scripts/live_check.py pipeline --timeout 8
  exit 0
fi
# 先检查桌面前置条件，避免启动到最后才发现无法打开窗口。
if [[ "$rviz" == true ]]; then
  if [[ -z "${DISPLAY:-}" ]] || ! command -v xauth >/dev/null; then
    echo '桌面环境不可用；无窗口启动请加 --headless。' >&2
    exit 1
  fi
fi
# 重新插线后网卡可能丢失 IPv4，VPN 也可能重新接管路由；不能只检查容器是否运行。
network_config=$(python3 "$RADAR_ROOT/scripts/radar-network.py" config)
mapfile -t network_values <<< "$network_config"
network_interface=${network_values[0]}
host_cidr=${network_values[1]}
lidar_ip=${network_values[2]}
if ip link show dev "$network_interface" 2>/dev/null | grep -q '<[^>]*NO-CARRIER'; then
  echo "雷达网口 $network_interface 未检测到物理链路。请检查 ET3 供电和网线（$lidar_ip）。" >&2
  exit 1
fi
lidar_route=$(ip route get "$lidar_ip" 2>/dev/null || true)
interface_addresses=$(ip -o -4 address show dev "$network_interface" 2>/dev/null || true)
host_ip=${host_cidr%/*}
if [[ " $interface_addresses " != *" $host_cidr "* ||
      " $lidar_route " != *" dev $network_interface "* ||
      " $lidar_route " != *" src $host_ip "* ]]; then
  echo '[网络] 恢复雷达专用网卡地址与直连路由；原网络脚本可能要求输入 sudo 密码。'
  "$ROOT/scripts/radar-driver.sh" net-up
fi
# 先结束旧链路：旧 roslaunch 可能同时拥有 Master，后面必须重新检查驱动注册。
stop_pipeline
if [[ "$build" == true ]]; then
  echo '[1/4] 容器内增量编译……（日志 .logs/live/build.log）'
  if ! "$ROOT/scripts/container.sh" build >"$ROOT/.logs/live/build.log" 2>&1; then
    tail -60 "$ROOT/.logs/live/build.log"
    exit 1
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
  "$ROOT/scripts/radar-driver.sh" up
fi
# 容器 healthy 并不保证在当前 Master 注册；旧 Master 重建后须重新启动驱动。
if ! "${ET3[@]}" exec -T et3 python3 -c '
import socket
import xmlrpc.client
socket.setdefaulttimeout(2)
try:
    master = xmlrpc.client.ServerProxy("http://127.0.0.1:11321")
    status_code, _, system_state = master.getSystemState("/et3_start")
    driver_registered = status_code == 1 and any(
        topic == "/ws_points_raw" and "/scan_frame" in node_names
        for topic, node_names in system_state[0]
    )
except Exception:
    driver_registered = False
raise SystemExit(0 if driver_registered else 1)
'; then
  echo '驱动未注册到当前 Master，重启驱动以恢复连接。'
  "${DRIVER[@]}" restart radar
fi
if ! run_ros timeout --signal=INT 30s python3 /work/et3_ws/scripts/live_check.py raw --timeout 20; then
  echo "没有真实点云，未启动处理链路。排查命令：$RADAR_ROOT/radar.sh logs" >&2
  exit 1
fi
echo '[3/4] 启动处理链路；背景来源见 et3.yaml 的 localization.background_source（live 模式请保持目标区空置）。'
"${ET3[@]}" exec -d et3 bash -lc '
  set -e
  source /opt/ros/noetic/setup.bash
  source /work/et3_ws/devel/setup.bash
  exec roslaunch --port=11321 et3_localization radar.launch "rviz:=$1" \
    "radio_receiver:=$2" "referee_report:=$3" "camera_bridge:=$4" \
    > /work/et3_ws/.logs/live/launch.log 2>&1
' et3-launch "$rviz" "$radio_receiver" "$referee_report" "$use_camera"
echo '[4/4] 等待背景固定、双频前景与跟踪输出……'
if ! run_ros timeout --signal=INT 45s python3 /work/et3_ws/scripts/live_check.py pipeline --timeout 30; then
  tail -60 "$ROOT/.logs/live/launch.log"
  echo '链路检查未通过，日志保留在 .logs/live/launch.log。' >&2
  exit 1
fi

# GICP 已对齐。自动把当前站位写回 GICP 初值和固定相机 profile，避免手动改 YAML。
station_pose_file="$ROOT/.logs/live/station_pose.json"
echo '[sync] 自动同步雷达站位到 GICP 初值和相机外参……'
if run_ros timeout --signal=INT 15s python3 /work/et3_ws/scripts/station_pose.py --timeout 8 > "$station_pose_file" 2>/dev/null; then
  if ! /usr/bin/python3 "$ROOT/scripts/station_config.py" --pose-file "$station_pose_file"; then
    echo '[sync] 警告：站位同步失败，沿用现有 GICP 初值和相机外参。' >&2
  fi
else
  echo '[sync] 警告：读取 /radar/extrinsics 失败，沿用现有配置。' >&2
fi

if [[ "$use_camera" == true ]]; then
  # 相机检测在宿主机运行：容器里没有 OpenCV/CUDA/TensorRT，桥节点在容器内读取结果文件。
  "$ROOT/scripts/camera-pipeline.sh" start
  echo '[camera] 检查容器相机桥是否发布观测……'
  if ! run_ros timeout --signal=INT 10s rostopic echo -n1 /radar/camera/observations >/dev/null; then
    echo '相机检测已启动，但 /radar/camera/observations 没有消息；检查 camera_bridge 日志。' >&2
    exit 1
  fi
fi
if [[ "$rviz" == true ]]; then
  echo '[dashboard] 打开 Qt 监控界面……'
  if ! ET3_DASHBOARD_CAMERA="$use_camera" "$ROOT/scripts/camera-dashboard.sh" start; then
    echo '处理链路已启动，但 Qt 监控界面启动失败；可单独运行 ./scripts/camera-dashboard.sh start 重试。' >&2
    exit 1
  fi
fi
echo "启动成功。日志：$ROOT/.logs/live/launch.log"
echo "停止处理：$ROOT/start.sh stop；重新采集背景：$ROOT/start.sh restart --no-build"
