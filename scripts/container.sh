#!/usr/bin/env bash
# 来源：沿用本工程的 Docker Compose 服务，封装 Noetic 构建、运行和测试入口。
set -euo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
export LOCAL_UID=$(id -u) LOCAL_GID=$(id -g)
compose=(docker compose -f "$root/docker/compose.yaml")
# 接收口和上报口可以独立挂载；只有两者都设置时才检查是否指向同一设备。
if [[ -n "${ET3_RADIO_TTY:-}" && -n "${ET3_REFEREE_TTY:-}" \
      && "${ET3_RADIO_TTY}" -ef "${ET3_REFEREE_TTY}" ]]; then
  echo '无线电接收与裁判上报需要两个不同的串口。' >&2
  exit 2
fi
if [[ -n "${ET3_RADIO_TTY:-}" ]]; then
  compose+=(-f "$root/docker/serial-radio.compose.yaml")
fi
if [[ -n "${ET3_REFEREE_TTY:-}" ]]; then
  compose+=(-f "$root/docker/serial-referee.compose.yaml")
fi
case "${1:-}" in
  build)
    "${compose[@]}" up -d et3
    "${compose[@]}" exec -T et3 bash -lc '
      set -e
      source /opt/ros/noetic/setup.bash
      source /opt/radar_ws/devel/setup.bash
      cd /work/et3_ws
      catkin_make -j2 -l2 -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
    '
    ;;
  launch)
    shift
    "${compose[@]}" up -d et3
    if [[ " $* " == *" rviz:=true "* ]]; then
      mkdir -p "$root/.logs"
      auth="$root/.logs/et3.xauthority"
      touch "$auth"; chmod 600 "$auth"
      xauth nlist "${DISPLAY:-:0}" | sed 's/^..../ffff/' | xauth -f "$auth" nmerge -
      "${compose[@]}" cp "$auth" et3:/tmp/et3.xauthority
      rm -f -- "$auth"
    fi
    "${compose[@]}" exec -T et3 bash -lc '
      set -e
      source /opt/ros/noetic/setup.bash
      source /opt/radar_ws/devel/setup.bash
      source /work/et3_ws/devel/setup.bash
      master_uri=${ROS_MASTER_URI%/}
      master_port=${master_uri##*:}
      if [[ ! "$master_port" =~ ^[0-9]+$ ]]; then
        master_port=11311
      fi
      exec roslaunch --port="$master_port" et3_localization radar.launch "$@"
    ' et3-launch "$@"
    ;;
  camera)
    "${compose[@]}" up -d camera
    "${compose[@]}" exec -T camera bash -lc '
      source /opt/ros/noetic/setup.bash
      source /work/et3_ws/devel/setup.bash
      exec timeout 25s python3 scripts/live_check.py camera --timeout 20
    '
    ;;
  camera-stop) "${compose[@]}" stop camera ;;
  shell)
    "${compose[@]}" up -d et3
    "${compose[@]}" exec et3 bash -lc '
      set -e
      source /opt/ros/noetic/setup.bash
      source /work/et3_ws/devel/setup.bash
      exec bash --norc
    '
    ;;
  test-serial-live)
    shift
    for device in "${ET3_RADIO_TTY:-}" "${ET3_REFEREE_TTY:-}"; do
      if [[ ! -c "$device" ]]; then
        echo '请用 ET3_RADIO_TTY 和 ET3_REFEREE_TTY 指定两个真实串口；可用 ls -l /dev/serial/by-id/ 查看。' >&2
        exit 2
      fi
      if command -v fuser >/dev/null && fuser -s "$device"; then
        echo "串口正在使用：$device。请先结束占用它的节点。" >&2
        exit 2
      fi
    done
    exec "${compose[@]}" run --rm --no-deps -T et3 bash -lc '
      set -e
      source /opt/ros/noetic/setup.bash
      source /work/et3_ws/devel/setup.bash
      exec python3 /work/et3_ws/tests/serial_live.py "$@"
    ' et3-serial-live "$@"
    ;;
  test|test-serial)
    test_script=tests/integration.py
    if [[ "$1" == test-serial ]]; then test_script=tests/serial_io.py; fi
    "${compose[@]}" up -d et3
    "${compose[@]}" exec -T et3 bash -lc '
      set -e
      source /opt/ros/noetic/setup.bash
      source /work/et3_ws/devel/setup.bash
      cd /work/et3_ws
      exec python3 "$1"
    ' et3-test "$test_script"
    ;;
  stop) "${compose[@]}" stop camera et3 ;;
  *) echo "Usage: $0 {build|launch [rviz:=true ...]|camera|camera-stop|shell|test|test-serial|test-serial-live [--timeout 秒]|stop}"; exit 2 ;;
esac
