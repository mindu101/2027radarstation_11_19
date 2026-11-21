#!/usr/bin/env bash
set -euo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
export LOCAL_UID=$(id -u) LOCAL_GID=$(id -g)
compose=(docker compose -f "$root/docker/compose.yaml")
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
  shell)
    "${compose[@]}" up -d et3
    "${compose[@]}" exec et3 bash -lc '
      set -e
      source /opt/ros/noetic/setup.bash
      source /work/et3_ws/devel/setup.bash
      exec bash --norc
    '
    ;;
  test)
    "${compose[@]}" up -d et3
    "${compose[@]}" exec -T et3 bash -lc '
      set -e
      source /opt/ros/noetic/setup.bash
      source /work/et3_ws/devel/setup.bash
      cd /work/et3_ws
      exec python3 tests/integration.py
    '
    ;;
  stop) "${compose[@]}" stop et3 ;;
  *) echo "Usage: $0 {build|launch [rviz:=true ...]|shell|test|stop}"; exit 2 ;;
esac
