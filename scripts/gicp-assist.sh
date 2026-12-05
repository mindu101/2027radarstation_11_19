#!/usr/bin/env bash
# Standalone, read-only ROS scan capture; writes YAML only on explicit GUI confirmation.
set -euo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
export LOCAL_UID=$(id -u) LOCAL_GID=$(id -g)
export ET3_ROS_MASTER_URI=${ET3_ROS_MASTER_URI:-http://127.0.0.1:11321}
ET3=(docker compose -f "$root/docker/compose.yaml")
log_dir="$root/.logs/live"
work="$root/.logs/gicp_assist"
mkdir -p "$log_dir" "$work"
pattern='[p]ython3 /work/et3_ws/scripts/gicp_assist.py'
running() { [[ -n "$("${ET3[@]}" ps --status running -q et3)" ]]; }
gui_running() { running && "${ET3[@]}" exec -T et3 pgrep -f "$pattern" >/dev/null; }
case "${1:-start}" in
  -h|--help) echo "Usage: $0 [start|status|stop]"; exit 0 ;;
  status) if gui_running; then echo '[gicp-assist] running'; else echo '[gicp-assist] stopped'; fi; exit 0 ;;
  stop) if gui_running; then "${ET3[@]}" exec -T et3 pkill -f "$pattern" || true; fi; exit 0 ;;
  start) ;;
  *) echo "Unknown argument: $1" >&2; exit 2 ;;
esac
[[ -n "${DISPLAY:-}" ]] && command -v xauth >/dev/null || { echo 'Desktop DISPLAY and xauth are required.' >&2; exit 1; }
if ! running; then "${ET3[@]}" up -d et3; fi
if gui_running; then echo '[gicp-assist] window already running'; exit 0; fi
if [[ ! -x "$work/gicp_assist" || "$root/scripts/gicp_assist.cpp" -nt "$work/gicp_assist" ]]; then
  echo '[gicp-assist] Compiling PCL helper...'
  if ! "${ET3[@]}" exec -T et3 bash -lc '
    set -e
    g++ -O2 -std=c++14 -I/usr/include/pcl-1.10 -I/usr/include/eigen3 \
      /work/et3_ws/scripts/gicp_assist.cpp -o /work/et3_ws/.logs/gicp_assist/gicp_assist \
      -lpcl_registration -lpcl_common -lpcl_kdtree -lpcl_search -lpcl_io -lpcl_filters
  ' >"$log_dir/gicp_assist_build.log" 2>&1; then
    tail -40 "$log_dir/gicp_assist_build.log" >&2; exit 1
  fi
fi
auth=$(mktemp "$log_dir/xauth.XXXXXX")
trap 'rm -f -- "$auth"' EXIT
chmod 600 "$auth"
xauth nlist "$DISPLAY" | sed 's/^..../ffff/' | xauth -f "$auth" nmerge -
[[ -s "$auth" ]] || { echo 'Could not obtain X11 authorization.' >&2; exit 1; }
"${ET3[@]}" cp "$auth" et3:/tmp/et3.xauthority >/dev/null
log="$log_dir/gicp_assist.log"
: > "$log"
"${ET3[@]}" exec -d -e "DISPLAY=$DISPLAY" -e XAUTHORITY=/tmp/et3.xauthority -e QT_X11_NO_MITSHM=1 et3 bash -lc '
  set -e
  exec >/work/et3_ws/.logs/live/gicp_assist.log 2>&1
  source /opt/ros/noetic/setup.bash
  source /work/et3_ws/devel/setup.bash
  exec python3 /work/et3_ws/scripts/gicp_assist.py
'
for ((i=0; i<40; i++)); do
  if grep -Fxq '[gicp-assist] window ready' "$log" && gui_running; then
    echo "[gicp-assist] Window ready. Log: $log"; exit 0
  fi
  sleep 0.5
done
tail -30 "$log" >&2
exit 1
