#!/usr/bin/env bash
# ET3 LiDAR mapping launcher (standalone; does not modify the project nodes).
#
# Compiles and starts scripts/lidar_capture_mapper.cpp inside the et3
# container, then opens the English PyQt5 front end. The mapper uses the same
# radar driver / raw cloud as the project, aligns scans with incremental GICP
# while the LiDAR moves, and drops moving people with a min_hits + time-span
# filter. The final map is saved to PCD for localization.gicp_map_pcd.
set -euo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
export LOCAL_UID=$(id -u) LOCAL_GID=$(id -g)
ET3=(docker compose -f "$root/docker/compose.yaml")
RADAR_ROOT=${ET3_RADAR_DOCKER:-/home/mindu/radar/radar_docker}
log_dir="$root/.logs/live"
mkdir -p "$log_dir"

usage() {
  cat <<'HELP'
Usage: ./scripts/lidar-capture.sh [start|stop|status|check|check-mapper] [options]

  start          Compile/start the mapper and open the mapping window (default).
  stop           Stop the mapping window and the mapper (the map is not saved).
  status         Show the GUI/mapper processes and mapper status.
  check          Check that the raw LiDAR cloud is available.
  check-mapper   Wait for the mapper status topic.

Options:
  --topic TOPIC           Raw LiDAR topic (default /ws_points_raw)
  --out-dir DIR           PCD/YAML/PNG directory (default .logs/lidar_capture)
  --min-hits N            Voxel must be hit in N frames (default 3)
  --min-span SEC          Voxel must be observed over SEC seconds (default 1.5)
  --map-voxel M           Map voxel size in meters (default 0.06)
  --match-voxel M         GICP target voxel size (default 0.2)
  --source-voxel M        GICP source voxel size (default 0.15)
  --min-range M           Minimum range (default 0.5)
  --max-range M           Maximum range (default 30)
  --fitness-threshold F   GICP fitness threshold (default 0.15)
  --carve                 Enable free-space carving (advanced; off by default)
  --no-driver             Do not auto-start the radar driver
  --skip-check            Do not wait for the raw cloud before starting
  --no-gui                Start only the mapper (no X11, no mapping window)
  --start-enabled         Start the mapper enabled (default: paused)
  --pose-log PATH         Write map<-ws_scan poses as a wall-time CSV
  --calibration-mode     Use slow-motion registration limits for hand-eye capture
  --driver-root DIR       Radar driver project (default /home/mindu/radar/radar_docker)
  -h, --help              Show this help

Examples:
  ./scripts/lidar-capture.sh
  ./scripts/lidar-capture.sh --min-hits 4 --min-span 2.0
  ./scripts/lidar-capture.sh --topic /ws_points_raw --out-dir .logs/lidar_capture
HELP
}

action=start
if [[ $# -gt 0 ]]; then
  case "$1" in
    start|stop|status|check|check-mapper) action=$1; shift ;;
    help) usage; exit 0 ;;
  esac
fi

topic=/ws_points_raw
out_dir="$root/.logs/lidar_capture"
min_hits=3
min_span=1.5
map_voxel=0.06
match_voxel=0.2
source_voxel=0.15
min_range=0.5
max_range=30.0
fitness_threshold=0.15
carve=0
no_driver=0
skip_check=0
no_gui=0
start_enabled=0
pose_log=""
calibration_mode=false

while [[ $# -gt 0 ]]; do
  case "$1" in
    --topic) [[ $# -ge 2 ]] || { echo '--topic needs a value' >&2; exit 2; }; topic=$2; shift 2 ;;
    --out-dir) [[ $# -ge 2 ]] || { echo '--out-dir needs a value' >&2; exit 2; }; out_dir=$2; shift 2 ;;
    --min-hits) [[ $# -ge 2 ]] || { echo '--min-hits needs a value' >&2; exit 2; }; min_hits=$2; shift 2 ;;
    --min-span) [[ $# -ge 2 ]] || { echo '--min-span needs a value' >&2; exit 2; }; min_span=$2; shift 2 ;;
    --map-voxel) [[ $# -ge 2 ]] || { echo '--map-voxel needs a value' >&2; exit 2; }; map_voxel=$2; shift 2 ;;
    --match-voxel) [[ $# -ge 2 ]] || { echo '--match-voxel needs a value' >&2; exit 2; }; match_voxel=$2; shift 2 ;;
    --source-voxel) [[ $# -ge 2 ]] || { echo '--source-voxel needs a value' >&2; exit 2; }; source_voxel=$2; shift 2 ;;
    --min-range) [[ $# -ge 2 ]] || { echo '--min-range needs a value' >&2; exit 2; }; min_range=$2; shift 2 ;;
    --max-range) [[ $# -ge 2 ]] || { echo '--max-range needs a value' >&2; exit 2; }; max_range=$2; shift 2 ;;
    --fitness-threshold) [[ $# -ge 2 ]] || { echo '--fitness-threshold needs a value' >&2; exit 2; }; fitness_threshold=$2; shift 2 ;;
    --carve) carve=1; shift ;;
    --no-driver) no_driver=1; shift ;;
    --skip-check) skip_check=1; shift ;;
    --no-gui) no_gui=1; shift ;;
    --start-enabled) start_enabled=1; shift ;;
    --pose-log) [[ $# -ge 2 ]] || { echo '--pose-log needs a value' >&2; exit 2; }; pose_log=$2; shift 2 ;;
    --calibration-mode) calibration_mode=true; shift ;;
    --driver-root) [[ $# -ge 2 ]] || { echo '--driver-root needs a directory' >&2; exit 2; }; RADAR_ROOT=$2; shift 2 ;;
    -h|--help) usage; exit 0 ;;
    *) echo "Unknown option: $1" >&2; usage >&2; exit 2 ;;
  esac
done

container_running() {
  [[ -n "$("${ET3[@]}" ps --status running -q et3 2>/dev/null)" ]]
}

ensure_container() {
  if ! container_running; then
    echo '[lidar-capture] Starting the et3 container...'
    "${ET3[@]}" up -d et3
  fi
}

check_points() {
  local check_timeout=$1
  shift || true
  local -a command=(python3 /work/et3_ws/scripts/lidar_capture.py
                    --check --topic "$topic" --timeout "$check_timeout")
  "${ET3[@]}" exec -T et3 bash -lc '
      source /opt/ros/noetic/setup.bash
      if [[ -f /work/et3_ws/devel/setup.bash ]]; then source /work/et3_ws/devel/setup.bash; fi
      exec timeout --signal=INT "$1"s "${@:2}"
    ' et3-lidar-check $((check_timeout + 8)) "${command[@]}"
}

check_mapper() {
  local check_timeout=$1
  "${ET3[@]}" exec -T et3 bash -lc '
      source /opt/ros/noetic/setup.bash
      if [[ -f /work/et3_ws/devel/setup.bash ]]; then source /work/et3_ws/devel/setup.bash; fi
      exec timeout --signal=INT "$1"s python3 /work/et3_ws/scripts/lidar_capture.py \
        --check-mapper --timeout "$2"
    ' et3-lidar-mapper-check $((check_timeout + 5)) "$check_timeout"
}

start_driver() {
  local script="$RADAR_ROOT/radar.sh"
  if [[ ! -x "$script" ]]; then
    echo "[lidar-capture] Radar driver script not found: $script" >&2
    echo 'Use --driver-root or start the driver manually.' >&2
    return 1
  fi
  echo "[lidar-capture] No cloud; starting the radar driver: $script up"
  echo '[lidar-capture] The driver may ask for sudo to restore the LiDAR network.'
  if ! ET3_RADAR_DOCKER="$RADAR_ROOT" "$root/scripts/radar-driver.sh" up; then
    echo '[lidar-capture] Radar driver start failed.' >&2
    echo "  (cd '$RADAR_ROOT' && ./radar.sh up)" >&2
    return 1
  fi
}

mapper_running() {
  "${ET3[@]}" exec -T et3 pgrep -f "[l]idar_capture_mapper" >/dev/null 2>&1
}

gui_running() {
  "${ET3[@]}" exec -T et3 pgrep -f "[p]ython3 /work/et3_ws/scripts/lidar_capture.py" >/dev/null 2>&1
}

case "$action" in
  stop)
    "${ET3[@]}" exec -T et3 bash -lc \
      'pkill -f "[p]ython3 /work/et3_ws/scripts/lidar_capture.py" || true;
       pkill -f "[l]idar_capture_mapper" || true' 2>/dev/null || true
    echo '[lidar-capture] Stopped (unsaved maps are lost).'
    exit 0 ;;
  status)
    "${ET3[@]}" exec -T et3 bash -lc \
      'pgrep -af "[l]idar_capture_mapper" || echo "[lidar-capture] mapper not running";
       pgrep -af "[p]ython3 /work/et3_ws/scripts/lidar_capture.py" || echo "[lidar-capture] GUI not running"' \
      2>/dev/null || echo '[lidar-capture] et3 container is not running'
    if container_running; then
      if mapper_running; then check_mapper 3 || true; fi
      if [[ -d "$RADAR_ROOT" ]]; then
        echo '[lidar-capture] Radar driver:'
        docker compose --project-directory "$RADAR_ROOT" -f "$RADAR_ROOT/compose.yaml" \
          ps --format '{{.Name}}\t{{.Status}}' 2>/dev/null || true
      fi
    fi
    exit 0 ;;
  check)
    ensure_container
    check_points 8
    exit $? ;;
  check-mapper)
    ensure_container
    check_mapper 8
    exit $? ;;
  start) ;;
  *) usage; exit 2 ;;
esac

if [[ "$no_gui" == 0 ]]; then
  if [[ -z "${DISPLAY:-}" ]]; then
    echo 'DISPLAY is not set; run this from a desktop terminal.' >&2
    exit 1
  fi
  if ! command -v xauth >/dev/null; then
    echo 'xauth is required to pass X11 into the container.' >&2
    exit 1
  fi
fi

ensure_container

if gui_running; then
  echo '[lidar-capture] The mapping window is already running; use ./scripts/lidar-capture.sh stop first.' >&2
  exit 1
fi
mapper_already_running=0
if mapper_running; then
  if [[ "$no_gui" == 1 ]]; then
    echo '[lidar-capture] A mapper is already running; stop it before starting a new one.' >&2
    exit 1
  fi
  mapper_already_running=1
  echo '[lidar-capture] Mapper is already running; reusing it (new mapper options are ignored).'
fi

if [[ "$mapper_already_running" == 0 && "$skip_check" == 0 ]]; then
  if check_points 8; then
    echo '[lidar-capture] Raw cloud is ready.'
  else
    if [[ "$no_driver" == 1 ]]; then
      echo '[lidar-capture] No cloud; skipping driver start because of --no-driver.' >&2
      echo "Start it first: (cd '$RADAR_ROOT' && ./radar.sh up)" >&2
      exit 1
    fi
    start_driver || exit 1
    if ! check_points 12; then
      echo '[lidar-capture] Driver is up but no cloud is available; not starting the mapper.' >&2
      echo "Diagnose: (cd '$RADAR_ROOT' && ./radar.sh hz) or ./radar.sh logs" >&2
      exit 1
    fi
  fi
fi

# Host output path -> container path for the mapper.
host_out_dir="$out_dir"
if [[ "$host_out_dir" != /* ]]; then
  host_out_dir="$root/${host_out_dir#./}"
fi
if [[ "$host_out_dir" != "$root" && "$host_out_dir" != "$root"/* \
      && "$host_out_dir" != /work/et3_ws && "$host_out_dir" != /work/et3_ws/* ]]; then
  echo "[lidar-capture] --out-dir must be inside the project (mounted as /work/et3_ws)." >&2
  echo "[lidar-capture] Using $root/.logs/lidar_capture instead." >&2
  host_out_dir="$root/.logs/lidar_capture"
fi
case "$host_out_dir" in
  "$root") container_out_dir=/work/et3_ws ;;
  "$root"/*) container_out_dir="/work/et3_ws/${host_out_dir#"$root"/}" ;;
  *) container_out_dir="$host_out_dir" ;;
esac

pose_log_arg=""
if [[ -n "$pose_log" ]]; then
  host_pose_log="$pose_log"
  if [[ "$host_pose_log" != /* ]]; then
    host_pose_log="$root/${host_pose_log#./}"
  fi
  if [[ "$host_pose_log" != "$root" && "$host_pose_log" != "$root"/* \
        && "$host_pose_log" != /work/et3_ws && "$host_pose_log" != /work/et3_ws/* ]]; then
    echo '[lidar-capture] --pose-log must be inside the project (mounted as /work/et3_ws).' >&2
    exit 2
  fi
  case "$host_pose_log" in
    "$root") container_pose_log=/work/et3_ws ;;
    "$root"/*) container_pose_log="/work/et3_ws/${host_pose_log#"$root"/}" ;;
    *) container_pose_log="$host_pose_log" ;;
  esac
  mkdir -p "$(dirname "$host_pose_log")"
  pose_log_arg="_pose_log:=$container_pose_log"
fi

mapper_src="/work/et3_ws/scripts/lidar_capture_mapper.cpp"
mapper_bin_container="/work/et3_ws/.logs/lidar_capture/lidar_capture_mapper"
mapper_bin_host="$root/.logs/lidar_capture/lidar_capture_mapper"
mapper_src_host="$root/scripts/lidar_capture_mapper.cpp"
build_log="$log_dir/lidar_capture_mapper_build.log"
mkdir -p "$root/.logs/lidar_capture"

if [[ "$mapper_already_running" == 0 && ( ! -x "$mapper_bin_host" || "$mapper_src_host" -nt "$mapper_bin_host" ) ]]; then
  echo "[lidar-capture] Compiling the mapper (log: $build_log)..."
  if ! "${ET3[@]}" exec -T et3 bash -lc "
      set -e
      source /opt/ros/noetic/setup.bash
      g++ -O2 -std=c++14 -pthread \$(pkg-config --cflags roscpp) \
        -I/usr/include/pcl-1.10 -I/usr/include/eigen3 \
        '$mapper_src' -o '$mapper_bin_container' \
        \$(pkg-config --libs roscpp) \
        -lpcl_registration -lpcl_common -lpcl_kdtree -lpcl_search \
        -lpcl_io -lpcl_filters -lboost_filesystem -lboost_system
    " >"$build_log" 2>&1; then
    echo '[lidar-capture] Mapper compilation failed:' >&2
    tail -40 "$build_log" >&2 || true
    exit 1
  fi
fi

if [[ "$no_gui" == 0 ]]; then
  # Same temporary Xauthority approach as camera-dashboard.sh.
  auth=$(mktemp "$log_dir/xauth.XXXXXX")
  trap 'rm -f -- "$auth"' EXIT
  chmod 600 "$auth"
  xauth nlist "$DISPLAY" | sed 's/^..../ffff/' | xauth -f "$auth" nmerge -
  [[ -s "$auth" ]] || { echo 'Could not obtain X11 authorization.' >&2; exit 1; }
  "${ET3[@]}" cp "$auth" et3:/tmp/et3.xauthority >/dev/null
  rm -f -- "$auth"
  trap - EXIT
fi

host_tz=${TZ:-}
if [[ -z "$host_tz" && -r /etc/timezone ]]; then
  IFS= read -r host_tz < /etc/timezone || true
fi

carve_flag=false
if [[ "$carve" == 1 ]]; then carve_flag=true; fi
start_enabled_flag=false
if [[ "$start_enabled" == 1 ]]; then start_enabled_flag=true; fi

mapper_args="_input_topic:=$topic _save_dir:=$container_out_dir _min_hits:=$min_hits _min_span_seconds:=$min_span _map_voxel:=$map_voxel _match_voxel:=$match_voxel _source_voxel:=$source_voxel _min_range:=$min_range _max_range:=$max_range _fitness_threshold:=$fitness_threshold _carve_enabled:=$carve_flag _start_enabled:=$start_enabled_flag _calibration_mode:=$calibration_mode $pose_log_arg"

if [[ "$mapper_already_running" == 0 ]]; then
  echo '[lidar-capture] Starting the GICP mapper...'
  "${ET3[@]}" exec -d \
    -e "TZ=${host_tz:-UTC}" \
    et3 bash -lc "
      source /opt/ros/noetic/setup.bash
      if [[ -f /work/et3_ws/devel/setup.bash ]]; then source /work/et3_ws/devel/setup.bash; fi
      exec $mapper_bin_container $mapper_args \
        >/work/et3_ws/.logs/live/lidar_capture_mapper.log 2>&1
    " >/dev/null 2>&1

  if ! check_mapper 8; then
    echo '[lidar-capture] Mapper did not come up; log:' >&2
    tail -40 "$log_dir/lidar_capture_mapper.log" >&2 || true
    "${ET3[@]}" exec -T et3 bash -lc 'pkill -f "[l]idar_capture_mapper" || true' 2>/dev/null || true
    exit 1
  fi
fi

if [[ "$no_gui" == 1 ]]; then
  echo "[lidar-capture] Mapper is running (no GUI); log: $log_dir/lidar_capture_mapper.log"
  if [[ -n "$pose_log" ]]; then
    echo "[lidar-capture] Pose log: $host_pose_log"
  fi
  echo '[lidar-capture] Stop: ./scripts/lidar-capture.sh stop'
  exit 0
fi

py_args=(--topic "$topic" --out-dir "$host_out_dir" --host-root "$root")
printf -v quoted '%q ' "${py_args[@]}"

gui_env=(-e "DISPLAY=$DISPLAY" -e XAUTHORITY=/tmp/et3.xauthority
         -e QT_X11_NO_MITSHM=1 -e "TZ=${host_tz:-UTC}")
if [[ -n "${QT_QPA_PLATFORM:-}" ]]; then
  gui_env+=(-e "QT_QPA_PLATFORM=$QT_QPA_PLATFORM")
fi

echo '[lidar-capture] Opening the mapping window...'
"${ET3[@]}" exec -d \
  "${gui_env[@]}" \
  et3 bash -lc "
    source /opt/ros/noetic/setup.bash
    if [[ -f /work/et3_ws/devel/setup.bash ]]; then source /work/et3_ws/devel/setup.bash; fi
    exec python3 /work/et3_ws/scripts/lidar_capture.py $quoted \
      >/work/et3_ws/.logs/live/lidar_capture.log 2>&1
  " >/dev/null 2>&1

sleep 1
if ! gui_running; then
  echo '[lidar-capture] Mapping window failed to start; log:' >&2
  tail -40 "$log_dir/lidar_capture.log" >&2 || true
  exit 1
fi

echo "[lidar-capture] Mapping window is up; log: $log_dir/lidar_capture.log"
echo "[lidar-capture] Mapper log: $log_dir/lidar_capture_mapper.log"
echo "[lidar-capture] Output (host): $host_out_dir"
echo '[lidar-capture] Press "Start mapping", move the LiDAR slowly, then "Save map PCD".'
echo '[lidar-capture] Stop: ./scripts/lidar-capture.sh stop'
