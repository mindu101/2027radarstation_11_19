#!/usr/bin/env bash
# Camera-LiDAR hand-eye calibration entry point.
#
# The mapper is started without the GUI and with a wall-time pose log, then
# the host camera records chessboard poses with solvePnP. After the capture,
# cv2.calibrateHandEye solves X = T_lidar_cam (p_lidar = X * p_cam).
#
# Usage:
#   ./scripts/camera-lidar-calibration.sh capture [options]
#   ./scripts/camera-lidar-calibration.sh solve [options]
#   ./scripts/camera-lidar-calibration.sh apply [options]
#   ./scripts/camera-lidar-calibration.sh status
set -euo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
export LOCAL_UID=$(id -u) LOCAL_GID=$(id -g)
ET3=(docker compose -f "$root/docker/compose.yaml")
calib_dir="$root/.logs/camera_lidar_calib"
default_result="$root/src/camera/calibration/data/lidar_extrinsics.yaml"
python="$root/scripts/camera_lidar_calibration.py"

usage() {
  cat <<'HELP'
Usage: ./scripts/camera-lidar-calibration.sh <capture|solve|apply|status> [options]

capture:
  Starts the LiDAR mapper (paused=false, no GUI, pose log) and the host camera
  board capture. Keep the board fixed; stop at each new pose and click
  Steady / Capture (or SPACE) when LiDAR is tracking. Wait for Saved (paired),
  then move to the next pose. If LiDAR loses tracking, return to the last good pose.
  Q/ESC finishes capture and solves X unless --no-solve is given.

    --result FILE       Final X YAML (default src/camera/calibration/data/lidar_extrinsics.yaml)
    --calib-dir DIR     CSV/pose-log directory (default .logs/camera_lidar_calib)
    --no-solve          Only capture; print the solve command
    --auto              Record automatically while moving (previous behavior)
    --time-tolerance SEC       Maximum gap to each LiDAR neighbor (default 0.10)
    --lidar-time-offset SEC    Add time offset to the camera time (default 0)
    --skip-initial-seconds SEC Skip mapper startup (default 1.0)
    --duration SEC      Stop the camera capture after SEC seconds
    --max-samples N     Maximum accepted board samples (default 300)
    --save-images DIR   Also save accepted camera frames
    --rotate-180        Rotate preview/saved frames 180° (detection stays on raw pixels)
    --gate-width PX     Low-resolution board pre-check in --auto (default 640, 0 disables)
    --gate-retry-interval SEC   Wait after a full-resolution miss before retrying
                                on a pre-check miss (default 0.5, 0 disables retries)
    (other options are passed to scripts/camera_lidar_calibration.py capture)

solve:
    --board-data FILE   Board CSV (default: newest in --calib-dir)
    --lidar-poses FILE  LiDAR pose CSV (default: newest in --calib-dir)
    --output FILE       X YAML (default src/camera/calibration/data/lidar_extrinsics.yaml)
    --time-tolerance SEC       default 0.10
    --lidar-time-offset SEC    add this offset to the camera time when querying LiDAR
    --skip-initial-seconds SEC default 1.0
    --keyframe-rotation-deg    default 5.0
    --keyframe-translation-m   default 0.05
    --method park|tsai|horaud|andreff|daniilidis
    (other options are passed to the Python solver)

apply:
  Writes the project's fixed map->camera profile from X. This assumes the
  camera pipeline uses a fixed camera pose; valid at the given operating pose.
    --input FILE        X YAML
    --lidar-map-pose X Y Z ROLL PITCH YAW   T_map_lidar at the operating pose
    --camera-rotate-180 Camera pipeline rotates frames 180° (camera.rotate_180=1);
                        converts X_raw to the rotated camera convention
    --yes               Required; overwrites extrinsics.yaml and laboratory.yaml
    (backups are written under src/camera/calibration/data/backup/)

status:
  Show the current X and recent capture files.
HELP
}

action=""
if [[ $# -gt 0 ]]; then
  case "$1" in
    capture|solve|apply|status) action=$1; shift ;;
    help|-h|--help) usage; exit 0 ;;
    *) usage >&2; exit 2 ;;
  esac
fi
if [[ -z "$action" ]]; then
  usage >&2
  exit 2
fi

case "$action" in
  capture)
    result="$default_result"
    no_solve=0
    extra=()
    pairing=()
    while [[ $# -gt 0 ]]; do
      case "$1" in
        --result) [[ $# -ge 2 ]] || { echo '--result needs a file' >&2; exit 2; }; result=$2; shift 2 ;;
        --calib-dir) [[ $# -ge 2 ]] || { echo '--calib-dir needs a directory' >&2; exit 2; }; calib_dir=$2; shift 2 ;;
        --no-solve) no_solve=1; shift ;;
        --time-tolerance|--lidar-time-offset|--skip-initial-seconds)
          [[ $# -ge 2 ]] || { echo "$1 needs a value" >&2; exit 2; }
          pairing+=("$1" "$2"); shift 2 ;;
        --time-tolerance=*|--lidar-time-offset=*|--skip-initial-seconds=*)
          pairing+=("$1"); shift ;;
        --help|-h) usage; exit 0 ;;
        *) extra+=("$1"); shift ;;
      esac
    done
    if [[ -z "${DISPLAY:-}" ]]; then
      echo 'DISPLAY is not set; the camera preview needs a desktop terminal.' >&2
      exit 1
    fi
    if "${ET3[@]}" exec -T et3 pgrep -f "[l]idar_capture_mapper" >/dev/null 2>&1; then
      echo '[calib] A mapper is already running; stop it first:' >&2
      echo '  ./scripts/lidar-capture.sh stop' >&2
      exit 1
    fi
    if "${ET3[@]}" exec -T et3 pgrep -f "[p]ython3 /work/et3_ws/scripts/lidar_capture.py" >/dev/null 2>&1; then
      echo '[calib] The mapping GUI is running; stop it first:' >&2
      echo '  ./scripts/lidar-capture.sh stop' >&2
      exit 1
    fi
    # The host camera must be free for the Aravis capture.
    "$root/scripts/camera-pipeline.sh" stop >/dev/null 2>&1 || true
    mkdir -p "$calib_dir"
    stamp=$(date +%Y%m%d_%H%M%S)
    board_csv="$calib_dir/board_poses_$stamp.csv"
    pose_log="$calib_dir/lidar_poses_$stamp.csv"
    echo "[calib] Starting the LiDAR mapper with pose log: $pose_log"
    "$root/scripts/lidar-capture.sh" --no-gui --start-enabled --calibration-mode \
      --pose-log "$pose_log" --out-dir "$calib_dir"
    started=1
    cleanup() {
      if [[ "${started:-0}" == 1 ]]; then
        "$root/scripts/lidar-capture.sh" stop >/dev/null 2>&1 || true
        started=0
      fi
    }
    trap cleanup EXIT INT TERM
    echo '[calib] Hold the rig still for about one second at startup for the LiDAR mapper.'
    python3 "$python" capture "${extra[@]}" "${pairing[@]}" \
      --output "$board_csv" --lidar-poses "$pose_log"
    cleanup
    trap - EXIT INT TERM
    if [[ -s "$pose_log" ]]; then
      echo "[calib] LiDAR poses: $pose_log ($(grep -vc '^#' "$pose_log" || true) samples)"
    else
      echo "[calib] WARNING: pose log is empty: $pose_log" >&2
    fi
    if [[ "$no_solve" == 1 ]]; then
      echo '[calib] Capture finished. Solve with:'
      printf '  %q ' "$root/scripts/camera-lidar-calibration.sh"
      printf '%q ' solve --board-data "$board_csv" --lidar-poses "$pose_log" --output "$result" "${pairing[@]}"
      printf '\n'
      exit 0
    fi
    python3 "$python" solve --board-data "$board_csv" --lidar-poses "$pose_log" \
      --output "$result" "${pairing[@]}"
    echo '[calib] X saved. To write the fixed map->camera profile:'
    echo "  $root/scripts/camera-lidar-calibration.sh apply --input '$result' --yes"
    echo '  (add --lidar-map-pose x y z roll pitch yaw if the rig is not at the map origin)'
    ;;

  solve)
    board=""
    lidar=""
    for arg in "$@"; do
      case "$arg" in
        --board-data) board=given ;;
        --lidar-poses) lidar=given ;;
      esac
    done
    args=()
    if [[ -z "$board" ]]; then
      board_file=$(ls -t "$calib_dir"/board_poses_*.csv 2>/dev/null | head -1 || true)
      [[ -n "$board_file" ]] || { echo "[calib] no board CSV in $calib_dir" >&2; exit 1; }
      args+=(--board-data "$board_file")
    fi
    if [[ -z "$lidar" ]]; then
      lidar_file=$(ls -t "$calib_dir"/lidar_poses_*.csv 2>/dev/null | head -1 || true)
      [[ -n "$lidar_file" ]] || { echo "[calib] no LiDAR pose CSV in $calib_dir" >&2; exit 1; }
      args+=(--lidar-poses "$lidar_file")
    fi
    python3 "$python" solve "${args[@]}" "$@"
    ;;

  apply)
    python3 "$python" apply "$@"
    ;;

  status)
    if [[ -d "$calib_dir" ]]; then
      echo "[calib] Data directory: $calib_dir"
      ls -lt "$calib_dir" 2>/dev/null | head -8 || true
    fi
    python3 "$python" status
    ;;
esac
