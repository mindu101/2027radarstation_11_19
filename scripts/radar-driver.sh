#!/usr/bin/env bash
# Scope sudo askpass to network setup in the known local driver only.
set -euo pipefail
here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
driver="${ET3_RADAR_DOCKER:-/home/mindu/radar/radar_docker}/radar.sh"
case "${1:-}" in
  up|net-up) ;;
  *) echo '用法：radar-driver.sh {up|net-up}' >&2; exit 2 ;;
esac
if [[ ! -x "$driver" ]]; then
  echo "找不到雷达驱动：$driver" >&2
  exit 1
fi
# QProcess runs in a new session. There is no controlling terminal, so sudo
# uses its askpass pipe. Keep standard interactive sudo for terminal users.
if [[ "${ET3_CONTROL_PANEL:-}" == 1 && ! -t 0 ]]; then
  if [[ "$(realpath -- "$driver")" == /home/mindu/radar/radar_docker/radar.sh ]] &&
      "$here/radar_auth.py" --available 2>/dev/null; then
    export SUDO_ASKPASS="$here/radar_auth.py"
  elif command -v gnome-terminal >/dev/null && [[ -n "${DISPLAY:-}" ]]; then
    echo '[网络] 未使用已保存的授权，请在独立终端中完成操作。'
    exec gnome-terminal --wait -- "$driver" "$1"
  fi
fi
exec "$driver" "$1"
