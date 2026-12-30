#!/usr/bin/env bash
# Host-side console. No ROS environment or running container required.
set -eu
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
cd "$root"
if [[ "${1:-}" == --install ]]; then
  mkdir -p .logs/control
  desktop=.logs/control/et3-radar.desktop
  cat > "$desktop" <<ENTRY
[Desktop Entry]
Type=Application
Name=ET3 雷达站控制台
Comment=运行、标定与检查 ET3 雷达站
Exec="$root/control.sh"
Icon=$root/scripts/et3-radar.svg
Terminal=false
Categories=Development;
Keywords=ET3;Radar;雷达站;
ENTRY
  xdg-desktop-menu install --mode user "$desktop"
  echo '可从应用菜单打开 ET3 雷达站控制台。'
  exit 0
fi
exec /usr/bin/python3 "$root/scripts/control_panel.py" "$@"
