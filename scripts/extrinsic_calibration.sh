#!/usr/bin/env bash
# 来源：本工程 scripts/camera_calibration.py 的 extrinsics 子命令；提供独立、易发现的外参标定入口。
# 前置条件：已生成内参、已保存外参参考图、laboratory.yaml 的 extrinsics.world_points_meters 至少 4 个点。
set -euo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
exec /usr/bin/python3 "$root/scripts/camera_calibration.py" extrinsics "$@"
