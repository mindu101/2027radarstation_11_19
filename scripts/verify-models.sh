#!/usr/bin/env bash
# 来源：修改.md 第七节“换机部署依赖本机资源”的交付要求；校验相机模型是否齐全且与当前版本一致。
set -euo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
dir="$root/src/camera/pipeline/models"
cd "$dir"
if [[ ! -f SHA256SUMS ]]; then
  echo "缺少 $dir/SHA256SUMS" >&2
  exit 1
fi
missing=0
while read -r _ name; do
  if [[ ! -f "$name" ]]; then
    echo "缺少模型文件：$dir/$name" >&2
    missing=1
  fi
done < SHA256SUMS
if (( missing )); then
  echo "从参考工程复制：cp /home/mindu/radar_station/models/{car,armor}.{onnx,engine} $dir/" >&2
  exit 1
fi
sha256sum -c SHA256SUMS
