#!/usr/bin/env bash
# 来源：按 Dev Containers 的远程目录 URI 规则打开本工作区。
set -euo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
command -v code >/dev/null || { echo '未找到 VS Code 的 code 命令。' >&2; exit 1; }
docker info >/dev/null
# Dev Containers 支持以 UTF-8 十六进制编码宿主机目录作为 remote authority。
# 使用远程 URI 打开，编辑器和 C++ 扩展才能看到容器内 /opt/ros 与 /usr/include。
authority=$(python3 -c 'import sys; print(sys.argv[1].encode().hex())' "$root")
exec code --new-window --folder-uri "vscode-remote://dev-container+$authority/work/et3_ws"
