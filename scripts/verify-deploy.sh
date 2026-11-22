#!/usr/bin/env bash
# 来源：修改v2.0.md 第四节缺陷 4 和第三节“无口/单口/双口”验收要求。
# 不启动容器，只展开 Compose 配置，核对工作区挂载与串口设备。
set -euo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
export LOCAL_UID=$(id -u) LOCAL_GID=$(id -g)
temporary=$(mktemp -d)
trap 'rm -rf "$temporary"' EXIT

mkdir -p "$temporary/checkout/docker"
cp "$root/docker/compose.yaml" "$temporary/checkout/docker/compose.yaml"
cp "$root"/docker/serial-radio.compose.yaml "$temporary/checkout/docker/"
cp "$root"/docker/serial-referee.compose.yaml "$temporary/checkout/docker/"
configuration=$(cd /tmp && docker compose -f "$temporary/checkout/docker/compose.yaml" config)
grep -q "source: $temporary/checkout" <<<"$configuration"
echo 'PASS: workspace mount follows the compose checkout directory'

run_combo() {
  local label=$1 radio=$2 referee=$3 expected=$4
  local args=(-f "$root/docker/compose.yaml")
  (
    unset ET3_RADIO_TTY ET3_REFEREE_TTY
    if [[ -n "$radio" ]]; then
      export ET3_RADIO_TTY="$radio"
      args+=(-f "$root/docker/serial-radio.compose.yaml")
    fi
    if [[ -n "$referee" ]]; then
      export ET3_REFEREE_TTY="$referee"
      args+=(-f "$root/docker/serial-referee.compose.yaml")
    fi
    count=$(docker compose "${args[@]}" config | grep -c 'target: /dev/ttyUSB' || true)
    [[ "$count" == "$expected" ]]
  ) || { echo "FAIL: compose serial combo $label" >&2; exit 1; }
  echo "PASS: compose serial combo $label ($expected device(s))"
}

run_combo none "" "" 0
run_combo radio /dev/ttyS0 "" 1
run_combo referee "" /dev/ttyS1 1
run_combo both /dev/ttyS0 /dev/ttyS1 2
