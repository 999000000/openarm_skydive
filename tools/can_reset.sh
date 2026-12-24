#!/usr/bin/env bash
# 仅显式真机操作使用；每口独立尝试，不掩盖另一口的结果。
set -u
failed=0
for iface in can0 can1; do
  if [[ ! -d "/sys/class/net/$iface" ]]; then
    echo "[ERROR] $iface 未识别：请检查USB适配器" >&2
    failed=1
    continue
  fi
  if ! ip link set dev "$iface" down; then
    echo "[ERROR] $iface 无法置DOWN" >&2
    failed=1
    continue
  fi
  if ! ip link set dev "$iface" type can bitrate 1000000 dbitrate 5000000 fd on; then
    echo "[ERROR] $iface CAN-FD参数配置失败" >&2
    failed=1
    continue
  fi
  if ip link set dev "$iface" up; then
    echo "[OK] $iface CAN-FD UP，仲裁1M/数据5M"
  else
    echo "[ERROR] $iface 启用失败" >&2
    failed=1
  fi
done
exit "$failed"
