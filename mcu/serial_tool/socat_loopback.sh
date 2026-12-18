#!/usr/bin/env bash
# 建立一对互通的虚拟串口，用于不接板子时联调 serial_tool.py。
#   A: /tmp/ttyA   serial_tool.py 连这个
#   B: /tmp/ttyB   另一端注入/抓包
# 结束请按 Ctrl+C。
set -euo pipefail

if ! command -v socat >/dev/null 2>&1; then
    echo "未找到 socat，请先安装：sudo apt install socat" >&2
    exit 1
fi

A="${A:-/tmp/ttyA}"
B="${B:-/tmp/ttyB}"

echo "虚拟串口对："
echo "  $A  <- serial_tool 连接这里"
echo "  $B  <- 另一端注入/抓包"
echo "Ctrl+C 结束"
exec socat -d -d "pty,raw,echo=0,link=$A" "pty,raw,echo=0,link=$B"
