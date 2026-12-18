#!/usr/bin/env bash
# 单独运行 SysConfig 生成代码（不经过 CMake），并按目录约定分发：
#   *.c  -> Core/Src/
#   *.h  -> Core/Inc/
#   device_linker.cmd / device.cmd.genlibs / device.opt / Event.dot -> Core/
#
# 用法：
#   ./syscfg-gen.sh                          # 生成并分发到 Core/
#   CORE_DIR=/tmp/core ./syscfg-gen.sh       # 指定 Core 目录
#   STAGE_DIR=/tmp/stage ./syscfg-gen.sh     # 指定暂存目录（生成中转）
#   SYSCFG=/path/x.syscfg ./syscfg-gen.sh    # 指定 .syscfg（默认自动识别根目录唯一的一个）
set -euo pipefail

PROJ_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

SDK_ROOT="${MSPM0_SDK_ROOT:-$HOME/ti/mspm0_sdk_2_11_00_07}"
SYSCONFIG_CLI="${SYSCONFIG_CLI:-$HOME/ti/sysconfig_1.28.2/sysconfig_cli.sh}"
if [ -z "${SYSCFG:-}" ]; then
    _list="$(find "$PROJ_DIR" -maxdepth 1 -type f -name '*.syscfg' | sort)"
    _count="$(printf '%s\n' "$_list" | grep -c . || true)"
    if [ "$_count" -ne 1 ]; then
        echo "错误: 期望工程根目录恰好有一个 .syscfg，实际 $_count 个" >&2
        echo "      可用 SYSCFG=/path/to/x.syscfg 指定" >&2
        exit 1
    fi
    SYSCFG="$_list"
fi

CORE_DIR="${CORE_DIR:-$PROJ_DIR/Core}"
STAGE_DIR="${STAGE_DIR:-$CORE_DIR/.syscfg_gen}"

mkdir -p "$STAGE_DIR" "$CORE_DIR/Src" "$CORE_DIR/Inc"

# 1) 先生成到暂存目录（SysConfig 只能写同一个输出目录）
"$SYSCONFIG_CLI" \
    -s "$SDK_ROOT/.metadata/product.json" \
    --script "$SYSCFG" \
    -o "$STAGE_DIR" \
    --compiler ticlang

# 2) 按目录约定分发
shopt -s nullglob
_c_files=("$STAGE_DIR"/*.c)
_h_files=("$STAGE_DIR"/*.h)

if [ ${#_c_files[@]} -eq 0 ]; then
    echo "错误: SysConfig 没有生成 .c 文件（暂存目录: $STAGE_DIR）" >&2
    exit 1
fi

mv -f "${_c_files[@]}" "$CORE_DIR/Src/"
if [ ${#_h_files[@]} -gt 0 ]; then
    mv -f "${_h_files[@]}" "$CORE_DIR/Inc/"
fi
for _f in device_linker.cmd device.cmd.genlibs device.opt Event.dot; do
    [ -f "$STAGE_DIR/$_f" ] && mv -f "$STAGE_DIR/$_f" "$CORE_DIR/"
done

rm -rf "$STAGE_DIR"

echo
echo "生成完成:"
echo "  $CORE_DIR/Src/   (ti_msp_dl_config.c 等)"
echo "  $CORE_DIR/Inc/   (ti_msp_dl_config.h 等)"
echo "  $CORE_DIR/       (device_linker.cmd, device.cmd.genlibs, device.opt, Event.dot)"
