#!/usr/bin/env bash
# ---------------------------------------------------------------------------
# 打开本工程的 SysConfig 图形界面（独立窗口）
#
# 用法：
#   bash scripts/open-sysconfig.sh
#   ./scripts/open-sysconfig.sh          # 已 chmod +x 时
#
# 工程根目录下若有多个 .syscfg，用 SYSCFG=/path/to/x.syscfg 指定。
#
# 说明：
#   - VS Code 从桌面启动时，它派生的进程往往没有 DISPLAY / XAUTHORITY /
#     XDG_RUNTIME_DIR / DBUS，导致 nw 连不上 X server 并静默退出。
#     本脚本会把这些变量补齐（缺什么补什么）。
#   - GUI 的 Generate Code 先写到 Core/.syscfg_gen（暂存），
#     正式分发到 Core/Src、Core/Inc、Core/ 请运行 ./syscfg-gen.sh。
#   - 日志写到 build/sysconfig_gui.log，启动失败时会直接把日志打出来。
#   - nw 是单实例：如果窗口已在运行，再次启动只会聚焦已有窗口。
# ---------------------------------------------------------------------------

set -u

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJ_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"

SDK_ROOT="${MSPM0_SDK_ROOT:-$HOME/ti/mspm0_sdk_2_11_00_07}"
SYSCONFIG_ROOT="${SYSCONFIG_ROOT:-$HOME/ti/sysconfig_1.28.2}"
NW="$SYSCONFIG_ROOT/nw/nw"
APP="$SYSCONFIG_ROOT/app"
PRODUCT="$SDK_ROOT/.metadata/product.json"
OUT_DIR="${OUT_DIR:-$PROJ_DIR/Core/.syscfg_gen}"
LOG="$PROJ_DIR/build/sysconfig_gui.log"

die() { echo "错误: $*" >&2; exit 1; }

# .syscfg 自动识别：工程根目录下唯一的 *.syscfg（可用 SYSCFG=... 覆盖）
if [ -z "${SYSCFG:-}" ]; then
    _list="$(find "$PROJ_DIR" -maxdepth 1 -type f -name '*.syscfg' | sort)"
    _count="$(printf '%s\n' "$_list" | grep -c . || true)"
    case "$_count" in
        0) die "工程根目录没有 .syscfg: $PROJ_DIR（可用 SYSCFG=... 指定）" ;;
        1) SYSCFG="$_list" ;;
        *) die "工程根目录有多个 .syscfg，请用 SYSCFG=... 指定：$(echo "$_list" | tr '\n' ' ')" ;;
    esac
fi

[ -x "$NW" ]      || die "找不到 nw: $NW"
[ -d "$APP" ]     || die "找不到 SysConfig app: $APP"
[ -f "$SYSCFG" ]  || die "找不到 .syscfg: $SYSCFG"
[ -f "$PRODUCT" ] || die "找不到 product.json: $PRODUCT"

# --- 补图形会话环境 ---------------------------------------------------------
if [ -z "${DISPLAY:-}" ]; then
    # 从 X socket 推断，例如 /tmp/.X11-unix/X1 -> :1
    sock="$(ls /tmp/.X11-unix 2>/dev/null | grep '^X' | head -1)"
    if [ -n "$sock" ]; then
        export DISPLAY=":${sock#X}"
    else
        export DISPLAY=:0
    fi
fi

# X11 cookie：GDM 会话的有效文件在 /run/user/<uid>/gdm/Xauthority，
# ~/.Xauthority 可能是旧的（只含别的 display）。存在就用 GDM 的。
_XAUTH_GDM="/run/user/$(id -u)/gdm/Xauthority"
if [ -f "$_XAUTH_GDM" ]; then
    export XAUTHORITY="$_XAUTH_GDM"
elif [ -z "${XAUTHORITY:-}" ] && [ -f "$HOME/.Xauthority" ]; then
    export XAUTHORITY="$HOME/.Xauthority"
fi

[ -n "${XDG_RUNTIME_DIR:-}" ] || export XDG_RUNTIME_DIR="/run/user/$(id -u)"
[ -n "${DBUS_SESSION_BUS_ADDRESS:-}" ] || \
    export DBUS_SESSION_BUS_ADDRESS="unix:path=/run/user/$(id -u)/bus"

mkdir -p "$OUT_DIR" "$PROJ_DIR/build"

echo "DISPLAY=$DISPLAY  XAUTHORITY=${XAUTHORITY:-<unset>}"
echo "启动 SysConfig: $SYSCFG"
echo "日志: $LOG"

# setsid：让 GUI 脱离当前终端/任务进程组，关掉终端也不会被带走
setsid "$NW" --disable-gpu "$APP" \
    -s "$PRODUCT" \
    --script "$SYSCFG" \
    -o "$OUT_DIR" \
    --compiler ticlang \
    > "$LOG" 2>&1 < /dev/null &
pid=$!

# 给 nw 一点时间建立窗口；若立刻退出就把日志打出来
sleep 3
if kill -0 "$pid" 2>/dev/null; then
    echo "已启动 (pid=$pid)"
    echo "提示: GUI 里点 Generate Code 只写到暂存目录；分发到 Core/Src、Core/Inc 请运行 ./syscfg-gen.sh"
else
    echo "nw 在 3 秒内退出了，日志内容：" >&2
    tail -n 30 "$LOG" >&2 || true
    exit 1
fi
