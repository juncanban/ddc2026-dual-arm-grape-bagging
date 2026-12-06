#!/usr/bin/env bash
# =============================================================================
# RDK X5 一键部署 / 直接操作脚本（板端执行）
#
# 目录约定（把开发机的 dpg-hackson 拷到板端 ~/piper_test/）：
#   ~/piper_test/
#     rdk_x5/          本脚本 + 4 个 Linux 迁移版 .py + migrate.py
#     piper_sdk/       官方 SDK 仓库根（内含 piper_sdk/ 包与 can_activate.sh 等）
#     wheels/          可选：离线 whl（python_can / typing_extensions）
#
# 用法（工作目录 ~/piper_test/）：
#   chmod +x rdk_x5/deploy.sh
#   ./rdk_x5/deploy.sh install     # 装依赖 + 建 venv + 修 SDK 脚本 CRLF
#   ./rdk_x5/deploy.sh can         # 激活 CAN（默认板载 CAN FD，1M 经典帧）
#   ./rdk_x5/deploy.sh can usb     # 改用随臂 USB-CAN 模块（走 SDK can_activate.sh）
#   ./rdk_x5/deploy.sh check       # 检查接口/波特率/反馈帧/SDK 导入
#   ./rdk_x5/deploy.sh run         # 启动 test_enable_toggle.py（交互）
#   ./rdk_x5/deploy.sh all         # install + can + check + run 一条龙
#   ./rdk_x5/deploy.sh run --channel can_piper   # run 后面参数透传给 Python
#
# 可用环境变量：
#   CAN_IFACE=can0         SocketCAN 接口名（多模块时改成 can_piper）
#   CAN_SOURCE=onboard     onboard（板载 CAN FD）| usb（随臂 USB-CAN 模块）
#   BITRATE=1000000        PiPER 固定 1M，不要改
#   USB_PORT="1-1:1.0"     usb 模式且系统有多个 CAN 接口时指定 USB 硬件地址
#   SDK_DIR=...            SDK 仓库根，默认 ~/piper_test/piper_sdk
#
# 注意：
#   - PiPER 用经典 CAN 2.0B 帧，禁止 `fd on`；总线两端需 120Ω 终端电阻。
#   - 交互程序退出时会自动失能；SSH 断连/systemd 停止也已做信号兜底。
#   - 机械臂需先在 Windows 上位机切到 CAN/从臂模式，Linux 无上位机可用。
# =============================================================================
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BASE="$(cd "$HERE/.." && pwd)"
SDK_DIR="${SDK_DIR:-$BASE/piper_sdk}"
CAN_IFACE="${CAN_IFACE:-can0}"
BITRATE="${BITRATE:-1000000}"
CAN_SOURCE="${CAN_SOURCE:-onboard}"
VENV="$HERE/.venv"
PY="$VENV/bin/python3"

log()  { printf '\n\033[1;32m[%s]\033[0m %s\n' "$1" "$2"; }
warn() { printf '\033[1;33m[WARN]\033[0m %s\n' "$*" >&2; }
die()  { printf '\033[1;31m[FAIL]\033[0m %s\n' "$*" >&2; exit 1; }

usage() {
    sed -n '3,32p' "$0"
    exit 0
}

sdk_check() {
    [ -f "$SDK_DIR/piper_sdk/__init__.py" ] || \
        die "找不到 SDK：$SDK_DIR/piper_sdk/__init__.py（请把 piper_sdk 仓库根拷到 $SDK_DIR）"
}

cmd_install() {
    log "1/3" "检查系统依赖"
    local need=()
    for pkg in python3 python3-pip python3-venv can-utils ethtool iproute2; do
        dpkg -s "$pkg" >/dev/null 2>&1 || need+=("$pkg")
    done
    if [ ${#need[@]} -eq 0 ]; then
        log "1/3" "系统依赖已齐全，跳过 apt（板端无外网也能跑）"
    else
        log "1/3" "缺少：${need[*]}，尝试 apt 安装"
        sudo apt-get update -qq || warn "apt-get update 失败（可能无外网），继续尝试安装"
        sudo apt-get install -y "${need[@]}" || warn "apt 安装失败：请离线补齐 ${need[*]}"
    fi

    log "2/3" "创建虚拟环境并安装 Python 依赖"
    sdk_check
    if [ ! -x "$PY" ]; then
        python3 -m venv --system-site-packages "$VENV" || \
            die "创建虚拟环境失败：确认 python3-venv 已安装（dpkg -s python3-venv）"
    fi
    if [ -d "$BASE/wheels" ]; then
        log "2/3" "使用本地 wheels/ 离线安装"
        # 必须 --upgrade：venv 用了 --system-site-packages，系统自带的
        # typing_extensions 3.10.0.2 会让 python-can 4.6.1 报
        # ImportError: cannot import name 'Self' from 'typing_extensions'
        "$VENV/bin/pip" install --no-index --find-links "$BASE/wheels" --upgrade \
            python-can typing_extensions
    else
        log "2/3" "在线安装（无网络请先拷贝 dpg-hackson/wheels/ 到 $BASE/）"
        "$VENV/bin/pip" install "python-can==4.6.1" typing_extensions
    fi

    log "3/3" "修复 SDK 自带 .sh 脚本的 CRLF（Windows 拷来的会报 bad interpreter）"
    find "$SDK_DIR" -type f -name '*.sh' -print0 | xargs -0 -r sed -i 's/\r$//'

    PYTHONPATH="$SDK_DIR" "$PY" -c \
        "import typing_extensions, can, piper_sdk; print('typing_extensions', typing_extensions.__file__); print('python-can', can.__version__); print('piper_sdk', piper_sdk.__file__)"
    log "DONE" "install 完成。下一步：./rdk_x5/deploy.sh can"
}

cmd_can() {
    local src="${1:-$CAN_SOURCE}"
    log "CAN" "激活 $CAN_IFACE @ ${BITRATE}bps（来源=$src）"
    if [ "$src" = "onboard" ]; then
        # 板载 CAN FD：TCAN4550 + m_can，按经典 1M 帧配置（不开 fd on）
        sudo modprobe can 2>/dev/null || true
        sudo modprobe can_raw 2>/dev/null || true
        sudo modprobe m_can 2>/dev/null || true
        local ko="/lib/modules/$(uname -r)/kernel/drivers/net/can/tcan4x5x/tcan4x5x.ko"
        if [ ! -e "/sys/class/net/$CAN_IFACE" ] && [ -f "$ko" ]; then
            sudo insmod "$ko" 2>/dev/null || true
        fi
        [ -e "/sys/class/net/$CAN_IFACE" ] || \
            die "接口 $CAN_IFACE 不存在：检查内核模块 m_can/tcan4x5x，或改用 CAN_SOURCE=usb"
        sudo ip link set "$CAN_IFACE" down 2>/dev/null || true
        sudo ip link set "$CAN_IFACE" type can bitrate "$BITRATE" restart-ms 100
        sudo ip link set "$CAN_IFACE" up
        sudo ip link set "$CAN_IFACE" txqueuelen 1000
    elif [ "$src" = "usb" ]; then
        # 随臂 USB-CAN 模块：gs_usb 驱动 + 官方脚本按 USB 端口固定接口名
        # 注意：SDK 的 can_activate.sh 里 modprobe gs_usb 是注释掉的，必须这里先加载，
        #       否则插着模块也看不到 can 接口。
        sudo modprobe can 2>/dev/null || true
        sudo modprobe can_raw 2>/dev/null || true
        if ! sudo modprobe gs_usb 2>/dev/null; then
            warn "modprobe gs_usb 失败：确认随臂 USB-CAN 模块已插好，且当前内核含 gs_usb 驱动"
        fi
        sdk_check
        bash "$SDK_DIR/piper_sdk/find_all_can_port.sh" || true
        if [ -n "${USB_PORT:-}" ]; then
            bash "$SDK_DIR/piper_sdk/can_activate.sh" "$CAN_IFACE" "$BITRATE" "$USB_PORT"
        else
            bash "$SDK_DIR/piper_sdk/can_activate.sh" "$CAN_IFACE" "$BITRATE"
        fi
    else
        die "CAN_SOURCE 只能是 onboard 或 usb（当前=$src）"
    fi
    [ -e "/sys/class/net/$CAN_IFACE" ] || \
        die "接口 $CAN_IFACE 不存在：USB 模式请确认模块已插好且 gs_usb 已加载（lsusb / ip -br link type can）"
    ip -details link show "$CAN_IFACE" | sed -n '1,8p'
    log "DONE" "can 完成。下一步：./rdk_x5/deploy.sh check"
}

cmd_check() {
    log "CHECK" "1) CAN 接口状态"
    ip -details link show "$CAN_IFACE" >/dev/null 2>&1 || die "接口 $CAN_IFACE 不存在，先执行 ./rdk_x5/deploy.sh can"
    local info
    info="$(ip -details link show "$CAN_IFACE")"
    echo "$info" | grep -E "bitrate|state" || true
    echo "$info" | grep -q "bitrate $BITRATE" || die "波特率不是 $BITRATE，重新执行 ./rdk_x5/deploy.sh can"
    echo "$info" | grep -q "fd on" && warn "检测到 fd on：PiPER 用经典帧，请关闭 FD（ip link set $CAN_IFACE type can bitrate $BITRATE 不带 fd on）"

    log "CHECK" "2) 被动监听 3 秒（应看到 0x2A1~0x2A8 / 0x251~0x256，约 200Hz）"
    if ! timeout 3 candump -n 10 "$CAN_IFACE"; then
        warn "3 秒内没有收到 CAN 帧：检查机械臂 24V 供电、CAN_H/CAN_L 接线、120Ω 终端电阻、是否已切到 CAN 模式"
    fi

    log "CHECK" "3) Python 依赖与 SDK"
    [ -x "$PY" ] || die "虚拟环境未建立，先执行 ./rdk_x5/deploy.sh install"
    PYTHONPATH="$SDK_DIR" "$PY" - <<'PY'
import can
import piper_sdk
print("python-can :", can.__version__)
print("piper_sdk  :", piper_sdk.__file__)
print("V3 接口    :", hasattr(piper_sdk, "C_PiperInterface_V3"))
PY
    log "DONE" "check 完成。下一步：./rdk_x5/deploy.sh run"
}

cmd_run() {
    [ -x "$PY" ] || die "先执行 ./rdk_x5/deploy.sh install"
    sdk_check
    export PYTHONPATH="$SDK_DIR${PYTHONPATH:+:$PYTHONPATH}"
    export LANG=C.UTF-8 PYTHONIOENCODING=utf-8
    log "RUN" "启动 test_enable_toggle.py（回车=使能翻转 / z=回零 / 1~6=转5° / q=退出）"
    exec "$PY" "$HERE/test_enable_toggle.py" --interface socketcan --channel "$CAN_IFACE" "$@"
}

cmd_all() {
    cmd_install
    cmd_can
    cmd_check
    cmd_run "$@"
}

case "${1:-}" in
    install) shift; cmd_install "$@" ;;
    can)     shift; cmd_can "$@" ;;
    check)   shift; cmd_check "$@" ;;
    run)     shift; cmd_run "$@" ;;
    all)     shift; cmd_all "$@" ;;
    -h|--help|help) usage ;;
    "")      usage ;;
    *)       die "未知命令：$1（可用：install / can / check / run / all）" ;;
esac
