#!/usr/bin/env bash
# =============================================================================
# RDK X5 板端部署脚本 —— jim-hand 分支版（arm + hand 双链路）
#
# 目录约定（把开发机 dpg-hackson 的相关目录拷到板端 ~/piper_test/）：
#   ~/piper_test/
#     rdk_x5/          本脚本 + arm 4 个迁移版 .py + hand/ + 规则副本 + README
#     sdk/piper_sdk/   机械臂官方 SDK 仓库根（内含 piper_sdk/ 包）
#     sdk/dexrobot/    灵巧手官方 SDK：dexhand_sdk_python/ + dexhand_sdk_cpp/
#     sdk/wheels/      可选：离线 whl
#
# 用法（工作目录 ~/piper_test/）：
#   chmod +x rdk_x5/deploy.sh
#   ./rdk_x5/deploy.sh install       # 机械臂侧：系统依赖 + venv + python-can
#   ./rdk_x5/deploy.sh hand-setup    # 灵巧手侧：udev 权限 + 完整 aarch64 库 + flask/cv2
#   ./rdk_x5/deploy.sh can           # 激活 can_arm1 + can_arm2（1M 经典 CAN）
#   ./rdk_x5/deploy.sh can arm1      # 只激活第一臂
#   ./rdk_x5/deploy.sh can arm2      # 只激活第二臂
#   ./rdk_x5/deploy.sh check         # 双路 CAN / ZLG 盒 / 相机 / SDK 自检
#   ./rdk_x5/deploy.sh run           # 启动机械臂交互程序（默认 can_arm1）
#   ./rdk_x5/deploy.sh hand          # 启动套袋控制台（0.0.0.0:5001）
#   ./rdk_x5/deploy.sh all           # install + hand-setup + can + check（不自动启动程序）
#
# 环境变量：
#   CAN_ARM1=can_arm1  CAN_ARM2=can_arm2   按 SN 绑定的固定接口名，勿改成 can0/can1/can2
#   BITRATE=1000000    PiPER 固定 1M 经典帧，禁止 fd on
#   DEX_DIR=...        灵巧手 SDK 根，默认 ~/piper_test/sdk/dexrobot
#   SDK_DIR=...        机械臂 SDK 根，默认 ~/piper_test/sdk/piper_sdk
#   PIP_INDEX=...      可选：离线/内网 pip 源
#
# 已弃用（不要再跑，会与按 SN 绑定的固定名冲突）：
#   ./rdk_x5/deploy.sh can usb
#   bash piper_sdk/piper_sdk/can_activate.sh / can_config.sh
# 官方脚本按 USB 端口把单路改名成 can_piper，两路同时在还会报「接口数≠1」。
#
# 安全：
#   - 本脚本不执行任何使能/运动指令；交互程序由操作者本人在命令行按键触发。
#   - 两臂必须分开测试，一次只驱动一条臂；上使能前确认周围空旷、24V 供电、CAN 模式。
# =============================================================================
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BASE="$(cd "$HERE/.." && pwd)"
SDK_DIR="${SDK_DIR:-$BASE/sdk/piper_sdk}"
DEX_DIR="${DEX_DIR:-$BASE/sdk/dexrobot}"
CAN_ARM1="${CAN_ARM1:-can_arm1}"
CAN_ARM2="${CAN_ARM2:-can_arm2}"
BITRATE="${BITRATE:-1000000}"
VENV="$HERE/.venv"
PY="$VENV/bin/python3"
ARCH="$(uname -m)"
case "$ARCH" in
    x86_64|amd64) LIB_ARCH="x86_64" ;;
    *)            LIB_ARCH="aarch64" ;;
esac
DEX_LIB="$DEX_DIR/dexhand_sdk_cpp/lib/linux/$LIB_ARCH"
SDK_LIB="$DEX_DIR/dexhand_sdk_python/cpp/sdk/lib/linux/$LIB_ARCH"

log()  { printf '\n\033[1;32m[%s]\033[0m %s\n' "$1" "$2"; }
warn() { printf '\033[1;33m[WARN]\033[0m %s\n' "$*" >&2; }
die()  { printf '\033[1;31m[FAIL]\033[0m %s\n' "$*" >&2; exit 1; }

usage() {
    sed -n '3,39p' "$0"
    exit 0
}

sdk_check() {
    [ -f "$SDK_DIR/piper_sdk/__init__.py" ] || \
        die "找不到机械臂 SDK：$SDK_DIR/piper_sdk/__init__.py"
}

dex_check() {
    [ -d "$DEX_DIR/dexhand_sdk_python/dexhand" ] || \
        die "找不到灵巧手 SDK：$DEX_DIR/dexhand_sdk_python/（请把 sdk/dexrobot/ 拷到 $BASE/sdk/）"
    [ -f "$DEX_LIB/libdexhand.so" ] || \
        die "找不到完整版动态库：$DEX_LIB/libdexhand.so（需要 dexhand_sdk_cpp/lib/linux/$LIB_ARCH/）"
}

# ---------------------------------------------------------------------------
# 机械臂侧依赖
# ---------------------------------------------------------------------------
cmd_install() {
    log "1/3" "安装系统依赖（机械臂 + 灵巧手通用）"
    sudo apt-get update -qq
    sudo apt-get install -y python3 python3-pip python3-venv \
        can-utils ethtool iproute2 libusb-1.0-0 usbutils v4l-utils

    log "2/3" "创建虚拟环境并安装 Python 依赖"
    sdk_check
    if [ ! -x "$PY" ]; then
        python3 -m venv --system-site-packages "$VENV"
    fi
    if [ -d "$BASE/sdk/wheels" ]; then
        "$VENV/bin/pip" install --no-index --find-links "$BASE/sdk/wheels" \
            python-can typing_extensions
    else
        "$VENV/bin/pip" install "python-can==4.6.1" typing_extensions
    fi

    log "3/3" "修复 SDK 自带 .sh 脚本的 CRLF 并验证导入"
    find "$SDK_DIR" -type f -name '*.sh' -print0 | xargs -0 -r sed -i 's/\r$//'
    PYTHONPATH="$SDK_DIR" "$PY" -c \
        "import can, piper_sdk; print('python-can', can.__version__); print('piper_sdk', piper_sdk.__file__)"
    log "DONE" "install 完成。下一步：./rdk_x5/deploy.sh can"
}

# ---------------------------------------------------------------------------
# 灵巧手侧：udev 权限 + 完整 aarch64 库 + Web 控制台依赖
# ---------------------------------------------------------------------------
cmd_hand_setup() {
    dex_check

    log "1/4" "写入 udev 规则（机械臂按 SN 固定名 + ZLG 盒子 libusb 权限）"
    for r in 99-piper-can.rules 99-dexrobot-libusb.rules; do
        [ -f "$HERE/$r" ] || die "缺少规则文件：$HERE/$r"
        sudo cp "$HERE/$r" "/etc/udev/rules.d/$r"
        sudo chmod 644 "/etc/udev/rules.d/$r"
    done
    sudo udevadm control --reload-rules
    sudo udevadm trigger || true
    warn "udev 重命名需接口处于 DOWN：若当前 can_arm1/can_arm2 已 UP，重新插拔或重启后固定名才稳定"
    if command -v lsusb >/dev/null 2>&1; then
        lsusb -d 3068:0009 || warn "未枚举到 ZLG USBCANFD-100U-mini（3068:0009），检查 USB 1-1.1 接线"
    fi

    log "2/4" "用完整版 libdexhand.so 覆盖缺接口库 + 修复 soname 软链接"
    # 官方 dexhand_sdk_python/cpp/sdk 的库缺 3 个触觉增量导出：
    #   get_normal_pressure_delta_021s / get_tangent_pressure_angle_021s /
    #   get_tangent_pressure_delta_021s
    # dexhand_sdk_cpp/lib/linux/<arch>/libdexhand.so 是完整版，接口签名一致。
    local pyso="$SDK_LIB/libdexhand.so"
    if [ ! -f "$pyso" ]; then
        die "找不到 $pyso（灵巧手 SDK 目录结构不对）"
    fi
    if ! grep -aq "get_tangent_pressure_delta_021s" "$pyso"; then
        [ -f "${pyso}.bak" ] || cp -a "$pyso" "${pyso}.bak"
        cp -f "$DEX_LIB/libdexhand.so" "$pyso"
        echo "  已覆盖：$pyso（原文件备份为 ${pyso}.bak）"
    else
        echo "  $pyso 已含完整接口，跳过覆盖"
    fi
    for s in get_normal_pressure_delta_021s get_tangent_pressure_angle_021s get_tangent_pressure_delta_021s; do
        grep -aq "$s" "$pyso" || die "覆盖后仍缺接口：$s"
    done
    echo "  3 个触觉增量接口校验通过"

    # 官方 SDK 在 Windows 上打包时，符号链接被解引用成「内容 = 目标文件名」的
    # 14/18 字节小文本，dlopen 会报 "libusbcanfd.so.1.0.12: file too short"。
    # libdexhand.so 的 NEEDED 是 libusbcanfd.so.1.0.12 + libserial.so.1，
    # libusbcanfd.so 又依赖 libusb-1.0.so.0 —— 三处都要重建软链接。
    local d
    for d in "$SDK_LIB" "$DEX_LIB"; do
        [ -d "$d" ] || continue
        ln -sfn libusbcanfd.so "$d/libusbcanfd.so.1.0.12"
        ln -sfn libusbcanfd.so "$d/libusbcanfd.so.1.0.8"
        ln -sfn libserial.so.1.0.0 "$d/libserial.so.1"
        ln -sfn libserial.so.1.0.0 "$d/libserial.so"
        ln -sfn libusb-1.0.so "$d/libusb-1.0.so.0"
        echo "  soname 软链接已修复：$d"
    done

    log "3/4" "补齐 Web 控制台依赖（只装缺失项，避免 opencv-python / headless 互相覆盖 cv2/）"
    local py="$VENV/bin/python" pip="$VENV/bin/pip"
    for pair in "flask:flask" "numpy:numpy" "cv2:opencv-python-headless"; do
        local mod="${pair%%:*}" pkg="${pair##*:}"
        if "$py" -c "import $mod" >/dev/null 2>&1; then
            echo "  $pkg : 已可用，跳过"
        elif [ -n "${PIP_INDEX:-}" ]; then
            "$pip" install -i "$PIP_INDEX" "$pkg" || warn "$pkg 安装失败"
        elif [ -d "$BASE/sdk/wheels" ] && ls "$BASE/sdk/wheels"/*"$pkg"* >/dev/null 2>&1; then
            "$pip" install --no-index --find-links "$BASE/sdk/wheels" "$pkg" || warn "$pkg 离线安装失败"
        else
            "$pip" install "$pkg" || warn "$pkg 安装失败（检查网络或把 whl 放进 wheels/）"
        fi
    done

    log "4/4" "验证灵巧手 SDK 导入（不打开设备、不发指令）"
    LD_LIBRARY_PATH="$SDK_LIB:$DEX_LIB${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}" \
    PYTHONPATH="$DEX_DIR/dexhand_sdk_python" "$PY" - <<'PY' || warn "SDK 导入失败，检查 LD_LIBRARY_PATH 与库架构"
import platform
import dexhand.dexhand as dh
print("arch      :", platform.machine())
print("lib       :", dh.LibDexHand._name)
for s in ("get_normal_pressure_delta_021s", "get_tangent_pressure_angle_021s",
          "get_tangent_pressure_delta_021s"):
    print(" ", s, "->", "OK" if hasattr(dh.LibDexHand, s) else "MISSING")
PY

    log "DONE" "hand-setup 完成。下一步：./rdk_x5/deploy.sh hand"
}

# ---------------------------------------------------------------------------
# CAN 激活：只认按 SN 绑定的固定名，不再按 USB 端口改名
# ---------------------------------------------------------------------------
configure_can() {
    local if="$1"
    [ -e "/sys/class/net/$if" ] || \
        die "接口 $if 不存在：先放置 99-piper-can.rules 并重载/重插 USB（见 USB-CAN绑定说明.md）"
    sudo ip link set "$if" down 2>/dev/null || true
    sudo ip link set "$if" type can bitrate "$BITRATE" sample-point 0.750 restart-ms 100
    sudo ip link set "$if" txqueuelen 1000
    sudo ip link set "$if" up
    ip -details link show "$if" | sed -n '1,8p'
}

cmd_can() {
    local target="${1:-both}"
    case "$target" in
        both) configure_can "$CAN_ARM1"; configure_can "$CAN_ARM2" ;;
        arm1) configure_can "$CAN_ARM1" ;;
        arm2) configure_can "$CAN_ARM2" ;;
        usb|onboard|can_piper|can0|can1|can2)
            die "'$target' 已弃用：本项目按 USB 序列号固定为 $CAN_ARM1 / $CAN_ARM2，勿用 can0/can1/can2/can_piper，也不要跑官方 can_activate.sh（会改名冲突）" ;;
        *) die "can 的参数只能是 both / arm1 / arm2（当前=$target）" ;;
    esac
    log "DONE" "can 完成。下一步：./rdk_x5/deploy.sh check"
}

# ---------------------------------------------------------------------------
# 自检
# ---------------------------------------------------------------------------
cmd_check() {
    local if
    for if in "$CAN_ARM1" "$CAN_ARM2"; do
        log "CHECK" "$if 接口状态"
        ip -details link show "$if" >/dev/null 2>&1 || die "接口 $if 不存在，先执行 ./rdk_x5/deploy.sh can"
        local info
        info="$(ip -details link show "$if")"
        echo "$info" | grep -E "bitrate|state" || true
        echo "$info" | grep -q "bitrate $BITRATE" || die "$if 波特率不是 $BITRATE，重新执行 ./rdk_x5/deploy.sh can"
        echo "$info" | grep -q "fd on" && warn "$if 检测到 fd on：PiPER 用经典帧，请关闭 FD" || true
    done

    log "CHECK" "被动监听 $CAN_ARM1 2 秒（应看到 0x2A1~0x2A8 / 0x251~0x256）"
    if ! timeout 2 candump -n 5 "$CAN_ARM1"; then
        warn "2 秒内无 CAN 帧：检查 24V 供电、CAN_H/CAN_L、120Ω 终端电阻、CAN 模式"
    fi

    log "CHECK" "Python 依赖与机械臂 SDK"
    [ -x "$PY" ] || die "虚拟环境未建立，先执行 ./rdk_x5/deploy.sh install"
    PYTHONPATH="$SDK_DIR" "$PY" - <<'PY'
import can
import piper_sdk
print("python-can :", can.__version__)
print("piper_sdk  :", piper_sdk.__file__)
PY

    log "CHECK" "灵巧手 ZLG 盒 / 掌心相机 / udev 规则"
    if command -v lsusb >/dev/null 2>&1; then
        lsusb -d 3068:0009 || warn "ZLG 盒未枚举（灵巧手链路不可用）"
    fi
    if compgen -G "/dev/video*" >/dev/null; then
        ls -l /dev/video* | head -5
    else
        warn "未发现 /dev/video*（掌心相机不可用，控制台可用 --no-cam 启动）"
    fi
    for r in 99-piper-can.rules 99-dexrobot-libusb.rules; do
        [ -f "/etc/udev/rules.d/$r" ] && echo "  udev $r : OK" || warn "  udev $r 未安装，执行 ./rdk_x5/deploy.sh hand-setup"
    done
    log "DONE" "check 完成。机械臂：./rdk_x5/deploy.sh run；灵巧手：./rdk_x5/deploy.sh hand"
}

# ---------------------------------------------------------------------------
# 启动程序（都不自动下发任何使能/运动指令）
# ---------------------------------------------------------------------------
cmd_run() {
    [ -x "$PY" ] || die "先执行 ./rdk_x5/deploy.sh install"
    sdk_check
    export PYTHONPATH="$SDK_DIR${PYTHONPATH:+:$PYTHONPATH}"
    export LANG=C.UTF-8 PYTHONIOENCODING=utf-8
    log "RUN" "启动 test_enable_toggle.py（默认 $CAN_ARM1；回车=使能翻转 / z=回零 / 1~6=转5° / q=退出）"
    exec "$PY" "$HERE/test_enable_toggle.py" --interface socketcan --channel "$CAN_ARM1" "$@"
}

cmd_hand() {
    [ -x "$PY" ] || die "先执行 ./rdk_x5/deploy.sh install"
    dex_check
    export LD_LIBRARY_PATH="$SDK_LIB:$DEX_LIB${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
    export PYTHONPATH="$DEX_DIR/dexhand_sdk_python${PYTHONPATH:+:$PYTHONPATH}"
    export LANG=C.UTF-8 PYTHONIOENCODING=utf-8
    log "HAND" "启动套袋控制台：--host 0.0.0.0 --adapter mini（浏览器开 http://<X5_IP>:5001）"
    exec "$PY" "$HERE/hand/bagging_console/bagging_console.py" \
        --host 0.0.0.0 --port 5001 --adapter mini "$@"
}

cmd_all() {
    cmd_install
    cmd_hand_setup
    cmd_can both
    cmd_check
    log "DONE" "all 完成。为安全起见不自动启动交互程序；请显式执行 run / hand"
}

case "${1:-}" in
    install)     shift; cmd_install "$@" ;;
    hand-setup)  shift; cmd_hand_setup "$@" ;;
    can)         shift; cmd_can "$@" ;;
    check)       shift; cmd_check "$@" ;;
    run)         shift; cmd_run "$@" ;;
    hand)        shift; cmd_hand "$@" ;;
    all)         shift; cmd_all "$@" ;;
    -h|--help|help) usage ;;
    "")      usage ;;
    *)       die "未知命令：$1（可用：install / hand-setup / can / check / run / hand / all）" ;;
esac
