# -*- coding: utf-8 -*-
"""
RDK X5 迁移生成器 —— jim-hand 分支版（在开发机 dpg-hackson 根目录执行，可重复运行）

    python rdk_x5/migrate.py                 # 从 cli/ 重新生成全部 Linux 迁移版
    python rdk_x5/migrate.py --check        # 只校验规则是否仍匹配，不写文件
    python rdk_x5/migrate.py --arm-only     # 只生成机械臂 4 个脚本
    python rdk_x5/migrate.py --hand-only    # 只生成灵巧手侧脚本

与旧版（master/ad970c3）的区别：
  1. jim-hand 把 cli/ 重构成 arm/ 与 hand/ 两个子目录，旧生成器源路径
     cli/*.py 已全部失配（实测 --check 报「缺少源文件」），这里改到新布局。
  2. 机械臂默认接口从 can0 / can_piper 改为按序列号固定的 can_arm1（第二臂 can_arm2）。
     can0 是板载 SPI TCAN，绝不能默认拿来驱动机械臂。
  3. 新增灵巧手侧迁移：control_fingers.py / read_finger_servo_status.py /
     bagging_console/*。核心修复是 aarch64 动态库缺 3 个触觉导出、
     SDK 搜索路径绑定板端布局、相机后端从 DShow 改 V4L2、Flask 绑定 0.0.0.0。
  4. check_can_adapter.py / check_dexhand021s_link.py 不迁移（纯 Windows zlgcan.dll
     诊断工具，Linux 上由 deploy.sh hand-setup 的符号校验与 lsusb 取代）。

设计原则（沿用旧版）：
  - cli/ 是唯一真源，rdk_x5/ 是生成物；改功能请改 cli/ 再跑本脚本。
  - 每条替换规则都带「出现次数」断言，源文件被改动导致规则失配时明确报错，
    不会静默生成半吊子迁移版。
  - 只改平台相关部分；业务逻辑与 cli/ 完全一致。
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
SRC_ARM = ROOT / "cli" / "arm"
SRC_HAND = ROOT / "cli" / "hand"
DST = ROOT / "rdk_x5"
DST_HAND = DST / "hand"


# --------------------------------------------------------------------------
# 规则工具
# --------------------------------------------------------------------------
def apply(src: Path, dst: Path, rules, check_only: bool) -> None:
    if not src.is_file():
        raise SystemExit(f"[FAIL] 缺少源文件: {src}")
    # read_text 使用 universal newlines：源文件是 CRLF 也会统一成 \n 参与匹配
    text = src.read_text(encoding="utf-8")
    for old, new, cnt in rules:
        n = text.count(old)
        if n != cnt:
            raise SystemExit(
                f"[FAIL] {src.name}: 规则期望 {cnt} 处、实际 {n} 处 -> {old[:76]!r}\n"
                f"       请检查 {src} 是否被改过，并同步更新 migrate.py 的规则"
            )
        text = text.replace(old, new)
    if check_only:
        print(f"[CHECK OK] {src.relative_to(ROOT)} -> {dst.relative_to(ROOT)}: {len(rules)} 条规则匹配")
        return
    dst.parent.mkdir(parents=True, exist_ok=True)
    with open(dst, "w", encoding="utf-8", newline="\n") as f:
        f.write(text)
    print(f"[OK] {dst.relative_to(ROOT)}: 应用 {len(rules)} 条规则（LF）")


def copy_static(src: Path, dst: Path, check_only: bool) -> None:
    if not src.is_file():
        raise SystemExit(f"[FAIL] 缺少静态文件: {src}")
    if check_only:
        print(f"[CHECK OK] {src.relative_to(ROOT)} -> {dst.relative_to(ROOT)}: 直接拷贝")
        return
    dst.parent.mkdir(parents=True, exist_ok=True)
    text = src.read_text(encoding="utf-8")
    with open(dst, "w", encoding="utf-8", newline="\n") as f:
        f.write(text)
    print(f"[OK] {dst.relative_to(ROOT)}: 直接拷贝（LF）")


SIGNAL_BLOCK = '''
class _ExitRequest(Exception):
    """收到 SIGTERM/SIGHUP 时抛出，让 main() 的 finally 执行自动失能。"""


def _on_signal(signum, frame):
    raise _ExitRequest(f"signal {signum}")


def _install_signal_handlers():
    # SSH 断连(SIGHUP)/systemd 停止(SIGTERM)也必须走失能链，不能让机械臂保持带电
    for name in ("SIGHUP", "SIGTERM"):
        num = getattr(signal, name, None)
        if num is not None:
            try:
                signal.signal(num, _on_signal)
            except (ValueError, OSError):
                pass
'''


# --------------------------------------------------------------------------
# 机械臂侧：cli/arm/*.py -> rdk_x5/*.py
# --------------------------------------------------------------------------
ARM_RULES: dict[str, list] = {
    "test_enable_toggle.py": [
        ("PIPER-X 使能/失能单独测试（回车 = OK 键，按一次翻转一次）",
         "PIPER-X 使能/失能/回零/单轴 5° 测试 —— RDK X5 迁移版（jim-hand / SocketCAN）", 1),
        ("""运行示例（在 dpg-hackson 根目录执行；Windows 默认 interface=agx_cando channel="0"）：
  python cli/arm/test_enable_toggle.py
  python cli/arm/test_enable_toggle.py --channel 0

前置条件（同 test_arm_comm.py）：
  - 完全退出松灵上位机（USB-CAN 设备同一时刻只能被一个程序占用）""",
         """运行示例（RDK X5 板端，工作目录 ~/piper_test/；默认 --channel can_arm1）：
  ./rdk_x5/deploy.sh can                                   # 激活两路固定命名接口
  python3 rdk_x5/test_enable_toggle.py --channel can_arm1  # 第一臂
  python3 rdk_x5/test_enable_toggle.py --channel can_arm2  # 第二臂
  ./rdk_x5/deploy.sh run --channel can_arm1               # 等价（deploy.sh 透传参数）

前置条件（同 test_arm_comm.py）：
  - 接口名必须按 USB 序列号绑定：can_arm1 / can_arm2；can0 是板载 SPI CAN，勿用
  - CAN 已激活为 1 Mbps 经典 CAN（禁止 fd on），两端 120Ω 终端电阻
  - 完全退出松灵上位机（USB-CAN 设备同一时刻只能被一个程序占用）""", 1),
        ("""def _default_iface():
    s = platform.system()
    if s == "Windows":
        return "agx_cando", "0"
    if s == "Linux":
        return "socketcan", "can0"
    if s == "Darwin":
        return "slcan", "/dev/ttyACM0"
    return "socketcan", "can0\"""",
         """def _default_iface():
    # RDK X5: 按 USB 序列号固定的第一臂接口；第二臂显式 --channel can_arm2
    # 绝不用 can0（板载 SPI TCAN）/ can1 / can2 / can_piper（会漂移或互换）
    return "socketcan", "can_arm1\"""", 1),
        ('    p.add_argument("--interface", default=iface, help="python-can 接口名")',
         '    p.add_argument("--interface", default=iface, help="python-can 接口名（RDK X5 固定 socketcan）")', 1),
        ('    p.add_argument("--channel", default=channel, help="CAN 通道 / 设备索引")',
         '    p.add_argument("--channel", default=channel, help="SocketCAN 固定接口名（can_arm1 / can_arm2）")', 1),
        ('    p.add_argument("--bitrate", type=int, default=BITRATE_DEFAULT, help="CAN 波特率")',
         '    p.add_argument("--bitrate", type=int, default=BITRATE_DEFAULT, help="CAN 波特率（实际由 ip link 设置）")', 1),
        ("脚本位于 cli/arm/，官方 SDK 源码在仓库根（piper_sdk/）",
         "脚本位于 rdk_x5/，官方 SDK 源码在 ~/piper_test/sdk/piper_sdk/（可用 --sdk-dir 指定）", 1),
        ('print("  排查：退出松灵上位机；确认 agx_cando 插件已安装；可试 --channel 1/2")',
         'print("  排查：./rdk_x5/deploy.sh can；ip -d link show can_arm1；确认 udev 规则已生效")', 1),
        ("import argparse\nimport platform\nimport struct",
         "import argparse\nimport platform\nimport signal\nimport struct", 1),
        ("MOVE_TIMEOUT_S = 15.0            # 单段 MOVE J 到位等待上限",
         "MOVE_TIMEOUT_S = 15.0            # 单段 MOVE J 到位等待上限\n" + SIGNAL_BLOCK, 1),
        ("def main() -> int:\n    _fix_console()\n    args = parse_args()",
         "def main() -> int:\n    _fix_console()\n    _install_signal_handlers()\n    args = parse_args()", 1),
        ("""    except (KeyboardInterrupt, EOFError):
        print()
        print("[EXIT] 收到 Ctrl+C / EOF")""",
         """    except (KeyboardInterrupt, EOFError, _ExitRequest) as e:
        print()
        print(f"[EXIT] 收到退出请求：{e or 'Ctrl+C / EOF'}")""", 1),
    ],

    "test_arm_comm.py": [
        ("PIPER-X 机械臂通信单独测试（不经过上位机，不下载/安装任何文件）",
         "PIPER-X 机械臂通信单独测试 —— RDK X5 迁移版（jim-hand / SocketCAN）", 1),
        ("""接口默认值（pyAgxArm 官方指南同款约定）：
  Windows  interface=agx_cando  channel="0"   （需 python-can-agx-cando 插件）
  Linux    interface=socketcan  channel="can0"
  macOS    interface=slcan      channel="/dev/ttyACM0\"""",
         """接口默认值（RDK X5）：
  interface=socketcan  channel="can_arm1"   （第一臂，按 USB 序列号固定）
  第二臂显式 --channel can_arm2；can0 是板载 SPI CAN，勿用
  1 Mbps 经典 CAN，禁止 fd on；用 ./rdk_x5/deploy.sh can 激活""", 1),
        ("""运行示例（PowerShell，在 dpg-hackson 根目录执行）：
  python cli/arm/test_arm_comm.py
  python cli/arm/test_arm_comm.py --raw-only --duration 3
  python cli/arm/test_arm_comm.py --sdk-only --channel 0
  python cli/arm/test_arm_comm.py --enable-test""",
         """运行示例（RDK X5 板端，工作目录 ~/piper_test/）：
  python3 rdk_x5/test_arm_comm.py --channel can_arm1
  python3 rdk_x5/test_arm_comm.py --raw-only --duration 3 --channel can_arm2
  python3 rdk_x5/test_arm_comm.py --sdk-only --channel can_arm1
  python3 rdk_x5/test_arm_comm.py --enable-test --channel can_arm1""", 1),
        ("  - 依赖已由你手动下载并本地安装，见 requirements.txt",
         "  - 依赖由 ./rdk_x5/deploy.sh install 安装（python-can / typing_extensions / can-utils）", 1),
        ("""def _default_iface():
    s = platform.system()
    if s == "Windows":
        return "agx_cando", "0"
    if s == "Linux":
        return "socketcan", "can0"
    if s == "Darwin":
        return "slcan", "/dev/ttyACM0"
    return "socketcan", "can0\"""",
         """def _default_iface():
    # RDK X5: 按 USB 序列号固定的第一臂接口；第二臂显式 --channel can_arm2
    return "socketcan", "can_arm1\"""", 1),
        ('    p.add_argument("--interface", default=iface, help="python-can 接口名")',
         '    p.add_argument("--interface", default=iface, help="python-can 接口名（RDK X5 固定 socketcan）")', 1),
        ('    p.add_argument("--channel", default=channel, help="CAN 通道 / 设备索引")',
         '    p.add_argument("--channel", default=channel, help="SocketCAN 固定接口名（can_arm1 / can_arm2）")', 1),
        ("脚本位于 cli/arm/，官方 SDK 源码在仓库根（piper_sdk/）",
         "脚本位于 rdk_x5/，官方 SDK 源码在 ~/piper_test/sdk/piper_sdk/（可用 --sdk-dir 指定）", 1),
        ('print("  python-can  : 未安装 -> 请先安装（见 requirements.txt）")',
         'print("  python-can  : 未安装 -> 执行 ./rdk_x5/deploy.sh install")', 1),
        ("""        print("   - Windows：确认已本地安装 python-can-agx-cando 插件（cando.dll 随包提供）")
        print("   - 确认已完全退出松灵上位机，USB-CAN 设备没有被独占")
        print("   - 确认设备管理器里 USB-CAN 模块正常枚举；可试 --channel 1 / 2 换设备索引")
        print("   - Linux：先执行 sudo ip link set can0 up type can bitrate 1000000")""",
         """        print("   - 执行 ./rdk_x5/deploy.sh can 激活 CAN（1 Mbps 经典帧，禁止 fd on）")
        print("   - ip -details link show can_arm1 确认 state UP / bitrate 1000000")
        print("   - 确认机械臂 24V 上电、CAN_H/CAN_L 接线与两端 120Ω 终端电阻")
        print("   - 接口名按 udev 规则固定；确认 99-piper-can.rules 已生效")""", 1),
        ("""        print("   - Windows 下若报未知接口 agx_cando，说明 python-can-agx-cando 插件未本地安装")
        print("   - 确认已完全退出松灵上位机；设备索引可试 --channel 1 / 2")
        print("   - Linux 下先激活：bash piper_sdk/piper_sdk/can_activate.sh can0 1000000")""",
         """        print("   - 执行 ./rdk_x5/deploy.sh can 激活 CAN 后重试（勿用 can_activate.sh）")
        print("   - 检查 SDK 源码：ls ~/piper_test/sdk/piper_sdk/piper_sdk/__init__.py")
        print("   - 接口名用 can_arm1 / can_arm2，不要写 can0 / can1 / can2 / can_piper")""", 1),
    ],

    "read_joint_status.py": [
        ("读取 PiPER-X 六个关节的全部状态，字段与上位机「关节参数窗口」一一对应。",
         "读取 PiPER-X 六个关节的全部状态 —— RDK X5 迁移版（jim-hand / SocketCAN）。\n"
         "字段与上位机「关节参数窗口」一一对应。", 1),
        ("""用法（PowerShell，在 dpg-hackson 根目录执行；需先退出松灵上位机、机械臂 24V 供电并处于 CAN 模式）：
    python cli/arm/read_joint_status.py                     # 单次读取，打印表格
    python cli/arm/read_joint_status.py --watch             # 连续刷新（Ctrl+C 退出）
    python cli/arm/read_joint_status.py --watch --json      # 每行一条 JSON，便于接入 OPC UA / 采集程序
    python cli/arm/read_joint_status.py --demo              # 无需硬件，用样例数据验证显示
    python cli/arm/read_joint_status.py --channel 1         # 指定 USB-CAN 设备索引
    python cli/arm/read_joint_status.py --interface socketcan --channel can0   # Linux""",
         """用法（RDK X5 / bash，工作目录 ~/piper_test/；机械臂 24V 供电并处于 CAN 模式）：
    python3 rdk_x5/read_joint_status.py --demo                        # 无需硬件，验证显示
    python3 rdk_x5/read_joint_status.py --channel can_arm1            # 第一臂，单次读取
    python3 rdk_x5/read_joint_status.py --channel can_arm2 --watch    # 第二臂，连续刷新
    python3 rdk_x5/read_joint_status.py --channel can_arm1 --watch --json  # JSON Lines
    ./rdk_x5/deploy.sh can                                           # 首次先激活两路 CAN""", 1),
        ("""def _default_iface():
    system = platform.system()
    if system == "Windows":
        return "agx_cando", "0"
    if system == "Darwin":
        return "slcan", "/dev/ttyACM0"
    return "socketcan", "can0\"""",
         """def _default_iface():
    # RDK X5: 按 USB 序列号固定的第一臂接口；第二臂显式 --channel can_arm2
    return "socketcan", "can_arm1\"""", 1),
        ('    p.add_argument("--interface", default=iface, help="python-can 接口名")',
         '    p.add_argument("--interface", default=iface, help="python-can 接口名（RDK X5 固定 socketcan）")', 1),
        ('    p.add_argument("--channel", default=channel, help="CAN 通道 / 设备索引")',
         '    p.add_argument("--channel", default=channel, help="SocketCAN 固定接口名（can_arm1 / can_arm2）")', 1),
        ("脚本位于 cli/arm/，官方 SDK 源码在仓库根（piper_sdk/）",
         "脚本位于 rdk_x5/，官方 SDK 源码在 ~/piper_test/sdk/piper_sdk/（可用 --sdk-dir 指定）", 1),
    ],

    "read_arm_status_motion.py": [
        ("复用同目录 read_joint_status.py 的状态部分",
         "复用同目录 read_joint_status.py 的状态部分（RDK X5 迁移版 / can_arm1）", 1),
        ("用法（PowerShell，当前目录为 dpg-hackson 根目录，先退出松灵上位机）：",
         "用法（RDK X5 / bash，工作目录 ~/piper_test/，先退出松灵上位机）：", 1),
        ("python cli/arm/read_arm_status_motion.py",
         "python3 rdk_x5/read_arm_status_motion.py", 7),
        ('    p.add_argument("--interface", default=iface, help="python-can 接口名")',
         '    p.add_argument("--interface", default=iface, help="python-can 接口名（RDK X5 固定 socketcan）")', 1),
        ('    p.add_argument("--channel", default=channel, help="CAN 通道 / 设备索引")',
         '    p.add_argument("--channel", default=channel, help="SocketCAN 固定接口名（can_arm1 / can_arm2）")', 1),
    ],
}


# --------------------------------------------------------------------------
# 灵巧手侧：cli/hand/*.py -> rdk_x5/hand/*.py
# --------------------------------------------------------------------------
HAND_LINUX_FIX = '''    # RDK X5 / aarch64：官方 Python SDK 子模块 cpp/sdk 的 libdexhand.so 缺 3 个
    # 触觉增量导出（与 Windows 上踩过的坑相同）。deploy.sh hand-setup 会把完整版
    # 覆盖到 cpp/sdk 目录；这里再用绝对路径加载一次完整库，作为双保险。
    _full = os.path.join(SDK_BASE, "dexhand_sdk_cpp", "lib", "linux",
                         "aarch64" if platform.machine() not in ("x86_64", "AMD64") else "x86_64",
                         "libdexhand.so")
    if os.path.exists(_full):
        from ctypes import CDLL, RTLD_GLOBAL
        for dep in ("libusb-1.0.so", "libserial.so", "libusbcanfd.so"):
            _p = os.path.join(os.path.dirname(_full), dep)
            if os.path.exists(_p):
                try:
                    CDLL(_p, mode=RTLD_GLOBAL)
                except OSError:
                    pass
        _dh.LibDexHand = CDLL(_full, mode=RTLD_GLOBAL)
        LIB_INFO["lib"] = os.path.relpath(_full, ROOT)
    else:
        LIB_INFO["lib"] = os.path.relpath(_prepare_linux(), ROOT)
        LIB_INFO["warning"] = "未找到完整版 libdexhand.so，触觉增量接口可能缺失"'''

HAND_RULES: dict[str, tuple[str, list]] = {
    "control_fingers.py": ("control_fingers.py", [
        ("ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))  # cli/hand -> 仓库根",
         "ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))  # rdk_x5/hand -> ~/piper_test", 1),
        ("""if SYSTEM == "Windows":
    _latest = _prepare_windows()
    if os.path.exists(_latest):
        from ctypes import CDLL
        _dh.LibDexHand = CDLL(_latest)
        LIB_INFO["lib"] = os.path.relpath(_latest, ROOT)
    else:
        LIB_INFO["lib"] = "dexhand_sdk_python/cpp/sdk/lib/windows/dexhand.dll (旧版)"
else:
    LIB_INFO["lib"] = os.path.relpath(_prepare_linux(), ROOT)""",
         """if SYSTEM == "Windows":
    _latest = _prepare_windows()
    if os.path.exists(_latest):
        from ctypes import CDLL
        _dh.LibDexHand = CDLL(_latest)
        LIB_INFO["lib"] = os.path.relpath(_latest, ROOT)
    else:
        LIB_INFO["lib"] = "dexhand_sdk_python/cpp/sdk/lib/windows/dexhand.dll (旧版)"
else:
""" + HAND_LINUX_FIX, 1),
    ]),
    "read_finger_servo_status.py": ("read_finger_servo_status.py", [
        ("ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))  # cli/hand -> 仓库根",
         "ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))  # rdk_x5/hand -> ~/piper_test", 1),
        ("""if SYSTEM == "Windows":
    _win, _latest = _prepare_windows()
    if os.path.exists(_latest):
        from ctypes import CDLL
        _dh.LibDexHand = CDLL(_latest)
        LIB_INFO["lib"] = os.path.relpath(_latest, ROOT)
    else:
        LIB_INFO["lib"] = "dexhand_sdk_python/cpp/sdk/lib/windows/dexhand.dll (旧版)"
else:
    _libdir, _so = _prepare_linux()
    LIB_INFO["lib"] = os.path.relpath(_so, ROOT)""",
         """if SYSTEM == "Windows":
    _win, _latest = _prepare_windows()
    if os.path.exists(_latest):
        from ctypes import CDLL
        _dh.LibDexHand = CDLL(_latest)
        LIB_INFO["lib"] = os.path.relpath(_latest, ROOT)
    else:
        LIB_INFO["lib"] = "dexhand_sdk_python/cpp/sdk/lib/windows/dexhand.dll (旧版)"
else:
    _libdir, _so = _prepare_linux()
    # RDK X5 / aarch64：cpp/sdk 的库缺 3 个触觉增量导出，改用完整版
    _full = os.path.join(ROOT, "sdk", "dexrobot", "dexhand_sdk_cpp", "lib", "linux",
                         "aarch64" if platform.machine() not in ("x86_64", "AMD64") else "x86_64",
                         "libdexhand.so")
    if os.path.exists(_full):
        from ctypes import CDLL, RTLD_GLOBAL
        for dep in ("libusb-1.0.so", "libserial.so", "libusbcanfd.so"):
            _p = os.path.join(os.path.dirname(_full), dep)
            if os.path.exists(_p):
                try:
                    CDLL(_p, mode=RTLD_GLOBAL)
                except OSError:
                    pass
        _dh.LibDexHand = CDLL(_full, mode=RTLD_GLOBAL)
        LIB_INFO["lib"] = os.path.relpath(_full, ROOT)
    else:
        LIB_INFO["lib"] = os.path.relpath(_so, ROOT)
        LIB_INFO["warning"] = "未找到完整版 libdexhand.so，触觉增量接口可能缺失" """, 1),
    ]),
    "bagging_console/bagging_console.py": ("bagging_console/bagging_console.py", [
        ("  python bagging_console.py                    # 连真实手 + 相机，http://127.0.0.1:5001",
         "  python3 bagging_console.py                   # RDK X5：--host 0.0.0.0，浏览器开 http://<X5_IP>:5001", 1),
        ("""def sdk_candidates(explicit: str | None):
    out = []
    if explicit:
        out.append(Path(explicit))
    env = os.environ.get("DEXHAND_SDK")
    if env:
        out.append(Path(env))
    # 1) 与本目录同级的参考仓库（原 hand_web.py 布局）
    out.append(HERE.parent / "ddc2026-dual-arm-grape-packing" / "dexrobot" / "dexhand_sdk_python")
    # 2) D-robot 资料库中的参考仓库
    out.append(Path(r"D:\\000-code-ws\\D-robot\\灵巧智能三指\\ddc2026-dual-arm-grape-packing"
                    r"\\dexrobot\\dexhand_sdk_python"))
    return [p for p in out if str(p) and p.is_dir()]""",
         """def sdk_candidates(explicit: str | None):
    out = []
    if explicit:
        out.append(Path(explicit))
    env = os.environ.get("DEXHAND_SDK")
    if env:
        out.append(Path(env))
    # 板端标准布局：~/piper_test/sdk/dexrobot/dexhand_sdk_python
    # HERE = ~/piper_test/rdk_x5/hand/bagging_console，上溯三级即 ~/piper_test
    base = HERE.parent.parent.parent
    out.append(base / "sdk" / "dexrobot" / "dexhand_sdk_python")
    out.append(base / "sdk" / "dexrobot" / "dexhand_sdk_python")
    # 开发机旧布局（保留兼容）
    out.append(HERE.parent / "ddc2026-dual-arm-grape-packing" / "dexrobot" / "dexhand_sdk_python")
    out.append(Path(r"D:\\000-code-ws\\D-robot\\灵巧智能三指\\ddc2026-dual-arm-grape-packing"
                    r"\\dexrobot\\dexhand_sdk_python"))
    return [p for p in out if str(p) and p.is_dir()]""", 1),
        ("""        else:
            if CPP_LIB is None:
                raise FileNotFoundError("linux 下未找到 libdexhand.so")
            _prepare_linux(CPP_LIB)
            LIB_INFO["lib"] = str(CPP_LIB)""",
         """        else:
            if CPP_LIB is None:
                raise FileNotFoundError("linux 下未找到 libdexhand.so")
            _prepare_linux(CPP_LIB)
            # RDK X5 / aarch64：CPP_LIB 已是 dexhand_sdk_cpp 的完整版，
            # 但 Python SDK 在 import 时加载的是 cpp/sdk 的缺接口旧库，必须显式替换
            from ctypes import CDLL, RTLD_GLOBAL
            _dh.LibDexHand = CDLL(str(CPP_LIB), mode=RTLD_GLOBAL)
            LIB_INFO["lib"] = str(CPP_LIB)""", 1),
        ("""BACKENDS = {"dshow": 0 if not HAS_CV else cv2.CAP_DSHOW,
            "msmf": 0 if not HAS_CV else cv2.CAP_MSMF,
            "any": 0 if not HAS_CV else cv2.CAP_ANY}""",
         """# RDK X5 走 V4L2；DShow/MSMF 是 Windows 专用，保留仅为兼容旧参数
BACKENDS = {"any": 0 if not HAS_CV else cv2.CAP_ANY,
            "v4l2": 0 if not HAS_CV else getattr(cv2, "CAP_V4L2", cv2.CAP_ANY),
            "dshow": 0 if not HAS_CV else getattr(cv2, "CAP_DSHOW", cv2.CAP_ANY),
            "msmf": 0 if not HAS_CV else getattr(cv2, "CAP_MSMF", cv2.CAP_ANY)}""", 1),
        ('    def __init__(self, index=0, backend_key="dshow", width=0, height=0):',
         '    def __init__(self, index=0, backend_key="any", width=0, height=0):', 1),
        ("        cap = cv2.VideoCapture(i, cv2.CAP_DSHOW)",
         "        cap = cv2.VideoCapture(i, cv2.CAP_ANY)", 1),
        ('    print("=== 视频设备枚举（DShow）===")',
         '    print("=== 视频设备枚举（V4L2 / /dev/video*）===")', 1),
        ('    ap.add_argument("--host", default="127.0.0.1")',
         '    ap.add_argument("--host", default="0.0.0.0", help="板端需 0.0.0.0 才能从开发机访问")', 1),
        ('    ap.add_argument("--cam-backend", default="dshow", choices=list(BACKENDS))',
         '    ap.add_argument("--cam-backend", default="any", choices=list(BACKENDS))', 1),
    ]),
    "bagging_console/README.md": ("bagging_console/README.md", [
        ("python bagging_console.py", "python3 bagging_console.py", 6),
        ("打开 http://127.0.0.1:5001",
         "板端启动后浏览器打开 http://&lt;X5_IP&gt;:5001（迁移版默认 --host 0.0.0.0）\n\n"
         "> **RDK X5 注意**：① CAN 盒型号用 `--adapter mini`（ZLG USBCANFD-100U-mini，USB 1-1.1）；"
         "② 相机走 V4L2，`--cam-backend any` / `--list-cam` 枚举 `/dev/video*`；"
         "③ 灵巧手 SDK 放 `~/piper_test/sdk/dexrobot/`，部署前先跑 `./rdk_x5/deploy.sh hand-setup`"
         "（写 udev 权限 + 覆盖完整版 aarch64 库 + 装 flask/opencv/numpy）。", 1),
    ]),
}

STATIC_FILES = [
    (SRC_HAND / "bagging_console" / "phases.json", DST_HAND / "bagging_console" / "phases.json"),
    (SRC_HAND / "bagging_console" / "static" / "index.html", DST_HAND / "bagging_console" / "static" / "index.html"),
]


def main() -> int:
    ap = argparse.ArgumentParser(description="生成 RDK X5（jim-hand 分支）迁移版程序")
    ap.add_argument("--check", action="store_true", help="只校验规则匹配，不写文件")
    ap.add_argument("--arm-only", action="store_true", help="只生成机械臂侧")
    ap.add_argument("--hand-only", action="store_true", help="只生成灵巧手侧")
    args = ap.parse_args()

    if args.arm_only and args.hand_only:
        raise SystemExit("[FAIL] --arm-only 与 --hand-only 不能同时指定")

    jobs = []
    if not args.hand_only:
        for fn, rules in ARM_RULES.items():
            jobs.append((SRC_ARM / fn, DST / fn, rules))
    if not args.arm_only:
        for src_rel, (dst_rel, rules) in HAND_RULES.items():
            jobs.append((SRC_HAND / src_rel, DST_HAND / dst_rel, rules))

    for src, dst, rules in jobs:
        apply(src, dst, rules, args.check)
    if not args.arm_only:
        for src, dst in STATIC_FILES:
            copy_static(src, dst, args.check)

    if args.check:
        print(f"\n[CHECK DONE] {len(jobs)} 个生成任务 + {0 if args.arm_only else len(STATIC_FILES)} 个静态文件全部匹配")
    else:
        print(f"\n完成：{len(jobs)} 个生成文件 + {0 if args.arm_only else len(STATIC_FILES)} 个静态文件。")
        print("未迁移：check_can_adapter.py / check_dexhand021s_link.py（纯 Windows zlgcan.dll 诊断工具）")
        print("下一步：scp -r rdk_x5 sdk/piper_sdk sdk/dexrobot 到板端 ~/piper_test/sdk/，再跑 ./rdk_x5/deploy.sh")
    return 0


if __name__ == "__main__":
    sys.exit(main())
