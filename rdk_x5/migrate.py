# -*- coding: utf-8 -*-
"""
RDK X5 迁移生成器（在开发机 dpg-hackson 根目录执行，可重复运行）

    python rdk_x5/migrate.py            # 从 self_written/ 重新生成 rdk_x5/ 下的 4 个 Linux 版脚本
    python rdk_x5/migrate.py --check    # 只校验源文件内容是否仍匹配，不写文件

设计原则：
  - self_written/ 是 Windows 开发版（唯一真源），rdk_x5/ 是 Linux 迁移版（生成物）；
    以后改了功能，改 self_written/ 再跑一次本脚本即可，不要直接手改 rdk_x5/*.py。
  - 每条替换规则都做「出现次数」断言，源文件被改动导致规则失配时会明确报错，
    不会静默生成半吊子迁移版。
  - 只改平台相关部分：CAN 后端默认值、帮助文本、命令行示例、排错提示、
    SDK 目录注释、以及 test_enable_toggle.py 的 SIGTERM/SIGHUP 自动失能。
    业务逻辑（使能/失能/回零/1~6 轴 5°/状态读取）与 self_written/ 完全一致。
"""
import argparse
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
SRC = ROOT / "self_written"
DST = ROOT / "rdk_x5"


def apply(fn, rules, check_only=False):
    src = SRC / fn
    dst = DST / fn
    if not src.is_file():
        raise SystemExit(f"[FAIL] 缺少源文件: {src}")
    text = src.read_text(encoding="utf-8")
    for old, new, cnt in rules:
        n = text.count(old)
        if n != cnt:
            raise SystemExit(
                f"[FAIL] {fn}: 规则期望 {cnt} 处、实际 {n} 处 -> {old[:70]!r}\n"
                f"       请检查 self_written/{fn} 是否被改过，并同步更新 migrate.py 的规则"
            )
        text = text.replace(old, new)
    if check_only:
        print(f"[CHECK OK] {fn}: {len(rules)} 条规则全部匹配")
        return
    DST.mkdir(parents=True, exist_ok=True)
    with open(dst, "w", encoding="utf-8", newline="\n") as f:
        f.write(text)
    print(f"[OK] {fn}: 应用 {len(rules)} 条规则 -> rdk_x5/{fn}")


RULES = {
    "test_enable_toggle.py": [
        ("PIPER-X 使能/失能单独测试（回车 = OK 键，按一次翻转一次）",
         "PIPER-X 使能/失能/回零/单轴 5° 测试 —— RDK X5 迁移版（Ubuntu 22.04 + SocketCAN）", 1),
        ("""运行示例（在 dpg-hackson 根目录执行；Windows 默认 interface=agx_cando channel="0"）：
  python self_written/test_enable_toggle.py
  python self_written/test_enable_toggle.py --channel 0

前置条件（同 test_arm_comm.py）：
  - 完全退出松灵上位机（USB-CAN 设备同一时刻只能被一个程序占用）""",
         """运行示例（RDK X5 板端，工作目录 ~/piper_test/）：
  ./rdk_x5/deploy.sh all                                    # 一键：装依赖+激活CAN+自检+启动
  python3 rdk_x5/test_enable_toggle.py --channel can0
  python3 rdk_x5/test_enable_toggle.py --channel can_piper   # 用 can_activate.sh 固定接口名后

前置条件（同 test_arm_comm.py）：
  - CAN 已激活为 1 Mbps 经典 CAN（禁止 fd on），两端 120Ω 终端电阻：
      ./rdk_x5/deploy.sh can  或  sudo ip link set can0 up type can bitrate 1000000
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
    # RDK X5: Ubuntu 22.04 原生 SocketCAN；接口名可用 --channel 覆盖
    return "socketcan", "can0\"""", 1),
        ("""    p.add_argument("--interface", default=iface, help="python-can 接口名")
    p.add_argument("--channel", default=channel, help="CAN 通道 / 设备索引")
    p.add_argument("--bitrate", type=int, default=BITRATE_DEFAULT, help="CAN 波特率")
    p.add_argument("--sdk-dir", default="", help="piper_sdk 源码根目录（留空则自动在本目录查找）")""",
         """    p.add_argument("--interface", default=iface, help="python-can 接口名（RDK X5 固定 socketcan）")
    p.add_argument("--channel", default=channel, help="SocketCAN 接口名（can0 / can_piper）")
    p.add_argument("--bitrate", type=int, default=BITRATE_DEFAULT, help="CAN 波特率（实际由 ip link 设置）")
    p.add_argument("--sdk-dir", default="", help="piper_sdk 源码根目录（留空则在本目录/上一级目录查找）")""", 1),
        ("# 脚本位于 self_written/，官方 SDK 源码在上一级目录（piper_sdk/）",
         "# 脚本位于 rdk_x5/，官方 SDK 源码在上一级目录（piper_sdk/）", 1),
        ('print("  排查：退出松灵上位机；确认 agx_cando 插件已安装；可试 --channel 1/2")',
         'print("  排查：./rdk_x5/deploy.sh can 激活 CAN；ip -details link show can0；candump can0")', 1),
        ("""import argparse
import platform
import struct""",
         """import argparse
import platform
import signal
import struct""", 1),
        ("MOVE_TIMEOUT_S = 15.0            # 单段 MOVE J 到位等待上限",
         '''MOVE_TIMEOUT_S = 15.0            # 单段 MOVE J 到位等待上限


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
                pass''', 1),
        ("""def main() -> int:
    _fix_console()
    args = parse_args()""",
         """def main() -> int:
    _fix_console()
    _install_signal_handlers()
    args = parse_args()""", 1),
        ("""    except (KeyboardInterrupt, EOFError):
        print()
        print("[EXIT] 收到 Ctrl+C / EOF")""",
         """    except (KeyboardInterrupt, EOFError, _ExitRequest) as e:
        print()
        print(f"[EXIT] 收到退出请求：{e or 'Ctrl+C / EOF'}")""", 1),
    ],

    "test_arm_comm.py": [
        ("PIPER-X 机械臂通信单独测试（不经过上位机，不下载/安装任何文件）",
         "PIPER-X 机械臂通信单独测试 —— RDK X5 迁移版（Ubuntu 22.04 + SocketCAN）", 1),
        ("""接口默认值（pyAgxArm 官方指南同款约定）：
  Windows  interface=agx_cando  channel="0"   （需 python-can-agx-cando 插件）
  Linux    interface=socketcan  channel="can0"
  macOS    interface=slcan      channel="/dev/ttyACM0\"""",
         """接口默认值（RDK X5）：
  interface=socketcan  channel="can0"   （1 Mbps 经典 CAN，禁止 fd on）
  用 ./rdk_x5/deploy.sh can 激活；多接口时用 --channel can_piper 指定""", 1),
        ("""运行示例（PowerShell，在 dpg-hackson 根目录执行）：
  python self_written/test_arm_comm.py
  python self_written/test_arm_comm.py --raw-only --duration 3
  python self_written/test_arm_comm.py --sdk-only --channel 0
  python self_written/test_arm_comm.py --enable-test""",
         """运行示例（RDK X5 板端，工作目录 ~/piper_test/）：
  ./rdk_x5/deploy.sh all                          # 一键装依赖+激活CAN+自检
  python3 rdk_x5/test_arm_comm.py
  python3 rdk_x5/test_arm_comm.py --raw-only --duration 3
  python3 rdk_x5/test_arm_comm.py --sdk-only --channel can0
  python3 rdk_x5/test_arm_comm.py --enable-test""", 1),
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
    # RDK X5: Ubuntu 22.04 原生 SocketCAN；接口名可用 --channel 覆盖
    return "socketcan", "can0\"""", 1),
        ("""    p.add_argument("--interface", default=iface, help="python-can 接口名")
    p.add_argument("--channel", default=channel, help="CAN 通道 / 设备索引")""",
         """    p.add_argument("--interface", default=iface, help="python-can 接口名（RDK X5 固定 socketcan）")
    p.add_argument("--channel", default=channel, help="SocketCAN 接口名（can0 / can_piper）")""", 1),
        ("# 脚本位于 self_written/，官方 SDK 源码在上一级目录（piper_sdk/）",
         "# 脚本位于 rdk_x5/，官方 SDK 源码在上一级目录（piper_sdk/）", 1),
        ('print("  python-can  : 未安装 -> 请先安装（见 requirements.txt）")',
         'print("  python-can  : 未安装 -> 执行 ./rdk_x5/deploy.sh install")', 1),
        ("""        print("  排查建议：")
        print("   - Windows：确认已本地安装 python-can-agx-cando 插件（cando.dll 随包提供）")
        print("   - 确认已完全退出松灵上位机，USB-CAN 设备没有被独占")
        print("   - 确认设备管理器里 USB-CAN 模块正常枚举；可试 --channel 1 / 2 换设备索引")
        print("   - Linux：先执行 sudo ip link set can0 up type can bitrate 1000000")""",
         """        print("  排查建议：")
        print("   - 执行 ./rdk_x5/deploy.sh can 激活 CAN（1 Mbps 经典帧，禁止 fd on）")
        print("   - ip -details link show can0 确认 state UP / bitrate 1000000")
        print("   - 确认机械臂 24V 上电、CAN_H/CAN_L 接线与两端 120Ω 终端电阻")
        print("   - interface 名称不对时用 --channel can_piper 指定")""", 1),
        ("""        print("  排查建议：")
        print("   - Windows 下若报未知接口 agx_cando，说明 python-can-agx-cando 插件未本地安装")
        print("   - 确认已完全退出松灵上位机；设备索引可试 --channel 1 / 2")
        print("   - Linux 下先激活：bash piper_sdk/piper_sdk/can_activate.sh can0 1000000")""",
         """        print("  排查建议：")
        print("   - 执行 ./rdk_x5/deploy.sh can 激活 CAN 后重试")
        print("   - 检查 SDK 源码：ls ../piper_sdk/piper_sdk/__init__.py")
        print("   - 板载 CAN FD 需加载 m_can/tcan4x5x，且不要开启 fd on")""", 1),
    ],

    "read_joint_status.py": [
        ("读取 PiPER-X 六个关节的全部状态，字段与上位机「关节参数窗口」一一对应。",
         "读取 PiPER-X 六个关节的全部状态 —— RDK X5 迁移版（Ubuntu 22.04 + SocketCAN）。\n"
         "字段与上位机「关节参数窗口」一一对应。", 1),
        ("""用法（PowerShell，在 dpg-hackson 根目录执行；需先退出松灵上位机、机械臂 24V 供电并处于 CAN 模式）：
    python self_written/read_joint_status.py                     # 单次读取，打印表格
    python self_written/read_joint_status.py --watch             # 连续刷新（Ctrl+C 退出）
    python self_written/read_joint_status.py --watch --json      # 每行一条 JSON，便于接入 OPC UA / 采集程序
    python self_written/read_joint_status.py --demo              # 无需硬件，用样例数据验证显示
    python self_written/read_joint_status.py --channel 1         # 指定 USB-CAN 设备索引
    python self_written/read_joint_status.py --interface socketcan --channel can0   # Linux""",
         """用法（RDK X5 / bash，工作目录 ~/piper_test/；机械臂 24V 供电并处于 CAN 模式）：
    python3 rdk_x5/read_joint_status.py --demo                   # 无需硬件，验证显示
    python3 rdk_x5/read_joint_status.py                          # 单次读取，打印表格
    python3 rdk_x5/read_joint_status.py --watch                  # 连续刷新（Ctrl+C 退出）
    python3 rdk_x5/read_joint_status.py --watch --json           # JSON Lines，便于接 OPC UA
    python3 rdk_x5/read_joint_status.py --channel can_piper      # 指定 SocketCAN 接口名
    ./rdk_x5/deploy.sh can                                       # 首次先激活 CAN""", 1),
        ("""def _default_iface():
    system = platform.system()
    if system == "Windows":
        return "agx_cando", "0"
    if system == "Darwin":
        return "slcan", "/dev/ttyACM0"
    return "socketcan", "can0\"""",
         """def _default_iface():
    # RDK X5: Ubuntu 22.04 原生 SocketCAN；接口名可用 --channel 覆盖
    return "socketcan", "can0\"""", 1),
        ("""    p.add_argument("--interface", default=iface, help="python-can 接口名")
    p.add_argument("--channel", default=channel, help="CAN 通道 / 设备索引")""",
         """    p.add_argument("--interface", default=iface, help="python-can 接口名（RDK X5 固定 socketcan）")
    p.add_argument("--channel", default=channel, help="SocketCAN 接口名（can0 / can_piper）")""", 1),
        ("# 脚本位于 self_written/，官方 SDK 源码在上一级目录（piper_sdk/）",
         "# 脚本位于 rdk_x5/，官方 SDK 源码在上一级目录（piper_sdk/）", 1),
    ],

    "read_arm_status_motion.py": [
        ("复用同目录 read_joint_status.py 的状态部分",
         "复用同目录 read_joint_status.py 的状态部分（RDK X5 迁移版）", 1),
        ("用法（PowerShell，当前目录为 dpg-hackson 根目录，先退出松灵上位机）：",
         "用法（RDK X5 / bash，工作目录 ~/piper_test/，先退出松灵上位机）：", 1),
        ("python self_written/read_arm_status_motion.py",
         "python3 rdk_x5/read_arm_status_motion.py", 7),
        ("""    p.add_argument("--interface", default=iface, help="python-can 接口名")
    p.add_argument("--channel", default=channel, help="CAN 通道 / 设备索引")""",
         """    p.add_argument("--interface", default=iface, help="python-can 接口名（RDK X5 固定 socketcan）")
    p.add_argument("--channel", default=channel, help="SocketCAN 接口名（can0 / can_piper）")""", 1),
    ],
}


def main():
    ap = argparse.ArgumentParser(description="生成 RDK X5 迁移版程序")
    ap.add_argument("--check", action="store_true", help="只校验规则匹配，不写文件")
    args = ap.parse_args()
    for fn, rules in RULES.items():
        apply(fn, rules, args.check)
    print("完成。rdk_x5/ 下的 4 个 .py 为 Linux 迁移版，deploy.sh 为板端一键脚本。")
    return 0


if __name__ == "__main__":
    sys.exit(main())
