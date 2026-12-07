# -*- coding: utf-8 -*-
"""
PIPER-X 整臂模式切换：待机模式(0x00) -> CAN 指令控制模式(0x01)。

用途：用过拖动示教后，机械臂无法直接接受指令时，按产品手册 3.1.3 注意事项 5
      先下发待机模式，再下发 CAN 模式；每步都回读 0x2A1 确认生效。
注意：
  - 本脚本只发 0x151 模式控制帧，不上使能、不下使能、不发运动指令。
  - 示教指示灯必须处于长灭/拖动示教停止状态；若检测到示教记录/复现/暂停等
    活跃状态，脚本会拒绝切换并提示先按末端按钮退出示教。
  - 同一路 CAN 不能被松灵上位机或其他程序同时占用。

运行示例（在 dpg-hackson 根目录执行；Windows 默认 agx_cando 设备索引 0/1）：
  python cli/switch_arm_mode.py --arm 1
  python cli/switch_arm_mode.py --arm 2
  python cli/switch_arm_mode.py --arm 2 --channel 1
  python cli/switch_arm_mode.py --arm 1 --dry-run

前置条件：
  - 机械臂 24V 供电，示教指示灯长灭；
  - 已完全退出松灵上位机，且机械臂处于从臂模式；
  - Windows 已安装 python-can / python-can-agx-cando / piper_sdk 源码。
"""
import argparse
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
BITRATE_DEFAULT = 1_000_000

# 本地开发机：agx_cando 的设备索引；板端版由 migrate.py 改为 can_arm1/can_arm2
ARM_CHANNELS = {"1": "0", "2": "1"}

MODE_STANDBY = 0x00
MODE_CAN = 0x01
MOVE_J = 0x01
MIT_POS_VEL = 0x00

CTRL_MODE_NAME = {
    0x00: "待机", 0x01: "CAN指令控制", 0x02: "示教", 0x03: "以太网",
    0x04: "wifi", 0x05: "遥控器", 0x06: "联动示教输入", 0x07: "离线轨迹",
}
ARM_STATUS_NAME = {
    0x00: "正常", 0x01: "急停", 0x02: "无解", 0x03: "奇异点",
    0x04: "目标角度超限", 0x05: "关节通信异常", 0x06: "关节抱闸未打开",
    0x07: "机械臂碰撞", 0x08: "拖动示教超速", 0x09: "关节状态异常",
    0x0A: "其它异常", 0x0B: "示教记录", 0x0C: "示教执行", 0x0D: "示教暂停",
    0x0E: "主控NTC过温", 0x0F: "释放电阻NTC过温",
}
MODE_FEED_NAME = {
    0x00: "MOVE P", 0x01: "MOVE J", 0x02: "MOVE L",
    0x03: "MOVE C", 0x05: "MOVE CPV", 0x06: "MOVE M",
}
TEACH_STATUS_NAME = {
    0x00: "关闭", 0x01: "开始示教记录", 0x02: "结束示教记录",
    0x03: "执行示教轨迹", 0x04: "暂停执行", 0x05: "继续执行",
    0x06: "终止执行", 0x07: "运动到轨迹起点",
}
# 这些状态说明示教仍在活动，必须先物理退出，不能靠 0x151 直接覆盖
ACTIVE_TEACH_STATUS = {0x01, 0x03, 0x04, 0x05, 0x07}
ACTIVE_TEACH_ARM_STATUS = {0x08, 0x0B, 0x0C, 0x0D}


def _fix_console() -> None:
    try:
        if sys.stdout.encoding and sys.stdout.encoding.lower().replace("-", "") != "utf8":
            sys.stdout.reconfigure(encoding="utf-8")
    except Exception:
        pass


def _default_iface() -> str:
    return "agx_cando"


def _positive_int(value: str) -> int:
    n = int(value)
    if n < 1:
        raise argparse.ArgumentTypeError("必须 >= 1")
    return n


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(
        description="PiPER-X 整臂模式切换：待机(0x00) -> CAN指令控制(0x01)",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    p.add_argument("--arm", type=int, choices=(1, 2), required=True,
                   help="选择机械臂：1=第一臂，2=第二臂")
    p.add_argument("--interface", default=_default_iface(), help="python-can 接口名")
    p.add_argument("--channel", default=None,
                   help="CAN 通道/设备索引；留空则按 --arm 自动选择")
    p.add_argument("--bitrate", type=int, default=BITRATE_DEFAULT, help="CAN 波特率")
    p.add_argument("--sdk-dir", default="", help="piper_sdk 源码根目录（留空则自动查找）")
    p.add_argument("--speed", type=int, default=30, help="MOVE J 速度百分比（0~100）")
    p.add_argument("--repeat", type=_positive_int, default=3, help="每种模式连续发送的 0x151 帧数")
    p.add_argument("--interval", type=float, default=0.05, help="同一模式重复发送间隔（秒）")
    p.add_argument("--hold", type=float, default=0.3, help="待机确认后到 CAN 下发前的间隔（秒）")
    p.add_argument("--timeout", type=float, default=3.0, help="每步回读确认超时（秒）")
    p.add_argument("--dry-run", action="store_true", help="只打印将执行的命令，不连接 CAN")
    args = p.parse_args()
    if args.channel is None:
        args.channel = ARM_CHANNELS[str(args.arm)]
    if not 0 <= args.speed <= 100:
        p.error("--speed 必须在 0~100 之间")
    if args.interval < 0 or args.hold < 0 or args.timeout <= 0:
        p.error("--interval/--hold 不能为负，--timeout 必须大于 0")
    return args


def _find_sdk_root(args: argparse.Namespace):
    if args.sdk_dir:
        roots = [Path(args.sdk_dir)]
    else:
        # 脚本位于 cli/，官方 SDK 源码在上一级目录（piper_sdk/）
        roots = [HERE / "piper_sdk", HERE.parent / "piper_sdk",
                 HERE / "piper_sdk-main", HERE.parent / "piper_sdk-main",
                 HERE / "piper_sdk-master", HERE.parent / "piper_sdk-master"]
    for root in roots:
        if not root.is_dir():
            continue
        if (root / "piper_sdk" / "__init__.py").is_file() or (root / "pyproject.toml").is_file() or (root / "setup.py").is_file():
            return root
    return None


def load_sdk(args: argparse.Namespace):
    root = _find_sdk_root(args)
    if root is not None:
        sys.path.insert(0, str(root))
        print(f"[SDK] 本地源码: {root}（已加入 sys.path）")
    else:
        print("[SDK] 本目录未找到源码，尝试导入已安装的 piper_sdk")
    try:
        import piper_sdk
        print(f"[SDK] piper_sdk 导入 OK ({getattr(piper_sdk, '__file__', '未知')})")
        return piper_sdk
    except Exception as e:
        print(f"[SDK] 导入失败 -> {e}")
        return None


def connect(args: argparse.Namespace, sdk):
    """按现有自研脚本的方式打开 CAN 并启动 SDK 接收线程。"""
    import can

    cls = getattr(sdk, "C_PiperInterface_V3", None) \
        or getattr(sdk, "C_PiperInterface_V2", None) \
        or getattr(sdk, "C_PiperInterface", None)
    if cls is None:
        raise RuntimeError("piper_sdk 中找不到 C_PiperInterface* 类")
    std_can = getattr(sdk, "C_STD_CAN", None)
    print(f"[SDK] 接口类: {cls.__name__}  interface={args.interface}  channel={args.channel}")

    piper = cls(can_name=args.channel, judge_flag=False, can_auto_init=False)
    try:
        piper.CreateCanBus(args.channel, args.interface, args.bitrate, False)
    except Exception:
        if std_can is None:
            raise
        class _CompatCan(std_can):
            def _create_bus(self):
                return can.interface.Bus(channel=self.channel_name, bustype=self.bustype,
                                         bitrate=self.expected_bitrate)
        piper._arm_can = _CompatCan(args.channel, args.interface, args.bitrate,
                                    False, True, piper.ParseCANFrame)
    piper.ConnectPort()
    print("[OK] CAN 总线已打开并启动接收线程")
    return piper


def _as_int(value, default=0) -> int:
    try:
        return int(value)
    except (TypeError, ValueError):
        return default


def read_status(piper):
    """读取 0x2A1 状态帧；无反馈时返回 None。"""
    try:
        st = piper.GetArmStatus()
        a = getattr(st, "arm_status", st) if st is not None else None
        if a is None:
            return None
        return {
            "ctrl_mode": _as_int(getattr(a, "ctrl_mode", 0)),
            "arm_status": _as_int(getattr(a, "arm_status", 0)),
            "mode_feed": _as_int(getattr(a, "mode_feed", 0)),
            "teach_status": _as_int(getattr(a, "teach_status", 0)),
            "err_code": _as_int(getattr(a, "err_code", 0)),
            "hz": _as_int(getattr(st, "Hz", 0)),
        }
    except Exception:
        return None


def wait_status(piper, timeout: float, predicate=lambda _: True):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        st = read_status(piper)
        if st is not None and predicate(st):
            return st
        time.sleep(0.05)
    return None


def format_status(st) -> str:
    if st is None:
        return "无反馈"
    err = st["err_code"] & 0xFFFF
    return (f"ctrl_mode=0x{st['ctrl_mode']:02X}({CTRL_MODE_NAME.get(st['ctrl_mode'], '未定义')}) "
            f"arm_status=0x{st['arm_status']:02X}({ARM_STATUS_NAME.get(st['arm_status'], '未定义')}) "
            f"mode_feed=0x{st['mode_feed']:02X}({MODE_FEED_NAME.get(st['mode_feed'], '未定义')}) "
            f"teach_status=0x{st['teach_status']:02X}({TEACH_STATUS_NAME.get(st['teach_status'], '未定义')}) "
            f"err_code=0x{err:04X} Hz={st['hz']}")


def check_teach_safety(st) -> str:
    if st["teach_status"] in ACTIVE_TEACH_STATUS:
        return (f"示教仍在进行（teach_status={TEACH_STATUS_NAME.get(st['teach_status'])}）。"
                "请先按末端按钮，使示教指示灯长灭后再运行本脚本。")
    if st["arm_status"] in ACTIVE_TEACH_ARM_STATUS:
        return (f"机械臂处于示教相关状态（arm_status={ARM_STATUS_NAME.get(st['arm_status'])}）。"
                "请先退出示教/轨迹复现再运行本脚本。")
    return ""


def send_mode(piper, mode: int, args: argparse.Namespace) -> None:
    for i in range(args.repeat):
        # 0x151: ctrl_mode / move_mode / speed / is_mit_mode
        piper.ModeCtrl(mode, MOVE_J, args.speed, MIT_POS_VEL)
        if i + 1 < args.repeat:
            time.sleep(args.interval)


def switch_to(piper, mode: int, label: str, args: argparse.Namespace):
    print(f"[CMD] 下发 {label}：ModeCtrl(0x{mode:02X}, MOVE J, {args.speed}%) x{args.repeat}")
    send_mode(piper, mode, args)
    st = wait_status(piper, args.timeout, lambda s: s["ctrl_mode"] == mode)
    if st is None:
        print(f"[FAIL] {label} 未在 {args.timeout:.1f}s 内生效；当前：{format_status(read_status(piper))}")
        return None
    print(f"[OK] {label} 已生效：{format_status(st)}")
    return st


def main() -> int:
    _fix_console()
    args = parse_args()
    print(f"[PLAN] 机械臂{args.arm}: {args.interface}:{args.channel} "
          f"待机(0x00) -> CAN(0x01)，每步发 {args.repeat} 帧，速度 {args.speed}%")
    if args.dry_run:
        print("[DRY-RUN] 未连接 CAN，未下发任何指令。")
        return 0

    sdk = load_sdk(args)
    if sdk is None:
        return 3

    try:
        piper = connect(args, sdk)
    except Exception as e:
        print(f"[FAIL] CAN 连接失败：{e}")
        if args.interface == "agx_cando":
            print("  排查：确认 python-can-agx-cando 已安装；用 --channel 0/1 换设备索引；退出松灵上位机。")
        else:
            print(f"  排查：ip -br link show type can；确认 {args.channel} 已 UP（1 Mbps 经典 CAN）；退出松灵上位机。")
        return 3

    try:
        initial = wait_status(piper, args.timeout)
        if initial is None:
            print(f"[FAIL] {args.channel} 未收到 0x2A1 状态反馈，无法安全确认切换。")
            print("  排查：24V 供电、CAN_H/CAN_L、120Ω 终端电阻、通道是否选对、示教灯是否长灭。")
            return 4
        print(f"[INIT] 切换前：{format_status(initial)}")

        unsafe = check_teach_safety(initial)
        if unsafe:
            print(f"[ABORT] {unsafe}")
            return 2
        if initial["ctrl_mode"] == 0x02:
            print("[WARN] 当前反馈为示教模式，但示教状态未显示活跃；继续按手册顺序切换到 CAN。")

        standby = switch_to(piper, MODE_STANDBY, "待机模式", args)
        if standby is None:
            return 4

        if args.hold > 0:
            time.sleep(args.hold)

        final = switch_to(piper, MODE_CAN, "CAN指令控制模式", args)
        if final is None:
            return 4

        if final["mode_feed"] != MOVE_J:
            print(f"[WARN] 模式已切到 CAN，但 mode_feed={final['mode_feed']:#04x} 不是 MOVE J；"
                  "后续发运动指令前请再次确认 MOVE J。")
        print(f"[DONE] 机械臂{args.arm}（{args.channel}）已处于 CAN 指令控制模式。")
        return 0
    finally:
        # 这里不发送失能/运动指令；CAN 句柄由进程退出时回收。
        pass


if __name__ == "__main__":
    sys.exit(main())
