# -*- coding: utf-8 -*-
"""
读取 PiPER-X 六个关节的全部状态，字段与上位机「关节参数窗口」一一对应。

数据来源（piper_sdk 的周期反馈帧，纯读取，不使能、不运动）：

    界面字段            SDK 接口 / 属性
    ------------------  ------------------------------------------------------
    状态码              GetArmLowSpdInfoMsgs().motor_N.foc_status_code  (0x261~0x266)
    电机转速            GetArmHighSpdInfoMsgs().motor_N.motor_speed     (0x251~0x256, 0.001rad/s)
    位置度数(°)         GetArmJointMsgs().joint_state.joint_N * 0.001   (0x2A5~0x2A7, 0.001°)
    电源电压(V)         GetArmLowSpdInfoMsgs().motor_N.vol * 0.1        (0.1V)
    相线电流(mA)        GetArmHighSpdInfoMsgs().motor_N.current         (0.001A = mA)
    电机温度(℃)         GetArmLowSpdInfoMsgs().motor_N.motor_temp
    驱动器温度(℃)       GetArmLowSpdInfoMsgs().motor_N.foc_temp
    碰撞保护/堵转保护/
    错误状态/使能状态   foc_status_code 的 bit4 / bit7 / bit5 / bit6
    通讯状态            GetArmStatus().arm_status.err_status.communication_status_joint_N (0x2A1)
    角度状态            GetArmStatus().arm_status.err_status.joint_N_angle_limit        (0x2A1)

状态码位定义（Byte5，与界面显示的 0x40 一致）：
    bit0 电源电压过低   bit1 电机过温     bit2 驱动器过流   bit3 驱动器过温
    bit4 碰撞保护       bit5 驱动器错误   bit6 使能状态     bit7 堵转保护

用法（PowerShell，在 dpg-hackson 根目录执行；需先退出松灵上位机、机械臂 24V 供电并处于 CAN 模式）：
    python cli/arm/read_joint_status.py                     # 单次读取，打印表格
    python cli/arm/read_joint_status.py --watch             # 连续刷新（Ctrl+C 退出）
    python cli/arm/read_joint_status.py --watch --json      # 每行一条 JSON，便于接入 OPC UA / 采集程序
    python cli/arm/read_joint_status.py --demo              # 无需硬件，用样例数据验证显示
    python cli/arm/read_joint_status.py --channel 1         # 指定 USB-CAN 设备索引
    python cli/arm/read_joint_status.py --interface socketcan --channel can0   # Linux
"""
import argparse
import json
import os
import platform
import sys
import time
from pathlib import Path
from types import SimpleNamespace

HERE = Path(__file__).resolve().parent
BITRATE_DEFAULT = 1_000_000

STATUS_BITS = (
    ("voltage_low", 0, "电源电压过低"),
    ("motor_overheat", 1, "电机过温"),
    ("driver_overcurrent", 2, "驱动器过流"),
    ("driver_overheat", 3, "驱动器过温"),
    ("collision", 4, "碰撞保护"),
    ("driver_error", 5, "驱动器错误"),
    ("enabled", 6, "使能状态"),
    ("stall", 7, "堵转保护"),
)


def _fix_console() -> None:
    try:
        if sys.stdout.encoding and sys.stdout.encoding.lower().replace("-", "") != "utf8":
            sys.stdout.reconfigure(encoding="utf-8")
    except Exception:
        pass


def _default_iface():
    system = platform.system()
    if system == "Windows":
        return "agx_cando", "0"
    if system == "Darwin":
        return "slcan", "/dev/ttyACM0"
    return "socketcan", "can0"


def parse_args() -> argparse.Namespace:
    iface, channel = _default_iface()
    p = argparse.ArgumentParser(
        description="读取 PiPER-X J1~J6 关节参数窗口中的全部状态（只读）",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    p.add_argument("--interface", default=iface, help="python-can 接口名")
    p.add_argument("--channel", default=channel, help="CAN 通道 / 设备索引")
    p.add_argument("--bitrate", type=int, default=BITRATE_DEFAULT, help="CAN 波特率")
    p.add_argument("--sdk-dir", default="", help="piper_sdk 源码根目录（留空则自动查找）")
    p.add_argument("--watch", action="store_true", help="连续刷新，默认只读取一次")
    p.add_argument("--interval", type=float, default=0.2, help="连续刷新周期（秒）")
    p.add_argument("--duration", type=float, default=0.0, help="连续刷新总时长（秒），0 表示一直运行")
    p.add_argument("--json", action="store_true", help="输出 JSON Lines 而不是表格")
    p.add_argument("--demo", action="store_true", help="不连接硬件，用样例数据演示输出")
    return p.parse_args()


def connect(args: argparse.Namespace):
    """打开 CAN 端口并启动 SDK 接收线程，返回接口实例。"""
    import can  # noqa: F401  仅用于兼容分支

    # 脚本位于 cli/arm/，官方 SDK 源码在仓库根（piper_sdk/）
    roots = ([Path(args.sdk_dir)] if args.sdk_dir
             else [HERE / "piper_sdk", HERE.parent / "piper_sdk",
                   HERE.parent.parent / "piper_sdk", HERE, HERE.parent,
                   HERE.parent.parent])
    for root in roots:
        if (root / "piper_sdk" / "__init__.py").is_file():
            sys.path.insert(0, str(root))
            break
    import piper_sdk as sdk

    cls = (getattr(sdk, "C_PiperInterface_V3", None)
           or getattr(sdk, "C_PiperInterface_V2", None)
           or getattr(sdk, "C_PiperInterface", None))
    if cls is None:
        raise RuntimeError("piper_sdk 中找不到 C_PiperInterface* 接口类")

    piper = cls(can_name=args.channel, judge_flag=False, can_auto_init=False)
    try:
        piper.CreateCanBus(args.channel, args.interface, args.bitrate, False)
    except Exception:
        # 部分 python-can-agx-cando 版本不支持在 Init() 里传 bitrate，改用兼容构造
        std_can = getattr(sdk, "C_STD_CAN", None)
        if std_can is None:
            raise ConnectionError("CreateCanBus 失败，且 SDK 未提供 C_STD_CAN 兼容接口")

        class _CompatCan(std_can):
            def _create_bus(self):
                return can.interface.Bus(channel=self.channel_name, bustype=self.bustype,
                                         bitrate=self.expected_bitrate)

        piper._arm_can = _CompatCan(args.channel, args.interface, args.bitrate,
                                    False, True, piper.ParseCANFrame)
    piper.ConnectPort()
    return piper


def decode_status(code: int) -> dict:
    """把驱动器状态码按位拆开。"""
    return {key: bool(code & (1 << bit)) for key, bit, _ in STATUS_BITS}


def _int(value) -> int:
    try:
        return int(value)
    except (TypeError, ValueError):
        return 0


def collect(high, low, joints, arm) -> dict:
    """把三类反馈帧汇总成一帧完整的「关节参数窗口」数据。"""
    err = getattr(arm, "err_status", None)
    result = {
        "time": time.time(),
        "arm": {
            "ctrl_mode": _int(getattr(arm, "ctrl_mode", 0)),
            "arm_status": _int(getattr(arm, "arm_status", 0)),
            "err_code": _int(getattr(arm, "err_code", 0)),
            "high_spd_hz": float(getattr(high, "Hz", 0) or 0),
            "low_spd_hz": float(getattr(low, "Hz", 0) or 0),
        },
        "joints": {},
    }
    for i in range(1, 7):
        h = getattr(high, f"motor_{i}")
        l = getattr(low, f"motor_{i}")
        code = _int(getattr(l, "foc_status_code", 0)) & 0xFF
        bits = decode_status(code)
        result["joints"][f"J{i}"] = {
            "status_code": code,
            "status_flags": [name for key, bit, name in STATUS_BITS if bits[key]],
            "motor_speed": _int(h.motor_speed),
            "motor_speed_rad_s": round(_int(h.motor_speed) * 1e-3, 6),
            "position_deg": round(_int(getattr(joints, f"joint_{i}", 0)) * 1e-3, 3),
            "voltage_v": round(_int(l.vol) * 0.1, 1),
            "phase_current_ma": _int(h.current),
            "motor_temp_c": _int(l.motor_temp),
            "driver_temp_c": _int(l.foc_temp),
            "collision": bits["collision"],
            "stall": bits["stall"],
            "error": bits["driver_error"],
            "enabled": bits["enabled"],
            "communication_fault": bool(getattr(err, f"communication_status_joint_{i}", False)),
            "angle_limit": bool(getattr(err, f"joint_{i}_angle_limit", False)),
        }
    return result


def read_once(piper) -> dict:
    status = piper.GetArmStatus()
    joint_msgs = piper.GetArmJointMsgs()
    return collect(
        piper.GetArmHighSpdInfoMsgs(),
        piper.GetArmLowSpdInfoMsgs(),
        getattr(joint_msgs, "joint_state", joint_msgs),
        getattr(status, "arm_status", status),
    )


def _ok(flag: bool, bad: str = "异常") -> str:
    return bad if flag else "正常"


ROWS = (
    ("状态码", lambda d: f"0x{d['status_code']:02X}"),
    ("电机转速", lambda d: str(d["motor_speed"])),
    ("位置度数(°)", lambda d: f"{d['position_deg']:.2f}"),
    ("电源电压(V)", lambda d: f"{d['voltage_v']:g}"),
    ("相线电流(mA)", lambda d: str(d["phase_current_ma"])),
    ("电机温度(℃)", lambda d: str(d["motor_temp_c"])),
    ("驱动器温度(℃)", lambda d: str(d["driver_temp_c"])),
    ("碰撞保护", lambda d: _ok(d["collision"], "触发")),
    ("堵转保护", lambda d: _ok(d["stall"], "触发")),
    ("错误状态", lambda d: _ok(d["error"])),
    ("使能状态", lambda d: "使能" if d["enabled"] else "失能"),
    ("通讯状态", lambda d: _ok(d["communication_fault"])),
    ("角度状态", lambda d: _ok(d["angle_limit"], "超限")),
)


def _display_width(text: str) -> int:
    return sum(2 if ord(ch) > 127 else 1 for ch in text)


def _pad(text: str, width: int) -> str:
    return text + " " * max(0, width - _display_width(text))


def format_table(data: dict) -> str:
    names = [f"J{i}" for i in range(1, 7)]
    label_w, col_w = 18, 12
    lines = [" " * label_w + "".join(_pad(n, col_w) for n in names)]
    for label, getter in ROWS:
        cells = "".join(_pad(getter(data["joints"][n]), col_w) for n in names)
        lines.append(_pad(label, label_w) + cells)
    arm = data["arm"]
    lines.append("")
    lines.append(f"整机状态: ctrl_mode={arm['ctrl_mode']}  arm_status={arm['arm_status']}  "
                 f"err_code=0x{arm['err_code']:04X}  "
                 f"高速帧={arm['high_spd_hz']:.0f}Hz  低速帧={arm['low_spd_hz']:.0f}Hz")
    return "\n".join(lines)


def demo_messages():
    """构造与题图一致的一帧样例数据，用于无硬件验证。"""
    currents = (5, 480, -1317, -1170, -4, 46)
    motor_temps = (29, 29, 35, 38, 31, 30)
    driver_temps = (36, 35, 41, 43, 37, 37)
    high = SimpleNamespace(Hz=500.0, **{
        f"motor_{i}": SimpleNamespace(motor_speed=0, current=currents[i - 1],
                                      pos=0, effort=0) for i in range(1, 7)
    })
    low = SimpleNamespace(Hz=100.0, **{
        f"motor_{i}": SimpleNamespace(foc_status_code=0x40, vol=230,
                                      motor_temp=motor_temps[i - 1],
                                      foc_temp=driver_temps[i - 1],
                                      bus_current=0) for i in range(1, 7)
    })
    joints = SimpleNamespace(**{f"joint_{i}": 0 for i in range(1, 7)})
    err = SimpleNamespace(**{
        f"joint_{i}_angle_limit": False for i in range(1, 7)
    }, **{
        f"communication_status_joint_{i}": False for i in range(1, 7)
    })
    arm = SimpleNamespace(ctrl_mode=1, arm_status=0, err_code=0, err_status=err)
    return high, low, joints, arm


def main() -> int:
    _fix_console()
    args = parse_args()
    piper = None
    try:
        if not args.demo:
            piper = connect(args)
            # 等待接收线程填充缓存，否则首帧全是默认值 0
            time.sleep(0.3)

        deadline = time.monotonic() + args.duration if args.duration > 0 else None
        while True:
            data = collect(*demo_messages()) if args.demo else read_once(piper)
            if args.json:
                print(json.dumps(data, ensure_ascii=False), flush=True)
            else:
                if args.watch:
                    os.system("cls" if platform.system() == "Windows" else "clear")
                    print(time.strftime("%Y-%m-%d %H:%M:%S") + "  (Ctrl+C 退出)")
                print(format_table(data), flush=True)

            if not args.watch or (deadline is not None and time.monotonic() >= deadline):
                break
            time.sleep(max(args.interval, 0.01))
    except KeyboardInterrupt:
        print("\n已停止。")
    except Exception as e:
        print(f"[FAIL] {type(e).__name__}: {e}")
        print("排查：上位机是否已退出？24V 供电与 CAN 模式是否正常？"
              "Windows 需本地安装 python-can-agx-cando 插件，可用 --channel 1/2 换设备索引。")
        return 1
    finally:
        if piper is not None and hasattr(piper, "DisconnectPort"):
            try:
                piper.DisconnectPort()
            except Exception:
                pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
