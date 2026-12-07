# -*- coding: utf-8 -*-
"""
PiPER-X 关节「状态 + 运动」联合读取测试（复用同目录 read_joint_status.py 的状态部分（RDK X5 迁移版 / can_arm1））。

两个上位机窗口的数据来源：

1) 关节参数窗口（状态），见 read_joint_status.py：
   GetArmHighSpdInfoMsgs / GetArmLowSpdInfoMsgs / GetArmJointMsgs / GetArmStatus

2) 关节运动参数窗口（运动）：
   线速度(0.001m/s) / 角速度(0.001rad/s) / 线加速度(0.001m/s^2) / 角加速度(0.001rad/s^2)
   -> CAN ID 0x481~0x486，分别对应关节 1~6，8 字节 = 4 个大端 int16（MOTOROLA/MSB）
   协议见 piper_msgs/msg_v2/feedback/arm_feedback_joint_vel_acc.py

   注意：该反馈默认关闭，所以上位机窗口全显示 "----"。
   必须先发 0x477 参数查询与设置指令，Byte2 = 0x01 开启周期反馈、0x02 关闭
   （依据 assets/V2/CHANGELOG-V2.MD 与 SDK 中文 docstring；SDK 英文 docstring 把
    0x01/0x02 写反了，以中文/协议为准）。SDK 的 ArmParamEnquiryAndConfig() 可发该指令。
   piper_sdk 只定义了 0x48X 消息类，DecodeMessage() 里没有解析分支（未知 ID 直接返回
   False），因此本脚本在 SDK 接收回调上挂一层旁路解析，不影响原有状态帧解析。

本脚本只读取状态、开关周期反馈，不使能、不运动。默认退出时关闭周期反馈恢复原状。

用法（RDK X5 / bash，工作目录 ~/piper_test/，先退出松灵上位机）：
    python3 rdk_x5/read_arm_status_motion.py                  # 单次读取两个窗口
    python3 rdk_x5/read_arm_status_motion.py --watch         # 连续刷新（Ctrl+C 退出）
    python3 rdk_x5/read_arm_status_motion.py --watch --json  # JSON Lines，便于接 OPC UA
    python3 rdk_x5/read_arm_status_motion.py --demo          # 无需硬件，验证显示
    python3 rdk_x5/read_arm_status_motion.py --no-enable     # 不发开启指令，只被动监听
    python3 rdk_x5/read_arm_status_motion.py --keep-feedback # 退出后保持周期反馈开启
    python3 rdk_x5/read_arm_status_motion.py --channel 1     # 换 USB-CAN 设备索引
"""
import argparse
import json
import os
import platform
import struct
import sys
import threading
import time

import read_joint_status as base

MOTION_IDS = {0x480 + i: i for i in range(1, 7)}   # 0x481~0x486 -> 关节 1~6
MOTION_ROWS = (
    ("线速度(0.001m/s):", "linear_vel"),
    ("角速度(0.001rad/s):", "angular_vel"),
    ("线加速度(0.001m/s^2):", "linear_acc"),
    ("角加速度(0.001rad/s^2):", "angular_acc"),
)
FEEDBACK_ON, FEEDBACK_OFF = 0x01, 0x02


def parse_args() -> argparse.Namespace:
    iface, channel = base._default_iface()
    p = argparse.ArgumentParser(
        description="读取 PiPER-X 关节状态 + 关节运动参数（只读，不使能、不运动）",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    p.add_argument("--interface", default=iface, help="python-can 接口名（RDK X5 固定 socketcan）")
    p.add_argument("--channel", default=channel, help="SocketCAN 固定接口名（can_arm1 / can_arm2）")
    p.add_argument("--bitrate", type=int, default=base.BITRATE_DEFAULT, help="CAN 波特率")
    p.add_argument("--sdk-dir", default="", help="piper_sdk 源码根目录（留空则自动查找）")
    p.add_argument("--watch", action="store_true", help="连续刷新，默认只读取一次")
    p.add_argument("--interval", type=float, default=0.2, help="连续刷新周期（秒）")
    p.add_argument("--duration", type=float, default=0.0, help="连续刷新总时长（秒），0 表示一直运行")
    p.add_argument("--json", action="store_true", help="输出 JSON Lines 而不是表格")
    p.add_argument("--demo", action="store_true", help="不连接硬件，用样例数据验证显示")
    p.add_argument("--no-enable", action="store_true", help="不发送 0x477 开启指令，仅被动监听 0x48X")
    p.add_argument("--keep-feedback", action="store_true", help="退出时不关闭 0x48X 周期反馈")
    p.add_argument("--unsigned", action="store_true", help="0x48X 的 4 个字段按无符号 uint16 解析")
    return p.parse_args()


class MotionSniffer:
    """旁路解析 0x481~0x486 帧，SDK 原有状态解析照常执行。"""

    def __init__(self, piper, unsigned: bool = False):
        self.unsigned = unsigned
        self._lock = threading.Lock()
        self._joints = {i: None for i in range(1, 7)}
        self.frame_count = 0
        self._can = getattr(piper, "_arm_can", None)
        self._orig_cb = None
        if self._can is None:
            raise RuntimeError("SDK 接口中没有 _arm_can，无法挂载 0x48X 旁路解析")
        self._orig_cb = getattr(self._can, "callback_function", None)
        self._can.callback_function = self._on_frame

    def _on_frame(self, msg):
        try:
            self._parse(msg)
        except Exception:
            pass
        if self._orig_cb is not None:
            self._orig_cb(msg)

    def _parse(self, msg):
        if msg is None:
            return
        idx = MOTION_IDS.get(msg.arbitration_id)
        if idx is None:
            return
        data = bytes(msg.data or b"")[:8]
        if len(data) < 8:
            return
        fmt = ">HHHH" if self.unsigned else ">hhhh"
        lin_vel, ang_vel, lin_acc, ang_acc = struct.unpack(fmt, data)
        rec = {
            "can_id": msg.arbitration_id,
            "timestamp": float(getattr(msg, "timestamp", 0) or 0),
            "linear_vel": lin_vel,
            "angular_vel": ang_vel,
            "linear_acc": lin_acc,
            "angular_acc": ang_acc,
            "linear_vel_m_s": round(lin_vel * 1e-3, 6),
            "angular_vel_rad_s": round(ang_vel * 1e-3, 6),
            "linear_acc_m_s2": round(lin_acc * 1e-3, 6),
            "angular_acc_rad_s2": round(ang_acc * 1e-3, 6),
        }
        with self._lock:
            self._joints[idx] = rec
            self.frame_count += 1

    def snapshot(self) -> dict:
        with self._lock:
            return {
                "frame_count": self.frame_count,
                "joints": {
                    f"J{i}": (dict(self._joints[i]) if self._joints[i] else None)
                    for i in range(1, 7)
                },
            }

    def uninstall(self):
        if self._can is not None:
            self._can.callback_function = self._orig_cb


def format_motion_table(snap: dict) -> str:
    names = [f"关节{i}" for i in range(1, 7)]
    label_w = max(base._display_width(label) for label, _ in MOTION_ROWS) + 2
    col_w = 12
    lines = [" " * label_w + "".join(base._pad(n, col_w) for n in names)]
    for label, key in MOTION_ROWS:
        cells = []
        for i in range(1, 7):
            rec = snap["joints"].get(f"J{i}")
            cells.append(base._pad("----" if rec is None else str(rec[key]), col_w))
        lines.append(base._pad(label, label_w) + "".join(cells))
    return "\n".join(lines)


def demo_motion_snapshot() -> dict:
    """样例数据：前三个关节有值，后三个保持 None（表格显示 ----）。"""
    samples = {1: (120, -80, 15, -6), 2: (0, 0, 0, 0), 3: (-35, 42, -9, 7)}
    joints = {}
    for i in range(1, 7):
        if i not in samples:
            joints[f"J{i}"] = None
            continue
        v = samples[i]
        joints[f"J{i}"] = {
            "can_id": 0x480 + i, "timestamp": 0.0,
            "linear_vel": v[0], "angular_vel": v[1],
            "linear_acc": v[2], "angular_acc": v[3],
            "linear_vel_m_s": round(v[0] * 1e-3, 6), "angular_vel_rad_s": round(v[1] * 1e-3, 6),
            "linear_acc_m_s2": round(v[2] * 1e-3, 6), "angular_acc_rad_s2": round(v[3] * 1e-3, 6),
        }
    return {"frame_count": 18, "joints": joints}


def main() -> int:
    base._fix_console()
    args = parse_args()
    piper = None
    sniffer = None
    enabled_by_us = False
    try:
        if not args.demo:
            piper = base.connect(args)
            sniffer = MotionSniffer(piper, unsigned=args.unsigned)
            if not args.no_enable:
                piper.ArmParamEnquiryAndConfig(data_feedback_0x48x=FEEDBACK_ON)
                enabled_by_us = True
            time.sleep(0.5)  # 等待接收线程填充状态缓存与 0x48X 周期帧

        deadline = time.monotonic() + args.duration if args.duration > 0 else None
        while True:
            if args.demo:
                status = base.collect(*base.demo_messages())
                motion = demo_motion_snapshot()
            else:
                status = base.read_once(piper)
                motion = sniffer.snapshot()

            if args.json:
                print(json.dumps({"time": time.time(), "status": status,
                                  "motion": motion}, ensure_ascii=False), flush=True)
            else:
                if args.watch:
                    os.system("cls" if platform.system() == "Windows" else "clear")
                    print(time.strftime("%Y-%m-%d %H:%M:%S") + "  (Ctrl+C 退出)")
                print("【关节参数 / 状态】")
                print(base.format_table(status))
                print()
                print("【关节运动参数 / 0x481~0x486】  未收到帧显示 ----")
                print(format_motion_table(motion))
                print(f"\n0x48X 帧累计: {motion['frame_count']}   "
                      f"高速帧: {status['arm']['high_spd_hz']:.0f}Hz   "
                      f"低速帧: {status['arm']['low_spd_hz']:.0f}Hz")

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
        if enabled_by_us and not args.keep_feedback:
            try:
                piper.ArmParamEnquiryAndConfig(data_feedback_0x48x=FEEDBACK_OFF)
            except Exception:
                pass
        if sniffer is not None:
            sniffer.uninstall()
        if piper is not None and hasattr(piper, "DisconnectPort"):
            try:
                piper.DisconnectPort()
            except Exception:
                pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
