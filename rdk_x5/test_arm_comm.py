# -*- coding: utf-8 -*-
"""
PIPER-X 机械臂通信单独测试 —— RDK X5 迁移版（jim-hand / SocketCAN）

基于官方 piper_sdk（已在本目录 piper_sdk/ 内，脚本自动加入 sys.path）：
  RAW CAN 层 : python-can 直接被动监听总线，统计反馈帧 ID 与频率（只读，不发帧）
  SDK 层     : C_PiperInterface_V3 + CreateCanBus，读取关节角/状态/夹爪反馈（只读）
  下行测试   : --enable-test 使能 -> 读状态 -> 失能（默认关闭，使能会让关节上电）

依据《PIPER X 用户手册(CN)》：
  第 3 章  CAN_H(黄)/CAN_L(蓝) 接 USB-CAN 模块
  第 6 章  CAN 2.0B、波特率 1000K、MOTOROLA(MSB) 格式
接口默认值（RDK X5）：
  interface=socketcan  channel="can_arm1"   （第一臂，按 USB 序列号固定）
  第二臂显式 --channel can_arm2；can0 是板载 SPI CAN，勿用
  1 Mbps 经典 CAN，禁止 fd on；用 ./rdk_x5/deploy.sh can 激活

运行示例（RDK X5 板端，工作目录 ~/piper_test/）：
  python3 rdk_x5/test_arm_comm.py --channel can_arm1
  python3 rdk_x5/test_arm_comm.py --raw-only --duration 3 --channel can_arm2
  python3 rdk_x5/test_arm_comm.py --sdk-only --channel can_arm1
  python3 rdk_x5/test_arm_comm.py --enable-test --channel can_arm1

前置条件：
  - 完全退出松灵上位机（USB-CAN 设备同一时刻只能被一个程序占用）
  - 机械臂 24V 供电、状态灯绿色闪烁、处于 CAN 模式 / 从臂模式
    （注意：主臂模式下无法使能，demo piper_ctrl_enable.py 也有此说明）
  - 若之前用过拖动示教：确保示教指示灯长灭，并在上位机中
    先把操作模式切到「待机模式」，再切到「CAN 模式」（手册 3.1.3 注意事项 5）
  - 依赖由 ./rdk_x5/deploy.sh install 安装（python-can / typing_extensions / can-utils）
"""
import argparse
import collections
import platform
import struct
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
BITRATE_DEFAULT = 1_000_000


def _fix_console() -> None:
    try:
        if sys.stdout.encoding and sys.stdout.encoding.lower().replace("-", "") != "utf8":
            sys.stdout.reconfigure(encoding="utf-8")
    except Exception:
        pass


def _default_iface():
    # RDK X5: 按 USB 序列号固定的第一臂接口；第二臂显式 --channel can_arm2
    return "socketcan", "can_arm1"


def parse_args() -> argparse.Namespace:
    iface, channel = _default_iface()
    p = argparse.ArgumentParser(
        description="PIPER-X 机械臂通信单独测试（只读为主，安全）",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    p.add_argument("--interface", default=iface, help="python-can 接口名（RDK X5 固定 socketcan）")
    p.add_argument("--channel", default=channel, help="SocketCAN 固定接口名（can_arm1 / can_arm2）")
    p.add_argument("--bitrate", type=int, default=BITRATE_DEFAULT, help="CAN 波特率")
    p.add_argument("--duration", type=float, default=5.0, help="每层测试的采样时长（秒）")
    p.add_argument("--sdk-dir", default="", help="piper_sdk 源码根目录（留空则自动在本目录查找）")
    p.add_argument("--raw-only", action="store_true", help="只做 RAW CAN 监听")
    p.add_argument("--sdk-only", action="store_true", help="只做 piper_sdk 反馈读取")
    p.add_argument("--enable-test", action="store_true", help="额外做 使能->读状态->失能 的下行指令测试")
    return p.parse_args()


def preflight(args: argparse.Namespace) -> bool:
    print("=" * 62)
    print("第 0 步：环境自检")
    print("=" * 62)
    print(f"  系统/Python : {platform.platform()} / {platform.python_version()} / {struct.calcsize('P') * 8} 位")
    print(f"  接口/通道   : interface={args.interface}  channel={args.channel}  bitrate={args.bitrate}")

    try:
        import can
        print(f"  python-can  : {getattr(can, '__version__', '未知')}  OK")
    except ImportError:
        print("  python-can  : 未安装 -> 执行 ./rdk_x5/deploy.sh install")
        return False
    return True


def _find_sdk_root(args: argparse.Namespace):
    if args.sdk_dir:
        roots = [Path(args.sdk_dir)]
    else:
        # 脚本位于 rdk_x5/，官方 SDK 源码在 ~/piper_test/sdk/piper_sdk/（可用 --sdk-dir 指定）
        REPO = HERE.parent.parent
        roots = [HERE / "piper_sdk", HERE.parent / "piper_sdk", REPO / "piper_sdk",
                 HERE / "piper_sdk-main", HERE.parent / "piper_sdk-main",
                 REPO / "piper_sdk-main",
                 HERE / "piper_sdk-master", HERE.parent / "piper_sdk-master",
                 REPO / "piper_sdk-master"]
    for r in roots:
        if not r.is_dir():
            continue
        if (r / "piper_sdk" / "__init__.py").is_file() or (r / "pyproject.toml").is_file() or (r / "setup.py").is_file():
            return r
    return None


def load_sdk(args: argparse.Namespace):
    print()
    print("=" * 62)
    print("准备 piper_sdk（本地源码）")
    print("=" * 62)
    root = _find_sdk_root(args)
    if root is not None:
        sys.path.insert(0, str(root))
        print(f"  本地 SDK    : {root}（已加入 sys.path）")
    else:
        print("  本地 SDK    : 未在本目录找到源码，尝试导入已安装的 piper_sdk")
    try:
        import piper_sdk
        print(f"  piper_sdk   : OK  ({getattr(piper_sdk, '__file__', '未知')})")
        return piper_sdk
    except Exception as e:
        print(f"  piper_sdk   : 导入失败 -> {e}")
        return None


def raw_can_test(args: argparse.Namespace) -> bool:
    print()
    print("=" * 62)
    print("第 1 步：RAW CAN 监听（只读，不发送任何帧）")
    print("=" * 62)
    import can

    bus = None
    last_error = None
    base_kwargs = {"interface": args.interface, "channel": args.channel}
    tries = [
        {"bitrate": args.bitrate, "receive_own_messages": False, "local_loopback": False},
        {"bitrate": args.bitrate},
        {},
    ]
    for extra in tries:
        kwargs = dict(base_kwargs)
        kwargs.update(extra)
        try:
            bus = can.Bus(**kwargs)
            break
        except TypeError as e:
            last_error = e
            continue
        except Exception as e:
            last_error = e
            break
    if bus is None:
        print(f"[FAIL] 打开 CAN 接口失败：{type(last_error).__name__}: {last_error}")
        print("  排查建议：")
        print("   - 执行 ./rdk_x5/deploy.sh can 激活 CAN（1 Mbps 经典帧，禁止 fd on）")
        print("   - ip -details link show can_arm1 确认 state UP / bitrate 1000000")
        print("   - 确认机械臂 24V 上电、CAN_H/CAN_L 接线与两端 120Ω 终端电阻")
        print("   - 接口名按 udev 规则固定；确认 99-piper-can.rules 已生效")
        return False
    print(f"[OK] 已打开 {args.interface}:{args.channel}，开始被动监听 {args.duration} 秒 ...")

    counter: collections.Counter = collections.Counter()
    first_data = {}
    last_data = {}
    samples = []
    total = 0
    t0 = time.monotonic()
    deadline = t0 + args.duration
    try:
        while time.monotonic() < deadline:
            msg = bus.recv(timeout=0.1)
            if msg is None:
                continue
            total += 1
            counter[msg.arbitration_id] += 1
            data_hex = msg.data.hex() if msg.data else ""
            first_data.setdefault(msg.arbitration_id, data_hex)
            last_data[msg.arbitration_id] = data_hex
            if len(samples) < 8:
                samples.append(f"{msg.timestamp:.3f}  ID=0x{msg.arbitration_id:03X}  dlc={msg.dlc}  data={data_hex}")
    except Exception as e:
        print(f"[WARN] 监听过程中出现异常：{type(e).__name__}: {e}")
    finally:
        elapsed = max(time.monotonic() - t0, 1e-6)
        try:
            bus.shutdown()
        except Exception:
            pass

    print("  样例帧：")
    for s in samples:
        print(f"    {s}")
    if not samples:
        print("    （无）")
    print(f"  总帧数={total}  时长={elapsed:.2f}s  平均帧率={total / elapsed:.1f} 帧/s  不同 ID 数={len(counter)}")
    for can_id, cnt in counter.most_common(12):
        print(f"    ID=0x{can_id:03X}  帧数={cnt:5d}  频率≈{cnt / elapsed:7.1f} Hz  首帧={first_data[can_id]}  末帧={last_data[can_id]}")

    if total == 0:
        print("[FAIL] 没有收到任何 CAN 帧。")
        print("  排查建议：机械臂是否上电（状态灯绿色闪烁）？CAN_H/CAN_L 是否接反？")
        print("  是否仍处于拖动示教/待机模式？按手册 3.1.3 需先切「待机模式」再切「CAN 模式」。")
        print("  上位机是否仍在运行并占用设备？")
        return False
    print("[PASS] 物理链路有周期反馈帧，CAN 接收正常。")
    return True


def _print_obj(label, obj) -> None:
    if obj is None:
        print(f"  {label}: None")
        return
    text = str(obj).strip()
    if "\n" in text:
        print(f"  {label}:")
        for line in text.splitlines():
            print(f"      {line.strip()}")
    else:
        print(f"  {label}: {text}")


def sdk_test(args: argparse.Namespace, sdk) -> bool:
    print()
    print("=" * 62)
    print("第 2 步：piper_sdk 反馈读取（只读，不使能、不运动）")
    print("=" * 62)
    import can

    if sdk is None:
        print("[SKIP] piper_sdk 不可用")
        return False

    cls = getattr(sdk, "C_PiperInterface_V3", None) \
        or getattr(sdk, "C_PiperInterface_V2", None) \
        or getattr(sdk, "C_PiperInterface", None)
    if cls is None:
        print("[FAIL] piper_sdk 中找不到 C_PiperInterface* 类")
        return False
    std_can = getattr(sdk, "C_STD_CAN", None)
    print(f"  接口类      : {cls.__name__}")

    piper = None
    try:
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
            piper._arm_can = _CompatCan(args.channel, args.interface, args.bitrate, False, True, piper.ParseCANFrame)
        piper.ConnectPort()
        print("[OK] CAN 总线已打开并启动接收线程，开始读取反馈 ...")
    except Exception as e:
        print(f"[FAIL] piper_sdk 连接失败：{type(e).__name__}: {e}")
        print("  排查建议：")
        print("   - 执行 ./rdk_x5/deploy.sh can 激活 CAN 后重试（勿用 can_activate.sh）")
        print("   - 检查 SDK 源码：ls ~/piper_test/sdk/piper_sdk/piper_sdk/__init__.py")
        print("   - 接口名用 can_arm1 / can_arm2，不要写 can0 / can1 / can2 / can_piper")
        return False

    count = 0
    last_joint = None
    last_status = None
    last_gripper = None
    last_end = None
    getters = [("关节", piper.GetArmJointMsgs), ("状态", piper.GetArmStatus)]
    if hasattr(piper, "GetArmGripperMsgs"):
        getters.append(("夹爪", piper.GetArmGripperMsgs))
    if hasattr(piper, "GetArmEndPoseMsgs"):
        getters.append(("末端位姿", piper.GetArmEndPoseMsgs))

    t0 = time.monotonic()
    deadline = t0 + args.duration
    while time.monotonic() < deadline:
        try:
            joint = piper.GetArmJointMsgs()
            if joint is not None:
                count += 1
                last_joint = joint
            st = piper.GetArmStatus()
            if st is not None:
                last_status = st
            if hasattr(piper, "GetArmGripperMsgs"):
                g = piper.GetArmGripperMsgs()
                if g is not None:
                    last_gripper = g
            if hasattr(piper, "GetArmEndPoseMsgs"):
                ep = piper.GetArmEndPoseMsgs()
                if ep is not None:
                    last_end = ep
        except Exception as e:
            print(f"[WARN] 读取反馈异常：{type(e).__name__}: {e}")
            break
        time.sleep(0.01)
    elapsed = max(time.monotonic() - t0, 1e-6)

    if last_joint is not None:
        hz = getattr(last_joint, "Hz", None)
        print(f"  采样统计：{count} 次 / {elapsed:.2f}s（脚本侧 ≈{count / elapsed:.1f} Hz），SDK 报告 Hz={hz}")
        _print_obj("最近一帧关节反馈", last_joint)
    else:
        print(f"  采样统计：{count} 次，没有读到任何关节反馈（None = 总线上无对应反馈帧）")

    if last_status is not None:
        _print_obj("最近一帧机械臂状态", last_status)
    if last_gripper is not None:
        _print_obj("最近一帧夹爪反馈", last_gripper)
    if last_end is not None:
        _print_obj("最近一帧末端位姿", last_end)

    if args.enable_test:
        print()
        print("-" * 62)
        print("第 3 步（可选）：下行指令测试 使能 -> 读状态 -> 失能")
        print("-" * 62)
        print("  注意：使能会让 6 个关节上电保持位置，请确认周围空旷、无人在机械臂工作空间内。")
        print("  （主臂模式下无法使能，机械臂需处于 CAN 模式 / 从臂模式）")
        enable_fn = getattr(piper, "EnablePiper", None)
        disable_fn = getattr(piper, "DisablePiper", None)
        if enable_fn is None and hasattr(piper, "EnableArm"):
            enable_fn = lambda: piper.EnableArm(7)
        if disable_fn is None and hasattr(piper, "DisableArm"):
            disable_fn = lambda: piper.DisableArm(7)
        enabled = False
        try:
            if enable_fn is None:
                print("  [FAIL] 接口类没有 EnablePiper / EnableArm 方法")
            else:
                end2 = time.monotonic() + 3.0
                while time.monotonic() < end2:
                    if enable_fn():
                        enabled = True
                        break
                    time.sleep(0.05)
                print(f"  使能结果：{'成功' if enabled else '超时/未确认'}")
                st = piper.GetArmStatus()
                if st is not None:
                    _print_obj("使能后状态", st)
        except Exception as e:
            print(f"  [FAIL] 下行指令异常：{type(e).__name__}: {e}")
        finally:
            if disable_fn is not None:
                try:
                    disable_fn()
                    print("  已发送失能指令（DisablePiper）")
                except Exception as e:
                    print(f"  [WARN] 失能异常：{e}")
        if not enabled:
            print("[FAIL] 下行使能指令未成功，检查机械臂模式（需 CAN 模式 / 从臂模式）与供电。")

    try:
        if hasattr(piper, "DisconnectPort"):
            piper.DisconnectPort()
            print("  DisconnectPort() 已调用")
    except Exception:
        pass

    ok = last_joint is not None
    print(f"[{'PASS' if ok else 'FAIL'}] SDK 层{'能' if ok else '不能'}读到机械臂周期反馈。")
    return ok


def main() -> int:
    _fix_console()
    args = parse_args()
    print("PIPER-X 机械臂通信单独测试")
    print("提示：本脚本不会下载/安装任何文件，也不会主动让机械臂运动（除非显式加 --enable-test）。")

    if not preflight(args):
        return 1

    raw_ok = None
    sdk_ok = None
    if not args.sdk_only:
        raw_ok = raw_can_test(args)
        time.sleep(0.2)
    if not args.raw_only:
        sdk = load_sdk(args)
        sdk_ok = sdk_test(args, sdk)

    print()
    print("=" * 62)
    print("测试结论")
    print("=" * 62)
    if raw_ok is not None:
        print(f"  RAW CAN 层 : {'PASS' if raw_ok else 'FAIL'}")
    if sdk_ok is not None:
        print(f"  SDK 反馈层 : {'PASS' if sdk_ok else 'FAIL'}")
    results = [r for r in (raw_ok, sdk_ok) if r is not None]
    all_ok = bool(results) and all(results)
    print(f"  总体       : {'PASS 通信正常，可进入后续开发' if all_ok else 'FAIL 请按上方排查建议逐项检查'}")
    return 0 if all_ok else 1


if __name__ == "__main__":
    sys.exit(main())
