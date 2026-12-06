# -*- coding: utf-8 -*-
"""
PIPER-X 使能/失能/回零/单轴 5° 测试 —— RDK X5 迁移版（jim-hand / SocketCAN）

交互方式：
  回车（Enter/OK）→ 未使能则上使能，已使能则下使能（每次按只翻转一次）
  z + 回车         → 回零：全关节走 MOVE J 到 0 位、夹爪回 0（需先上使能）
  1~6 + 回车       → 单独让轴1~轴6 转 5°（相对当前位置，CAN 模式 / MOVE J 关节运动）。
                     优先正方向 +5°；若该轴正方向已达限位，则改负方向 -5°，
                     并在日志中明确标注「负方向」。按 SDK 限位表：
                     轴1[-150,150] 轴2[0,180] 轴3[-170,0] 轴4[-100,100]
                     轴5[-70,70] 轴6[-120,120]（故回零后按 3 必为负方向）
  q + 回车         → 退出（退出时若仍使能，会自动发送失能指令保安全）

使能判定（与官方 demo piper_ctrl_enable.py / piper_ctrl_disable.py 一致）：
  上使能 : 循环 EnablePiper() 直到 6 个关节 driver_enable_status 全部为 True
  下使能 : 循环 DisablePiper() 直到 6 个关节 driver_enable_status 全部为 False
  每次翻转后打印 GetArmEnableStatus() 各关节使能位与 GetArmStatus() 状态帧

运行示例（RDK X5 板端，工作目录 ~/piper_test/；默认 --channel can_arm1）：
  ./rdk_x5/deploy.sh can                                   # 激活两路固定命名接口
  python3 rdk_x5/test_enable_toggle.py --channel can_arm1  # 第一臂
  python3 rdk_x5/test_enable_toggle.py --channel can_arm2  # 第二臂
  ./rdk_x5/deploy.sh run --channel can_arm1               # 等价（deploy.sh 透传参数）

前置条件（同 test_arm_comm.py）：
  - 接口名必须按 USB 序列号绑定：can_arm1 / can_arm2；can0 是板载 SPI CAN，勿用
  - CAN 已激活为 1 Mbps 经典 CAN（禁止 fd on），两端 120Ω 终端电阻
  - 完全退出松灵上位机（USB-CAN 设备同一时刻只能被一个程序占用）
  - 机械臂 24V 供电、状态灯绿色闪烁、处于 CAN 模式 / 从臂模式
    （注意：主臂模式下无法使能）
  - 若之前用过拖动示教：确保示教指示灯长灭，并在上位机中
    先把操作模式切到「待机模式」，再切到「CAN 模式」

安全提示：上使能后 6 个关节会上电保持当前位置（带力），
  按回车前请确认机械臂周围空旷、支架撑稳。
"""
import argparse
import platform
import signal
import struct
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
BITRATE_DEFAULT = 1_000_000
TOGGLE_TIMEOUT_S = 3.0           # 单次翻转确认超时
JOINT_STEP_DEG = 5.0             # 数字键 1~6 的转动增量（度）
DEG_UNIT = 1000.0                # JointCtrl/JointMsg 角度单位：0.001°
# 各关节限位（度），取自 piper_sdk interface JointCtrl() 注释中的 limit(angle)
JOINT_LIMITS_DEG = (
    (-150.0, 150.0),   # 轴1
    (0.0, 180.0),      # 轴2
    (-170.0, 0.0),     # 轴3（正方向最大 0°，零位时只能往负）
    (-100.0, 100.0),   # 轴4
    (-70.0, 70.0),     # 轴5
    (-120.0, 120.0),   # 轴6
)
MOVE_TIMEOUT_S = 15.0            # 单段 MOVE J 到位等待上限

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



def _fix_console() -> None:
    try:
        if sys.stdout.encoding and sys.stdout.encoding.lower().replace("-", "") != "utf8":
            sys.stdout.reconfigure(encoding="utf-8")
    except Exception:
        pass


def _default_iface():
    # RDK X5: 按 USB 序列号固定的第一臂接口；第二臂显式 --channel can_arm2
    # 绝不用 can0（板载 SPI TCAN）/ can1 / can2 / can_piper（会漂移或互换）
    return "socketcan", "can_arm1"


def parse_args() -> argparse.Namespace:
    iface, channel = _default_iface()
    p = argparse.ArgumentParser(
        description="PIPER-X 使能/失能翻转测试（回车 = OK，按一次翻转一次）",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    p.add_argument("--interface", default=iface, help="python-can 接口名（RDK X5 固定 socketcan）")
    p.add_argument("--channel", default=channel, help="SocketCAN 固定接口名（can_arm1 / can_arm2）")
    p.add_argument("--bitrate", type=int, default=BITRATE_DEFAULT, help="CAN 波特率（实际由 ip link 设置）")
    p.add_argument("--sdk-dir", default="", help="piper_sdk 源码根目录（留空则自动在本目录查找）")
    return p.parse_args()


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
    """按 test_arm_comm.py 的连接方式打开 CAN 并启动接收线程。"""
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


def joint_enable_list(piper) -> list:
    """6 个关节 driver_enable_status；读不到时返回 None。"""
    try:
        lst = piper.GetArmEnableStatus()
        return list(lst) if lst else None
    except Exception:
        return None


def arm_status_line(piper) -> str:
    """状态帧摘要：ctrl_mode / arm_status。"""
    try:
        st = piper.GetArmStatus()
        if st is None:
            return "status=None"
        a = st.arm_status
        return f"ctrl_mode={a.ctrl_mode:#04x} arm_status={a.arm_status:#04x}"
    except Exception as e:
        return f"status_err={type(e).__name__}"


def print_enable_state(piper, tag: str) -> None:
    lst = joint_enable_list(piper)
    if lst is None:
        print(f"  [{tag}] 各关节使能位: 未知（读不到反馈）")
    else:
        marks = "".join("1" if x else "0" for x in lst)
        print(f"  [{tag}] 关节使能位(1-6): {marks}  {'全部使能' if all(lst) else ('全部失能' if not any(lst) else '部分使能')}")
    print(f"  [{tag}] {arm_status_line(piper)}")


def do_enable(piper) -> bool:
    print(">>> 上使能：循环发送 EnableArm(7)，等待 6 关节使能位全部为 True ...")
    t0 = time.monotonic()
    while time.monotonic() - t0 < TOGGLE_TIMEOUT_S:
        if piper.EnablePiper():
            print(f"  [OK] 全部关节已使能（耗时 {time.monotonic() - t0:.2f}s）")
            print_enable_state(piper, "ENABLED")
            return True
        time.sleep(0.01)
    print("  [FAIL] 使能确认超时：检查机械臂是否为 CAN 模式/从臂模式（主臂模式无法使能）")
    print_enable_state(piper, "TIMEOUT")
    return False


def do_disable(piper) -> bool:
    print(">>> 下使能：循环发送 DisableArm(7)，等待 6 关节使能位全部为 False ...")
    t0 = time.monotonic()
    while time.monotonic() - t0 < TOGGLE_TIMEOUT_S:
        if not piper.DisablePiper():
            print(f"  [OK] 全部关节已失能（耗时 {time.monotonic() - t0:.2f}s）")
            print_enable_state(piper, "DISABLED")
            return True
        time.sleep(0.01)
    print("  [FAIL] 失能确认超时")
    print_enable_state(piper, "TIMEOUT")
    return False


def joint_feedback_deg(piper):
    """六关节当前角度（度），反馈单位 0.001°；读不到返回 None。"""
    try:
        jm = piper.GetArmJointMsgs()
        if jm is None:
            return None
        js = jm.joint_state
        return [getattr(js, f"joint_{i}") / DEG_UNIT for i in range(1, 7)]
    except Exception:
        return None


def do_joint_step(piper, idx) -> bool:
    """轴 idx+1 单独转 5°（相对当前位置增量，CAN 模式 / MOVE J 关节运动）。

    优先正方向 +5°；正方向越限时改负方向 -5°，并明确打印「负方向」。
    其余关节目标保持当前反馈角度不变。
    """
    joint_no = idx + 1
    lst = joint_enable_list(piper)
    if not lst or not all(lst):
        print(f"  [SKIP] 未上使能，请先按回车（OK）上使能后再动轴{joint_no}")
        return False
    angles = joint_feedback_deg(piper)
    if angles is None:
        print("  [FAIL] 读不到关节反馈，无法确定起点，不发送运动指令")
        return False
    start = angles[idx]
    lo, hi = JOINT_LIMITS_DEG[idx]
    if start + JOINT_STEP_DEG <= hi + 1e-6:
        delta, dir_tag, dir_note = +JOINT_STEP_DEG, "正方向", ""
    elif start - JOINT_STEP_DEG >= lo - 1e-6:
        delta, dir_tag = -JOINT_STEP_DEG, "负方向"
        dir_note = f"【负方向】轴{joint_no} 正方向已达限位({hi:.0f}°)，自动改走负方向"
    else:
        print(f"  [FAIL] 轴{joint_no} 当前 {start:.2f}°，正负两个方向都不足 5° 余量")
        return False
    target_deg = start + delta
    targets = list(angles)                     # 其余关节保持当前角度，只动目标轴
    targets[idx] = target_deg
    joints = [round(x * DEG_UNIT) for x in targets]
    if dir_note:
        print(f"  {dir_note}")
    print(f">>> 轴{joint_no} {dir_tag} {delta:+.2f}°：当前 {start:.2f}° -> 目标 {target_deg:.2f}°（CAN/MOVE J，速度30%）")
    piper.ModeCtrl(0x01, 0x01, 30, 0x00)   # 操作模式 CAN + 运动方式 MOVE J + 速度 30%
    time.sleep(0.05)
    t0 = time.monotonic()
    while time.monotonic() - t0 < 0.5:     # 短时连发指令流，保证指令被接收
        piper.JointCtrl(*joints)              # 只改目标轴，其余关节保持当前位置
        time.sleep(0.02)
    print(f"  已发出轴{joint_no}目标（{dir_tag}），等待到位 ...")
    time.sleep(0.25)                       # 避开上一目标遗留的 motion_status=0
    t0 = time.monotonic()
    while time.monotonic() - t0 < MOVE_TIMEOUT_S:
        now_angles = joint_feedback_deg(piper)
        now = now_angles[idx] if now_angles else None
        try:
            st = piper.GetArmStatus()
            ms = st.arm_status.motion_status if st is not None else None
        except Exception:
            ms = None
        if now is not None and abs(now - target_deg) <= 0.2 and ms == 0x00:
            print(f"  [OK] 轴{joint_no}到位：{now:.2f}°（{dir_tag} {delta:+.2f}°，耗时 {time.monotonic() - t0:.2f}s）")
            print_enable_state(piper, f"J{joint_no}{'+' if delta > 0 else '-'}5")
            return True
        time.sleep(0.05)
    print(f"  [WARN] 未确认轴{joint_no}到位（反馈角度/到位标志），请目视确认（检查有无碰撞/卡阻）")
    return False


def do_go_zero(piper) -> bool:
    """回零（参考官方 demo piper_ctrl_go_zero.py，需已上使能）；与数字键动作相互独立。"""
    lst = joint_enable_list(piper)
    if not lst or not all(lst):
        print("  [SKIP] 未上使能，请先按回车（OK）上使能后再回零")
        return False
    print(">>> 回零：ModeCtrl(CAN/MOVEJ/30) -> JointCtrl(全0) -> GripperCtrl(0) ...")
    piper.ModeCtrl(0x01, 0x01, 30, 0x00)   # CAN 指令控制 + MOVE J + 速度比例 30%
    time.sleep(0.05)
    t0 = time.monotonic()
    while time.monotonic() - t0 < 0.5:     # 短时连发指令流，保证指令被接收
        piper.JointCtrl(0, 0, 0, 0, 0, 0)  # 六关节目标 0 位
        piper.GripperCtrl(0, 1000, 0x01, 0)  # 夹爪回 0 位（0.001mm）并保持使能
        time.sleep(0.02)
    print("  已发出回零目标，等待到位反馈（motion_status=0x00）...")
    t0 = time.monotonic()
    while time.monotonic() - t0 < 15.0:
        try:
            st = piper.GetArmStatus()
            ms = st.arm_status.motion_status if st is not None else None
        except Exception:
            ms = None
        if ms == 0x00:
            print(f"  [OK] 已回到零位（耗时 {time.monotonic() - t0:.2f}s）")
            print_enable_state(piper, "ZERO")
            return True
        time.sleep(0.05)
    print("  [WARN] 15s 内未收到到位反馈，请目视确认机械臂是否已回零（检查有无碰撞/卡阻）")
    return False


def main() -> int:
    _fix_console()
    _install_signal_handlers()
    args = parse_args()
    print("=" * 62)
    print("PIPER-X 使能/失能/回零/单轴 5° 测试（回车 = OK 键，按一次翻转一次）")
    print("=" * 62)
    print("  上使能后 6 关节会带电保持当前位置，请确认周围空旷、支架撑稳。")

    sdk = load_sdk(args)
    if sdk is None:
        return 1
    try:
        piper = connect(args, sdk)
    except Exception as e:
        print(f"[FAIL] 连接失败：{type(e).__name__}: {e}")
        print("  排查：./rdk_x5/deploy.sh can；ip -d link show can_arm1；确认 udev 规则已生效")
        return 1

    # 先被动等 1 秒，读一帧使能基线
    time.sleep(1.0)
    print("  当前基线状态：")
    print_enable_state(piper, "BASELINE")

    enabled = bool(all(joint_enable_list(piper) or []))
    print()
    print("-" * 62)
    print("按【回车】= OK：未使能则上使能，已使能则下使能。")
    print("输入 z 回车 = 回零（全关节+夹爪 MOVE J 到 0 位，需先上使能）。")
    print("输入 1~6 回车 = 单独让轴1~轴6 转 5°（正方向优先，不可达则负方向并标注）。")
    print("输入 q 回车退出。")
    print("-" * 62)

    ret = 0
    try:
        while True:
            line = input("[OK=回车 / z=回零 / 1~6=转5° / q=退出] > ").strip().lower()
            if line in ("q", "quit", "exit", "退出"):
                break
            if line == "z":
                do_go_zero(piper)
                continue
            if line in ("1", "2", "3", "4", "5", "6"):
                do_joint_step(piper, int(line) - 1)
                continue
            if line not in ("", "k", "ok"):
                print(f"  （忽略输入 {line!r}：回车=翻转使能，z=回零，1~6=对应轴转5°，q=退出）")
                continue
            enabled = do_enable(piper) if not enabled else do_disable(piper)
    except (KeyboardInterrupt, EOFError, _ExitRequest) as e:
        print()
        print(f"[EXIT] 收到退出请求：{e or 'Ctrl+C / EOF'}")
    finally:
        if enabled:
            print("[EXIT] 退出前仍处于使能状态，自动发送失能指令 ...")
            try:
                do_disable(piper)
            except Exception as e:
                print(f"  [WARN] 自动失能异常：{e}")
        try:
            if hasattr(piper, "DisconnectPort"):
                piper.DisconnectPort()
                print("  DisconnectPort() 已调用")
        except Exception:
            pass
        print("测试结束。")
    return ret


if __name__ == "__main__":
    sys.exit(main())
