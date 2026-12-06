# -*- coding: utf-8 -*-
"""
PIPER-X 使能/失能/回零/单轴 5° 测试 —— RDK X5 迁移版（Ubuntu 22.04 + SocketCAN）

交互方式：
  回车（Enter/OK）→ 未使能则上使能，已使能则下使能（每次按只翻转一次）
  z + 回车         → 回零：全关节走 MOVE J 到 0 位、夹爪回 0（需先上使能）
  1~6 + 回车       → 单独让轴1~轴6 转 5°（相对当前位置，CAN 模式 / MOVE J 关节运动）。
                     优先正方向 +5°；若该轴正方向已达限位，则改负方向 -5°，
                     并在日志中明确标注「负方向」。按 SDK 限位表：
                     轴1[-150,150] 轴2[0,180] 轴3[-170,0] 轴4[-100,100]
                     轴5[-70,70] 轴6[-120,120]（故回零后按 3 必为负方向）
  g + 回车         → 夹爪张开/关闭一小段（相对当前行程 ±10 mm，优先张开；
                     张开余量不足则自动改为关闭，并在日志中标注「关闭」）。
                     夹爪由 0x159 独立控制，不要求 6 轴已上使能。
  o + 回车         → 夹爪完全张开（走到最大行程 70 mm）
  c + 回车         → 夹爪完全关闭（走到 0 mm，夹到东西时按 1 N·m 力矩夹持）
  d + 回车         → 立即打印一份现场快照（[DUMP ...]：整机状态 + 故障码位解码 + 最近指令事件）
  q + 回车         → 退出（退出时若仍使能，会自动发送失能指令保安全；
                     若本会话驱动过夹爪，会先把夹爪安全下电：保持行程 + 力矩清零 + 失能）

状态监测（事件驱动，不是流水账）：
  启动后有一个 10 Hz 的后台线程只读采样整机状态，只在「状态变化 / 异常」时打印一行：
    [MON +xx.xxs]   关键字段变化（旧 -> 新）
    [ALERT +xx.xxs] 异常：arm_status / err_code / 驱动器故障位 / 非预期失能 /
                     CAN 收帧停滞 / CAN 错误计数增长
    [DUMP ...]      告警触发或按 d 键时，打印完整现场快照 + 最近 20 条指令事件
  监测字段：0x2A1（ctrl_mode/arm_status/err_code/通信异常位/角度超限位）、
    0x261~0x266（6 轴驱动器状态码：电压/过温/过流/碰撞/驱动错误/使能/堵转）、
    0x2A8（夹爪状态码）、/sys/class/net/<channel>/statistics（CAN 收发包与错误计数）。
  注意：机械臂故障码不锁存，掉电/失能后回读往往全 0，所以必须靠运行时监测抓现场。

新增按键 / 参数：
  d + 回车          → 立即打印一份现场快照（[DUMP ...]）
  --log-file PATH   → 把监测事件与指令事件另存一份到文件（追加模式）
  --keep-gripper    → 退出时不发夹爪失能帧（默认会安全收尾：保持行程 + 力矩清零 + 失能）使能判定（与官方 demo piper_ctrl_enable.py / piper_ctrl_disable.py 一致）：
  上使能 : 循环 EnablePiper() 直到 6 个关节 driver_enable_status 全部为 True
  下使能 : 循环 DisablePiper() 直到 6 个关节 driver_enable_status 全部为 False
  每次翻转后打印 GetArmEnableStatus() 各关节使能位与 GetArmStatus() 状态帧

运行示例（RDK X5 板端，工作目录 ~/piper_test/）：
  ./rdk_x5/deploy.sh all                                    # 一键：装依赖+激活CAN+自检+启动
  python3 rdk_x5/test_enable_toggle.py --channel can0
  python3 rdk_x5/test_enable_toggle.py --channel can_piper   # 用 can_activate.sh 固定接口名后

前置条件（同 test_arm_comm.py）：
  - CAN 已激活为 1 Mbps 经典 CAN（禁止 fd on），两端 120Ω 终端电阻：
      ./rdk_x5/deploy.sh can  或  sudo ip link set can0 up type can bitrate 1000000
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
import threading
import time
from collections import deque
from pathlib import Path

HERE = Path(__file__).resolve().parent
BITRATE_DEFAULT = 1_000_000
TOGGLE_TIMEOUT_S = 3.0           # 单次翻转确认超时
JOINT_STEP_DEG = 5.0             # 数字键 1~6 的转动增量（度）
DEG_UNIT = 1000.0                # JointCtrl/JointMsg 角度单位：0.001°
GRIPPER_STEP_MM = 10.0           # g 键的夹爪开合增量（mm）
GRIPPER_MIN_MM = 0.0             # 夹爪最小行程（mm）
GRIPPER_MAX_MM = 70.0            # 夹爪最大行程（mm），取自 SDK gripper_range=[0.0, 0.07] m
GRIPPER_EFFORT = 1000            # 夹爪力矩，单位 0.001 N·m（1000 = 1 N·m，SDK 允许 0~5000）
GRIPPER_TOL_MM = 0.5             # 夹爪到位判定容差（mm）
GRIPPER_MOVE_TIMEOUT_S = 8.0     # 夹爪到位等待上限（秒）
MM_UNIT = 1000.0                 # GripperCtrl / 夹爪反馈单位：0.001 mm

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
    # RDK X5: Ubuntu 22.04 原生 SocketCAN；接口名可用 --channel 覆盖
    return "socketcan", "can0"


def parse_args() -> argparse.Namespace:
    iface, channel = _default_iface()
    p = argparse.ArgumentParser(
        description="PIPER-X 使能/失能翻转测试（回车 = OK，按一次翻转一次）",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    p.add_argument("--interface", default=iface, help="python-can 接口名（RDK X5 固定 socketcan）")
    p.add_argument("--channel", default=channel, help="SocketCAN 接口名（can0 / can_piper）")
    p.add_argument("--bitrate", type=int, default=BITRATE_DEFAULT, help="CAN 波特率（实际由 ip link 设置）")
    p.add_argument("--sdk-dir", default="", help="piper_sdk 源码根目录（留空则在本目录/上一级目录查找）")
    p.add_argument("--log-file", default="", help="把状态监测事件/指令事件另存到该文件（追加）")
    p.add_argument("--keep-gripper", action="store_true",
                   help="退出时不发夹爪失能帧（默认会安全收尾：保持行程+力矩清零+失能）")
    return p.parse_args()


def _find_sdk_root(args: argparse.Namespace):
    if args.sdk_dir:
        roots = [Path(args.sdk_dir)]
    else:
        # 脚本位于 rdk_x5/，官方 SDK 源码在上一级目录（piper_sdk/）
        roots = [HERE / "piper_sdk", HERE.parent / "piper_sdk",
                 HERE / "piper_sdk-main", HERE.parent / "piper_sdk-main",
                 HERE / "piper_sdk-master", HERE.parent / "piper_sdk-master"]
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
        # ctrl_mode/arm_status 是 SDK 的 IntEnum（重写了 __str__），直接用 #04x 会 ValueError
        return f"ctrl_mode={int(a.ctrl_mode):#04x} arm_status={int(a.arm_status):#04x}"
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
    note_event("上使能：开始循环发送 EnableArm(7)")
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
    note_event("下使能：开始循环发送 DisableArm(7)")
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
    note_event(f"轴{joint_no} {dir_tag} {delta:+.2f}°：{start:.2f}° -> {target_deg:.2f}°")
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
    note_event("回零：ModeCtrl(CAN/MOVE J/30%) + JointCtrl(全0) + GripperCtrl(0)")
    piper.ModeCtrl(0x01, 0x01, 30, 0x00)   # CAN 指令控制 + MOVE J + 速度比例 30%
    time.sleep(0.05)
    t0 = time.monotonic()
    while time.monotonic() - t0 < 0.5:     # 短时连发指令流，保证指令被接收
        piper.JointCtrl(0, 0, 0, 0, 0, 0)  # 六关节目标 0 位
        piper.GripperCtrl(0, 1000, 0x01, 0)  # 夹爪回 0 位（0.001mm）并保持使能
        _mark_gripper_driven()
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


def gripper_feedback(piper):
    """夹爪反馈（CAN 0x2A8）：返回 (行程 mm, 力矩 N·m, 状态码, 模式)；读不到返回 None。"""
    try:
        getter = getattr(piper, "GetArmGripperMsgs_V3", None) or getattr(piper, "GetArmGripperMsgs", None)
        if getter is None:
            return None
        msg = getter()
        if msg is None:
            return None
        st = getattr(msg, "gripper_state", msg)
        val = getattr(st, "grippers_val", None)
        if val is None:
            val = getattr(st, "grippers_angle", None)   # 老接口字段名
        if val is None:
            return None
        effort = getattr(st, "grippers_effort", 0) or 0
        code = getattr(st, "status_code", 0) or 0
        mode = getattr(st, "mode", 0)
        try:
            mode = int(mode)
        except Exception:
            mode = -1
        return (val / MM_UNIT, effort / 1000.0, int(code), mode)
    except Exception:
        return None


def gripper_state_line(piper) -> str:
    """夹爪状态摘要：行程 / 力矩 / 状态码位（使能、回零、故障位）/ 控制模式。"""
    fb = gripper_feedback(piper)
    if fb is None:
        return "夹爪反馈: 未知（读不到 0x2A8 反馈帧）"
    val, effort, code, mode = fb
    faults = [name for bit, name in (
        (0, "电压过低"), (1, "电机过温"), (2, "驱动过流"),
        (3, "驱动过温"), (4, "传感器异常"), (5, "驱动错误"),
    ) if code & (1 << bit)]
    fault_txt = ("故障:" + "/".join(faults)) if faults else "无故障"
    mode_txt = "行程" if mode == 0 else ("角度" if mode == 1 else f"未知({mode})")
    return (f"夹爪反馈: 行程 {val:.2f} mm  力矩 {effort:.3f} N·m  状态码 0x{code:02X}"
            f"（{'已使能' if code & 0x40 else '失能'}，{'已回零' if code & 0x80 else '未回零'}，{fault_txt}）"
            f"  模式={mode_txt}")


def _gripper_reached(piper, target_mm: float) -> bool:
    """夹爪反馈行程是否已进入目标容差（用于「到位即停发」，防止指令堆积）。"""
    fb = gripper_feedback(piper)
    return fb is not None and abs(fb[0] - target_mm) <= GRIPPER_TOL_MM


def _gripper_send(piper, target_mm: float, until=None) -> int:
    """短时连发 0x159 夹爪指令（行程模式 + 夹爪使能）；到位立即停发。

    - 发送间隔由 20 ms 放宽到 CMD_INTERVAL_S(50 ms)，降低总线负载，避免控制器侧指令堆积；
    - until() 返回 True（已到位）就停发，不再固定刷满时间窗；
    - 返回实际发送帧数并打点，便于事后核对「到底发了多少帧」。
    """
    global _GRIPPER_DRIVEN
    val = round(target_mm * MM_UNIT)
    t0 = time.monotonic()
    n = 0
    while time.monotonic() - t0 < CMD_BURST_MAX_S:
        if n > 0 and until is not None and until():
            break
        piper.GripperCtrl(val, GRIPPER_EFFORT, 0x01, 0)  # 0x01 = 使能 / 行程模式
        n += 1
        _GRIPPER_DRIVEN = True
        time.sleep(CMD_INTERVAL_S)
    note_event(f"夹爪 0x159 目标 {target_mm:.2f} mm：实际发送 {n} 帧"
               f"（{time.monotonic() - t0:.2f}s，"
               f"{'已到位提前停发' if _gripper_reached(piper, target_mm) else '未到位，发满窗口'}）")
    return n


def _gripper_wait(piper, target_mm: float, tag: str) -> bool:
    """等待夹爪反馈行程到位（容差 GRIPPER_TOL_MM），超时只告警不报错。"""
    print(f"  已发出夹爪目标 {target_mm:.2f} mm，等待到位 ...")
    t0 = time.monotonic()
    while time.monotonic() - t0 < GRIPPER_MOVE_TIMEOUT_S:
        fb = gripper_feedback(piper)
        if fb is not None and abs(fb[0] - target_mm) <= GRIPPER_TOL_MM:
            print(f"  [OK] 夹爪到位：{fb[0]:.2f} mm（{tag}，耗时 {time.monotonic() - t0:.2f}s）")
            print(f"  [{tag}] {gripper_state_line(piper)}")
            return True
        time.sleep(MON_INTERVAL_S)
    print(f"  [WARN] {GRIPPER_MOVE_TIMEOUT_S:.0f}s 内未确认夹爪到位，请目视确认（检查有无卡阻/夹到异物/未上使能）")
    print(f"  [{tag}] {gripper_state_line(piper)}")
    return False


def _gripper_precheck(piper) -> bool:
    """夹爪动作前置检查：能读到 0x2A8 反馈才发指令。"""
    fb = gripper_feedback(piper)
    if fb is None:
        print("  [FAIL] 读不到夹爪反馈（0x2A8），无法确定起点，不发送指令")
        return False
    lst = joint_enable_list(piper)
    if not lst or not all(lst):
        print("  [INFO] 6 轴当前未上使能：夹爪由 0x159 独立控制，仍会执行；"
              "若夹爪不动，请先按回车上使能后再试")
    return True


def do_gripper_step(piper) -> bool:
    """g 键：夹爪张开/关闭一小段（相对当前行程 ±GRIPPER_STEP_MM，优先张开）。"""
    if not _gripper_precheck(piper):
        return False
    start = gripper_feedback(piper)[0]
    if start + GRIPPER_STEP_MM <= GRIPPER_MAX_MM + 1e-6:
        delta, dir_tag, dir_note = +GRIPPER_STEP_MM, "张开", ""
    elif start - GRIPPER_STEP_MM >= GRIPPER_MIN_MM - 1e-6:
        delta, dir_tag = -GRIPPER_STEP_MM, "关闭"
        dir_note = f"【关闭】夹爪张开已达最大行程({GRIPPER_MAX_MM:.0f} mm)，自动改走关闭方向"
    else:
        print(f"  [FAIL] 夹爪当前 {start:.2f} mm，张开/关闭两个方向都不足 {GRIPPER_STEP_MM:.0f} mm 余量")
        return False
    target_mm = max(GRIPPER_MIN_MM, min(GRIPPER_MAX_MM, start + delta))
    if dir_note:
        print(f"  {dir_note}")
    print(f">>> 夹爪{dir_tag} {delta:+.2f} mm：当前 {start:.2f} mm -> 目标 {target_mm:.2f} mm"
          f"（0x159 行程模式，力矩 {GRIPPER_EFFORT / 1000.0:.1f} N·m）")
    _gripper_send(piper, target_mm, until=lambda: _gripper_reached(piper, target_mm))
    return _gripper_wait(piper, target_mm, f"GRIP_{dir_tag}")


def do_gripper_abs(piper, target_mm: float, tag: str) -> bool:
    """o / c 键：夹爪走到绝对行程（完全张开 / 完全关闭）。"""
    if not _gripper_precheck(piper):
        return False
    start = gripper_feedback(piper)[0]
    target_mm = max(GRIPPER_MIN_MM, min(GRIPPER_MAX_MM, target_mm))
    print(f">>> 夹爪{tag}：当前 {start:.2f} mm -> 目标 {target_mm:.2f} mm"
          f"（0x159 行程模式，力矩 {GRIPPER_EFFORT / 1000.0:.1f} N·m）")
    _gripper_send(piper, target_mm, until=lambda: _gripper_reached(piper, target_mm))
    return _gripper_wait(piper, target_mm, f"GRIP_{tag}")

# ---------------------------------------------------------------------------
# 状态监测（事件驱动）：只在「状态变化 / 异常」时打印一行，不是流水账
# ---------------------------------------------------------------------------
MON_INTERVAL_S = 0.1            # 监测线程采样周期（秒）
MON_STALL_S = 0.5               # CAN 收帧连续无增长多久判定为通信中断（秒）
EVENT_KEEP = 20                 # 指令事件环形缓冲条数（快照回放用）
CMD_INTERVAL_S = 0.05           # 夹爪 0x159 指令发送间隔（秒），降低总线负载防堆积
CMD_BURST_MAX_S = 1.5           # 夹爪指令最长连发窗口（秒），到位立即停发
PROMPT = "[回车=使能 / z=回零 / 1~6=转5° / g=夹爪±10mm / o=张开 / c=关闭 / d=快照 / q=退出] > "

# 0x2A1 Byte0 控制模式
CTRL_MODE_NAME = {
    0x00: "待机", 0x01: "CAN指令控制", 0x02: "示教", 0x03: "以太网",
    0x04: "wifi", 0x05: "遥控器", 0x06: "联动示教输入", 0x07: "离线轨迹",
}
# 0x2A1 Byte1 机械臂状态
ARM_STATUS_NAME = {
    0x00: "正常", 0x01: "急停", 0x02: "无解", 0x03: "奇异点",
    0x04: "目标角度超限", 0x05: "关节通信异常", 0x06: "关节抱闸未打开",
    0x07: "机械臂碰撞", 0x08: "拖动示教超速", 0x09: "关节状态异常",
    0x0A: "其它异常", 0x0B: "示教记录", 0x0C: "示教执行", 0x0D: "示教暂停",
    0x0E: "主控NTC过温", 0x0F: "释放电阻NTC过温",
}
# 0x2A1 Byte2 模式反馈
MODE_FEED_NAME = {
    0x00: "MOVE P", 0x01: "MOVE J", 0x02: "MOVE L",
    0x03: "MOVE C", 0x05: "MOVE CPV", 0x06: "MOVE M",
}
MOTION_STATUS_NAME = {0x00: "已到位", 0x01: "未到位"}
# 0x261~0x266 Byte5 驱动器状态码
JOINT_FOC_BITS = (
    (0, "电压过低"), (1, "电机过温"), (2, "驱动过流"), (3, "驱动过温"),
    (4, "碰撞保护"), (5, "驱动错误"), (6, "已使能"), (7, "堵转保护"),
)
# 0x2A8 Byte6 夹爪状态码
GRIPPER_STATUS_BITS = (
    (0, "电压过低"), (1, "电机过温"), (2, "驱动过流"), (3, "驱动过温"),
    (4, "传感器异常"), (5, "驱动错误"), (6, "已使能"), (7, "已回零"),
)
JOINT_FAULT_BITS = (0, 1, 2, 3, 4, 5, 7)      # 关节故障位（bit6=使能 不算故障）
GRIPPER_FAULT_BITS = (0, 1, 2, 3, 4, 5)       # 夹爪故障位（bit6=使能 bit7=回零 不算故障）

_MON = None                     # 全局监测器实例（main() 中创建）
_GRIPPER_DRIVEN = False         # 本会话是否实际下发过夹爪 0x159 指令


def _as_int(value, default=0) -> int:
    try:
        return int(value)
    except (TypeError, ValueError):
        return default


def _bits_text(code, table, only=None) -> str:
    """把状态码按位翻译成中文；only 指定只关心哪些位。"""
    names = [name for bit, name in table
             if code & (1 << bit) and (only is None or bit in only)]
    return "/".join(names) if names else "无"


def _err_code_text(code: int) -> str:
    """0x2A1 故障码：低字节 bit0-5 = 轴1~6 角度超限，高字节 bit0-5 = 轴1~6 通信异常。"""
    if not code:
        return "无"
    parts = []
    for i in range(6):
        if code & (1 << i):
            parts.append(f"轴{i + 1}角度超限")
        if code & (1 << (8 + i)):
            parts.append(f"轴{i + 1}通信异常")
    return "/".join(parts) if parts else f"未定义位(0x{code:04X})"


def _can_stats(channel: str) -> dict:
    """读取 /sys/class/net/<channel>/statistics（纯只读，Windows/无此接口时返回 None）。"""
    base = Path("/sys/class/net") / str(channel) / "statistics"
    out = {}
    for key in ("rx_packets", "tx_packets", "rx_errors", "tx_errors",
                "rx_dropped", "tx_dropped", "rx_over_errors"):
        try:
            out[key] = int((base / key).read_text().strip())
        except Exception:
            out[key] = None
    return out


def snapshot(piper, channel: str) -> dict:
    """一次性抓取整机状态快照（全部为只读 getter，与主线程共用 SDK 内部互斥锁）。"""
    snap = {"t": time.monotonic()}
    try:
        st = piper.GetArmStatus()
        a = getattr(st, "arm_status", st) if st is not None else None
    except Exception:
        a = None
    if a is None:
        for k in ("ctrl_mode", "arm_status", "mode_feed", "motion_status", "err_code"):
            snap[k] = None
        snap["comm_fault"] = None
        snap["angle_limit"] = None
    else:
        for k in ("ctrl_mode", "arm_status", "mode_feed", "motion_status", "err_code"):
            snap[k] = _as_int(getattr(a, k, 0))
        err = getattr(a, "err_status", None)
        snap["comm_fault"] = [bool(getattr(err, f"communication_status_joint_{i}", False))
                              for i in range(1, 7)]
        snap["angle_limit"] = [bool(getattr(err, f"joint_{i}_angle_limit", False))
                               for i in range(1, 7)]
    try:
        low = piper.GetArmLowSpdInfoMsgs()
        snap["foc"] = [_as_int(getattr(getattr(low, f"motor_{i}", None), "foc_status_code", 0)) & 0xFF
                       for i in range(1, 7)]
    except Exception:
        snap["foc"] = None
    if snap["foc"] is not None:
        # 由驱动器状态码 bit6 直接得到使能位，省掉一次 GetArmEnableStatus()（内部会再读 6 次）
        snap["enable"] = [bool(c & 0x40) for c in snap["foc"]]
    else:
        snap["enable"] = joint_enable_list(piper)
    fb = gripper_feedback(piper)
    snap["gripper"] = None if fb is None else {
        "val": fb[0], "effort": fb[1], "code": fb[2], "mode": fb[3]}
    snap["can"] = _can_stats(channel)
    return snap


def _name(value, table) -> str:
    if value is None:
        return "未知"
    return f"0x{value:02X}({table.get(value, '未定义')})"


class StateMonitor:
    """后台状态监测线程：10 Hz 只读采样，只在「状态变化 / 异常」时输出一行。

    事件驱动，不刷屏：
      [MON +xx.xxs]   关键字段发生变化（旧 -> 新）
      [ALERT +xx.xxs] 异常：arm_status/err_code/驱动故障位/非预期失能/CAN 收帧中断/CAN 错误计数增长
      [DUMP  ...]     告警触发或按 d 键时打印完整现场快照 + 最近指令事件
    """

    def __init__(self, piper, channel: str, log_file: str = ""):
        self.piper = piper
        self.channel = channel
        self.events = deque(maxlen=EVENT_KEEP)
        self.expect_enabled = False
        self.at_prompt = False
        self._stop = threading.Event()
        self._thr = None
        self._prev = None
        self._t0 = time.monotonic()
        self._alerted = set()
        self._pending_alerts = []
        self._rx_last = None
        self._rx_last_change = time.monotonic()
        self._can_prev = None
        self._log = None
        if log_file:
            try:
                self._log = open(log_file, "a", encoding="utf-8")
            except Exception as e:
                print(f"  [WARN] 无法打开日志文件 {log_file}：{type(e).__name__}: {e}")

    # ---------------- 输出 ----------------
    def _write(self, line: str, to_file: bool = True) -> None:
        try:
            if self.at_prompt:
                # 终端正停在 input() 提示符上：先换行，输出完再把提示符补回来
                sys.stdout.write("\n" + line + "\n" + PROMPT)
            else:
                sys.stdout.write(line + "\n")
            sys.stdout.flush()
        except Exception:
            pass
        if to_file and self._log is not None:
            try:
                self._log.write(line + "\n")
                self._log.flush()
            except Exception:
                pass

    def note(self, text: str) -> None:
        """记录一条指令事件（进环形缓冲，快照时回放）。"""
        ts = time.monotonic() - self._t0
        self.events.append((ts, text))
        if self._log is not None:
            try:
                self._log.write(f"[CMD +{ts:6.2f}s] {text}\n")
                self._log.flush()
            except Exception:
                pass

    def set_expect_enabled(self, flag: bool, why: str = "") -> None:
        self.expect_enabled = bool(flag)
        self.note(f"期望 6 轴 -> {'全部使能' if flag else '全部失能'}"
                  + (f"（{why}）" if why else ""))

    def reset_alerts(self) -> None:
        """每条指令执行完重新武装告警，避免同一故障反复刷屏。"""
        self._alerted.clear()
        self._rx_last = None
        self._rx_last_change = time.monotonic()

    # ---------------- 线程 ----------------
    def start(self) -> None:
        self._prev = snapshot(self.piper, self.channel)
        self._thr = threading.Thread(target=self._loop, name="piper-mon", daemon=True)
        self._thr.start()
        self._write(f"[MON] 状态监测已启动：周期 {MON_INTERVAL_S:.2f}s，"
                    f"仅在状态变化/异常时输出；CAN 接口={self.channel}")

    def stop(self) -> None:
        self._stop.set()
        if self._thr is not None:
            self._thr.join(timeout=2.0)
        self._write("[MON] 状态监测已停止")
        if self._log is not None:
            try:
                self._log.close()
            except Exception:
                pass
            self._log = None

    def _loop(self) -> None:
        while not self._stop.wait(MON_INTERVAL_S):
            try:
                snap = snapshot(self.piper, self.channel)
            except Exception as e:
                self._write(f"[MON WARN] 采样异常：{type(e).__name__}: {e}")
                continue
            try:
                self._diff(snap)
                self._watch(snap)
            except Exception as e:
                self._write(f"[MON WARN] 监测异常：{type(e).__name__}: {e}")
            self._prev = snap

    # ---------------- 变化检测 ----------------
    def _view(self, snap: dict) -> dict:
        foc = snap.get("foc")
        en = snap.get("enable")
        cf = snap.get("comm_fault")
        al = snap.get("angle_limit")
        g = snap.get("gripper")
        return {
            "ctrl_mode": _name(snap.get("ctrl_mode"), CTRL_MODE_NAME),
            "arm_status": _name(snap.get("arm_status"), ARM_STATUS_NAME),
            "mode_feed": _name(snap.get("mode_feed"), MODE_FEED_NAME),
            "err_code": "未知" if snap.get("err_code") is None else f"0x{snap['err_code']:04X}",
            "使能位": "".join("1" if x else "0" for x in en) if en else "未知",
            "驱动状态码": " ".join(f"{c:02X}" for c in foc) if foc else "未知",
            "通信异常位": "".join("1" if x else "0" for x in cf) if cf else "未知",
            "角度超限位": "".join("1" if x else "0" for x in al) if al else "未知",
            "夹爪状态码": f"0x{g['code']:02X}" if g else "未知",
        }

    def _diff(self, snap: dict) -> None:
        if self._prev is None:
            return
        cur, old = self._view(snap), self._view(self._prev)
        changed = [f"{k}: {old[k]} -> {cur[k]}" for k in cur if old.get(k) != cur[k]]
        if changed:
            ts = snap["t"] - self._t0
            self._write(f"[MON +{ts:6.2f}s] 状态变化 | " + " | ".join(changed))

    # ---------------- 异常检测 ----------------
    def _alert(self, msg: str, key: str, dump: bool = False) -> None:
        """登记一条告警：同一条指令内同一个 key 只报一次，先攒着，采样周期末统一输出。"""
        if key in self._alerted:
            return
        self._alerted.add(key)
        self._pending_alerts.append((msg, dump))

    def _flush_alerts(self) -> None:
        """把本周期攒下的告警一次性输出；需要现场快照的只打一份（避免刷屏）。"""
        if not self._pending_alerts:
            return
        ts = time.monotonic() - self._t0
        items, self._pending_alerts = self._pending_alerts, []
        for msg, _ in items:
            self._write(f"[ALERT +{ts:6.2f}s] {msg}")
        if any(need_dump for _, need_dump in items):
            reason = items[0][0] + (f"（本周期共 {len(items)} 项告警）" if len(items) > 1 else "")
            self.dump(f"告警：{reason}")

    def _watch(self, snap: dict) -> None:
        a = snap.get("arm_status")
        if a not in (None, 0):
            self._alert(f"arm_status={_name(a, ARM_STATUS_NAME)}", f"arm_status={a}", dump=True)
        ec = snap.get("err_code")
        if ec:
            self._alert(f"err_code=0x{ec:04X}（{_err_code_text(ec)}）", f"err_code={ec}", dump=True)
        foc = snap.get("foc")
        if foc:
            for i, c in enumerate(foc, 1):
                bad = _bits_text(c, JOINT_FOC_BITS, JOINT_FAULT_BITS)
                if bad != "无":
                    self._alert(f"轴{i} 驱动器状态码 0x{c:02X} -> {bad}", f"foc{i}={c}")
        g = snap.get("gripper")
        if g:
            bad = _bits_text(g["code"], GRIPPER_STATUS_BITS, GRIPPER_FAULT_BITS)
            if bad != "无":
                self._alert(f"夹爪状态码 0x{g['code']:02X} -> {bad}", f"grip={g['code']}")
        en = snap.get("enable")
        if self.expect_enabled and en is not None and not any(en):
            self._alert("6 轴使能位掉成 000000（当前期望为全部使能）→ 非预期失能，"
                        "请看下方快照里的 arm_status / err_code / 驱动状态码 / CAN 计数",
                        "unexpected_disable", dump=True)
        can = snap.get("can") or {}
        rx = can.get("rx_packets")
        now = time.monotonic()
        if rx is not None:
            if self._rx_last is None or rx != self._rx_last:
                self._rx_last, self._rx_last_change = rx, now
            elif now - self._rx_last_change >= MON_STALL_S:
                self._alert(f"CAN 收帧停滞 {now - self._rx_last_change:.1f}s"
                            f"（rx_packets 停在 {rx}）→ 疑似 USB-CAN 掉线/重枚举/总线断开",
                            "rx_stall", dump=True)
        if self._can_prev:
            for key, label in (("rx_errors", "接收错误"), ("tx_errors", "发送错误"),
                               ("rx_dropped", "接收丢包"), ("tx_dropped", "发送丢包"),
                               ("rx_over_errors", "接收溢出")):
                p, c = self._can_prev.get(key), can.get(key)
                if p is not None and c is not None and c > p:
                    self._alert(f"CAN {label}计数 {p} -> {c}", f"can_{key}")
        self._can_prev = can
        self._flush_alerts()

    # ---------------- 现场快照 ----------------
    def dump(self, reason: str = "") -> None:
        try:
            snap = snapshot(self.piper, self.channel)
        except Exception as e:
            self._write(f"[DUMP FAIL] 快照失败：{type(e).__name__}: {e}")
            return
        ts = snap["t"] - self._t0
        foc = snap.get("foc")
        en = snap.get("enable")
        cf = snap.get("comm_fault")
        al = snap.get("angle_limit")
        g = snap.get("gripper")
        can = snap.get("can") or {}
        L = ["=" * 62,
             f"[DUMP +{ts:6.2f}s] 现场快照（原因：{reason or '手动'}）",
             f"  0x2A1: ctrl_mode={_name(snap.get('ctrl_mode'), CTRL_MODE_NAME)}"
             f"  arm_status={_name(snap.get('arm_status'), ARM_STATUS_NAME)}"
             f"  mode_feed={_name(snap.get('mode_feed'), MODE_FEED_NAME)}"
             f"  motion_status={_name(snap.get('motion_status'), MOTION_STATUS_NAME)}",
             f"  故障码 err_code=0x{(snap.get('err_code') or 0):04X}"
             f"（{_err_code_text(snap.get('err_code') or 0)}）"
             f"  通信异常位={''.join('1' if x else '0' for x in cf) if cf else '未知'}"
             f"  角度超限位={''.join('1' if x else '0' for x in al) if al else '未知'}",
             f"  关节使能位(1-6)={''.join('1' if x else '0' for x in en) if en else '未知'}"
             f"  期望使能={'是' if self.expect_enabled else '否'}"]
        if foc:
            for i, c in enumerate(foc, 1):
                L.append(f"    轴{i} foc_status_code=0x{c:02X}  {_bits_text(c, JOINT_FOC_BITS)}")
        else:
            L.append("    轴驱动器状态码: 未知（读不到 0x261~0x266）")
        if g:
            L.append(f"  0x2A8: 行程 {g['val']:.2f} mm  力矩 {g['effort']:.3f} N·m"
                     f"  状态码 0x{g['code']:02X}（{_bits_text(g['code'], GRIPPER_STATUS_BITS)}）"
                     f"  模式={'行程' if g['mode'] == 0 else '角度'}")
        else:
            L.append("  0x2A8: 夹爪反馈未知")
        L.append(f"  CAN({self.channel}): rx={can.get('rx_packets')} tx={can.get('tx_packets')}"
                 f" rx_err={can.get('rx_errors')} tx_err={can.get('tx_errors')}"
                 f" rx_drop={can.get('rx_dropped')} tx_drop={can.get('tx_dropped')}"
                 f" rx_over={can.get('rx_over_errors')}")
        L.append(f"  最近指令事件（最多 {EVENT_KEEP} 条）:")
        if self.events:
            for ets, text in self.events:
                L.append(f"    +{ets:6.2f}s  {text}")
        else:
            L.append("    （无）")
        L.append("=" * 62)
        self._write("\n".join(L))


def note_event(text: str) -> None:
    """主流程里打点：记录一条指令事件（监测器未启动时静默忽略）。"""
    if _MON is not None:
        _MON.note(text)


def _reset_alerts() -> None:
    """每条指令执行完重新武装告警（避免同一故障在一条指令里反复刷屏）。"""
    if _MON is not None:
        _MON.reset_alerts()

def gripper_safe_exit(piper, keep: bool = False) -> None:
    """退出前让夹爪安全下电：保持当前行程、力矩清零、关闭夹爪使能（0x00 = 失能/行程模式）。

    只有本会话真的下发过 0x159（_GRIPPER_DRIVEN）才收尾，避免误动；--keep-gripper 时跳过。
    """
    if keep:
        print("[EXIT] --keep-gripper：跳过夹爪收尾，夹爪保持当前状态")
        return
    if not _GRIPPER_DRIVEN:
        return
    fb = gripper_feedback(piper)
    hold_mm = fb[0] if fb is not None else 0.0
    val = round(hold_mm * MM_UNIT)
    print(f"[EXIT] 夹爪安全退出：GripperCtrl(保持行程 {hold_mm:.2f} mm, 力矩 0, 0x00=失能) ...")
    t0 = time.monotonic()
    n = 0
    while time.monotonic() - t0 < 0.3:
        piper.GripperCtrl(val, 0, 0x00, 0)
        n += 1
        time.sleep(CMD_INTERVAL_S)
    note_event(f"夹爪安全退出：0x159 失能帧 {n} 条（保持行程 {hold_mm:.2f} mm）")
    print(f"  [EXIT] {gripper_state_line(piper)}")


def _mark_gripper_driven() -> None:
    """标记本会话已下发过夹爪 0x159 指令（退出时的安全收尾只在这时才发）。"""
    global _GRIPPER_DRIVEN
    _GRIPPER_DRIVEN = True


def main() -> int:
    _fix_console()
    _install_signal_handlers()
    args = parse_args()
    global _MON
    print("=" * 62)
    print("PIPER-X 使能/失能/回零/单轴 5° 测试（回车 = OK 键，按一次翻转一次）")
    print("=" * 62)
    print("  上使能后 6 关节会带电保持当前位置，请确认周围空旷、支架撑稳。")
    print(f"  状态监测：每 {MON_INTERVAL_S:.1f}s 只读采样一次，只在状态变化/异常时打印（事件驱动）。")

    sdk = load_sdk(args)
    if sdk is None:
        return 1
    try:
        piper = connect(args, sdk)
    except Exception as e:
        print(f"[FAIL] 连接失败：{type(e).__name__}: {e}")
        print("  排查：./rdk_x5/deploy.sh can 激活 CAN；ip -details link show can0；candump can0")
        return 1

    # 先被动等 1 秒，读一帧使能基线
    time.sleep(1.0)
    print("  当前基线状态：")
    print_enable_state(piper, "BASELINE")
    print(f"  [BASELINE] {gripper_state_line(piper)}")

    _MON = StateMonitor(piper, args.channel, args.log_file)
    _MON.start()

    enabled = bool(all(joint_enable_list(piper) or []))
    _MON.set_expect_enabled(enabled, "启动基线")
    print()
    print("-" * 62)
    print("按【回车】= OK：未使能则上使能，已使能则下使能。")
    print("输入 z 回车 = 回零（全关节+夹爪 MOVE J 到 0 位，需先上使能）。")
    print("输入 1~6 回车 = 单独让轴1~轴6 转 5°（正方向优先，不可达则负方向并标注）。")
    print("输入 g 回车 = 夹爪张开/关闭 10 mm（优先张开，不可达则改为关闭并标注）。")
    print("输入 o 回车 = 夹爪完全张开（70 mm）；输入 c 回车 = 夹爪完全关闭（0 mm）。")
    print("输入 d 回车 = 立即打印现场快照（整机状态 + 故障码位解码 + 最近指令事件）。")
    print("输入 q 回车退出。")
    print("-" * 62)

    ret = 0
    try:
        while True:
            if _MON is not None:
                _MON.at_prompt = True
            try:
                line = input(PROMPT).strip().lower()
            finally:
                if _MON is not None:
                    _MON.at_prompt = False
            if line in ("q", "quit", "exit", "退出"):
                break
            if line == "d":
                if _MON is not None:
                    _MON.dump("手动请求")
                continue
            if line == "z":
                do_go_zero(piper)
                _reset_alerts()
                continue
            if line in ("1", "2", "3", "4", "5", "6"):
                do_joint_step(piper, int(line) - 1)
                _reset_alerts()
                continue
            if line == "g":
                do_gripper_step(piper)
                _reset_alerts()
                continue
            if line == "o":
                do_gripper_abs(piper, GRIPPER_MAX_MM, "完全张开")
                _reset_alerts()
                continue
            if line == "c":
                do_gripper_abs(piper, GRIPPER_MIN_MM, "完全关闭")
                _reset_alerts()
                continue

            if line not in ("", "k", "ok"):
                print(f"  （忽略输入 {line!r}：回车=翻转使能，z=回零，1~6=对应轴转5°，g=夹爪±10mm，o=张开，c=关闭，d=快照，q=退出）")
                continue
            if _MON is not None:
                _MON.set_expect_enabled(not enabled, "回车翻转")
            enabled = do_enable(piper) if not enabled else do_disable(piper)
            if _MON is not None:
                _MON.set_expect_enabled(enabled, "翻转结果")
            _reset_alerts()
    except (KeyboardInterrupt, EOFError, _ExitRequest) as e:
        print()
        print(f"[EXIT] 收到退出请求：{e or 'Ctrl+C / EOF'}")
    finally:
        if _MON is not None:
            _MON.at_prompt = False
            _MON.set_expect_enabled(False, "程序退出")
        try:
            gripper_safe_exit(piper, args.keep_gripper)
        except Exception as e:
            print(f"  [WARN] 夹爪收尾异常：{type(e).__name__}: {e}")
        if enabled:
            print("[EXIT] 退出前仍处于使能状态，自动发送失能指令 ...")
            try:
                do_disable(piper)
            except Exception as e:
                print(f"  [WARN] 自动失能异常：{e}")
        if _MON is not None:
            try:
                _MON.dump("程序退出前最终快照")
            except Exception as e:
                print(f"  [WARN] 快照异常：{type(e).__name__}: {e}")
            _MON.stop()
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
