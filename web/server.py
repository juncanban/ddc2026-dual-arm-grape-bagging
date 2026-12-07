#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""双臂 PiPER-X Web 控制桥接服务（Python 标准库实现，板端无需额外依赖）。

浏览器 -> HTTP API -> piper_sdk -> 两路 CAN（can_arm1 / can_arm2）。

设计要点：
- 业务函数全部复用 cli/test_enable_toggle.py（以模块方式加载），
  包括 connect / do_enable / do_disable / joint_feedback_deg /
  do_gripper_abs / gripper_feedback / snapshot / JOINT_LIMITS_DEG，避免重复实现。
- SDK 按 can_name 做单例：两个不同通道名得到两个独立实例，各自独立收发线程。
- 所有运动指令串行执行（全局 RLock），防止两臂指令交错；使能、急停校验齐全。
- 主区按住 +/- 连续点动：后端后台线程高频发小步 JointCtrl、松开保持当前角度停止。
- 调试区单次上限默认 10°，可由前端在服务端硬上限内调整；与主区参数完全分开。
- 安全测试模式：连续/普通单次相对位移 ≤5°；机械限位仅展示参考，越限保持轴自动拉回边界。
- 默认只监听 127.0.0.1；需要局域网访问时显式 --host 0.0.0.0 并配 --token。
- --demo 可在无硬件环境下用模拟臂跑通前端与全部 API。

启动示例（RDK X5，两路 USB-CAN 已按 udev 固定为 can_arm1 / can_arm2）：
    python3 web/server.py --interface socketcan \
        --arm1-channel can_arm1 --arm2-channel can_arm2 \
        --host 127.0.0.1 --port 8080

离线自检：
    python3 web/server.py --demo --port 8080
"""

import argparse
import importlib.util
import json
import signal
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from types import SimpleNamespace
from urllib.parse import urlparse

ROOT = Path(__file__).resolve().parent.parent
TOGGLE_CANDIDATES = (
    ROOT / "cli" / "test_enable_toggle.py",
    ROOT / "cli" / "arm" / "test_enable_toggle.py",
    ROOT / "rdk_x5" / "test_enable_toggle.py",
)
TOGGLE_PATH = TOGGLE_CANDIDATES[0]

ARMS = ("arm1", "arm2")          # 对外固定名称；实际 CAN 通道由命令行指定
MAX_SINGLE_MOVE_DEG = 5.0        # 安全测试模式：连续/普通单次相对位移上限 ±5°
DEBUG_MAX_SINGLE_MOVE_DEG = 10.0 # 独立调试区默认单次相对位移上限
DEBUG_MAX_STEP_CEILING = 30.0    # 调试区可调硬上限（服务端校验）
CONT_STEP_DEG = 0.5              # 连续点动每次相对角度（高频小步）
CONT_PERIOD_S = 0.04             # 连续点动后端发送周期（约 25Hz）
CONT_SPEED_DEFAULT = 15          # 连续点动默认速度（慢速，便于摆工作区）
CONT_JOG_BURST_S = 0.02          # 兼容单拍 /api/jog 的短发时长
CONT_STOP_BURST_S = 0.05         # 松开时保持当前角度的短发时长
CONT_JOIN_TIMEOUT_S = 1.0        # 停止时等待后台线程退出的上限
STEP_EPS = 0.05                  # 前端输入框/反馈保留 1 位小数时的容差
ZERO_STEP_DEG = 5.0              # 回零时也按每步 ≤5° 分步靠近 0
ZERO_TOL_DEG = 0.2               # 回零到位容差
LAST_NOTE = ""                   # 本次动作给前端的附加提示
LOCK = threading.RLock()
CONT_LOCK = threading.RLock()
CONT_SESSION = None              # 后端连续点动线程会话
CONT_ERROR = ""                  # 连续点动线程最近一次异常
PIPERS = {}                      # {"arm1": piper, "arm2": piper}
CHANNELS = {}                    # {"arm1": "can_arm1", ...}
TOGGLE = None                    # test_enable_toggle 模块
DEMO = False
DEMO_STATE = {}                  # 仅 --demo 使用
SHUTDOWN = threading.Event()


# ---------------------------------------------------------------------------
# 模拟臂（仅 --demo）
# ---------------------------------------------------------------------------
class _DemoJointState:
    def __init__(self, angles):
        for i, a in enumerate(angles, 1):
            setattr(self, f"joint_{i}", int(round(a * 1000)))


class _DemoArmStatus:
    def __init__(self, ctrl=0x01, status=0x00, motion=0x00, err=0):
        self.ctrl_mode = ctrl
        self.arm_status = status
        self.mode_feed = 0x01
        self.motion_status = motion
        self.err_code = err
        self.err_status = SimpleNamespace(
            **{f"communication_status_joint_{i}": False for i in range(1, 7)},
            **{f"joint_{i}_angle_limit": False for i in range(1, 7)},
        )


class _DemoMsg:
    def __init__(self, **kw):
        self.__dict__.update(kw)


class DemoPiper:
    """只实现 snapshot / 控制路径会调用到的 getter，接口与 SDK 对齐。"""

    def __init__(self, channel):
        self.channel = channel
        self._angles = [0.0] * 6
        self._enabled = False
        self._grip = 0.0
        self._effort = 0.0
        self._code = 0x00
        self._mode = 0
        self._motion = 0x00

    def GetArmEnableStatus(self):
        return [self._enabled] * 6

    def GetArmJointMsgs(self):
        return _DemoMsg(joint_state=_DemoJointState(self._angles))

    def GetArmStatus(self):
        return _DemoMsg(arm_status=_DemoArmStatus(motion=self._motion))

    def GetArmLowSpdInfoMsgs(self):
        return _DemoMsg(**{
            f"motor_{i}": SimpleNamespace(foc_status_code=(0x40 if self._enabled else 0))
            for i in range(1, 7)
        })

    def GetArmGripperMsgs(self):
        return _DemoMsg(gripper_state=SimpleNamespace(
            grippers_val=int(round(self._grip * 1000)),
            grippers_effort=int(round(self._effort * 1000)),
            status_code=self._code,
            mode=self._mode,
        ))

    def EnablePiper(self):
        self._enabled = True
        return True

    def DisablePiper(self):
        self._enabled = False
        return True

    def ModeCtrl(self, *args):
        return True

    def JointCtrl(self, *joints):
        self._angles = [int(x) / 1000.0 for x in joints[:6]]
        self._motion = 0x00
        return True

    def GripperCtrl(self, val, effort, mode, _):
        self._grip = val / 1000.0
        self._effort = effort / 1000.0
        self._code = (0x40 if mode else 0x00)
        self._mode = 0
        return True

    def DisconnectPort(self):
        return True


# ---------------------------------------------------------------------------
# 兼容层：本地旧版 test_enable_toggle.py 可能缺少夹爪/快照接口
# ---------------------------------------------------------------------------
def _compat_gripper_feedback(piper):
    try:
        msg = piper.GetArmGripperMsgs()
        gs = msg.gripper_state
        return (getattr(gs, "grippers_val", 0) / 1000.0,
                getattr(gs, "grippers_effort", 0) / 1000.0,
                getattr(gs, "status_code", 0),
                getattr(gs, "mode", 0))
    except Exception:
        return None


def _compat_do_gripper_abs(piper, target_mm, tag="WEB"):
    lo = getattr(TOGGLE, "GRIPPER_MIN_MM", 0.0)
    hi = getattr(TOGGLE, "GRIPPER_MAX_MM", 70.0)
    val = max(lo, min(hi, float(target_mm)))
    try:
        piper.GripperCtrl(round(val * 1000), 0, 0x00, 0x00)
    except Exception:
        return False
    return True


def _compat_gripper_safe_exit(piper, keep=False):
    cur = _compat_gripper_feedback(piper)
    val = cur[0] if cur else getattr(TOGGLE, "GRIPPER_MIN_MM", 0.0)
    return _compat_do_gripper_abs(piper, val, "EXIT")


def _compat_snapshot(piper, channel):
    enable = []
    try:
        enable = TOGGLE.joint_enable_list(piper)
    except Exception:
        pass
    arm = None
    try:
        msg = piper.GetArmStatus()
        arm = getattr(msg, "arm_status", None) if msg is not None else None
    except Exception:
        pass
    err = getattr(arm, "err_status", None) if arm is not None else None
    comm = [bool(getattr(err, f"communication_status_joint_{i}", False))
            for i in range(1, 7)]
    limits = [bool(getattr(err, f"joint_{i}_angle_limit", False))
              for i in range(1, 7)]
    g = _compat_gripper_feedback(piper)
    grip = {"val": g[0] if g else 0.0, "effort": g[1] if g else 0.0,
            "code": g[2] if g else 0, "mode": g[3] if g else 0}
    return {
        "enable": enable,
        "gripper": grip,
        "ctrl_mode": getattr(arm, "ctrl_mode", None),
        "arm_status": getattr(arm, "arm_status", None),
        "motion_status": getattr(arm, "motion_status", None),
        "err_code": getattr(arm, "err_code", None),
        "comm_fault": comm,
        "angle_limit": limits,
        "can": {"rx_packets": 0, "tx_packets": 0,
                "rx_errors": 0, "tx_errors": 0},
    }


def _apply_toggle_compat(mod):
    for key, value in (("GRIPPER_MIN_MM", 0.0), ("GRIPPER_MAX_MM", 70.0),
                       ("GRIPPER_STEP_MM", 10.0)):
        if not hasattr(mod, key):
            setattr(mod, key, value)
    for key, value in (("gripper_feedback", _compat_gripper_feedback),
                       ("do_gripper_abs", _compat_do_gripper_abs),
                       ("gripper_safe_exit", _compat_gripper_safe_exit),
                       ("snapshot", _compat_snapshot)):
        if not hasattr(mod, key):
            setattr(mod, key, value)
    return mod


# ---------------------------------------------------------------------------
# 初始化 / 清理
# ---------------------------------------------------------------------------
def load_toggle_module():
    """按文件路径加载 test_enable_toggle.py（兼容板端与本地两种目录布局）。"""
    global TOGGLE_PATH
    path = next((p for p in TOGGLE_CANDIDATES if p.is_file()), None)
    if path is None:
        raise RuntimeError("找不到 test_enable_toggle.py，已尝试: " +
                           ", ".join(str(p) for p in TOGGLE_CANDIDATES))
    TOGGLE_PATH = path
    spec = importlib.util.spec_from_file_location("arm_toggle", str(path))
    if spec is None or spec.loader is None:
        raise RuntimeError(f"无法加载 {path}")
    mod = importlib.util.module_from_spec(spec)
    sys.modules["arm_toggle"] = mod
    spec.loader.exec_module(mod)
    return _apply_toggle_compat(mod)


def init_arms(args):
    global TOGGLE, DEMO
    DEMO = args.demo
    TOGGLE = load_toggle_module()
    channels = {"arm1": args.arm1_channel, "arm2": args.arm2_channel}

    if args.demo:
        for arm in ARMS:
            PIPERS[arm] = DemoPiper(channels[arm])
            CHANNELS[arm] = channels[arm]
        print("[DEMO] 已创建两个模拟臂，不连接真实 CAN")
        return

    sdk = TOGGLE.load_sdk(SimpleNamespace(sdk_dir=args.sdk_dir))
    if sdk is None:
        raise RuntimeError("piper_sdk 导入失败")
    for arm in ARMS:
        ns = SimpleNamespace(channel=channels[arm], interface=args.interface,
                             bitrate=args.bitrate, sdk_dir=args.sdk_dir)
        print(f"[INIT] 连接 {arm}: interface={args.interface} channel={channels[arm]}")
        PIPERS[arm] = TOGGLE.connect(ns, sdk)
        CHANNELS[arm] = channels[arm]
        time.sleep(0.3)
    time.sleep(1.0)  # 等一帧基线反馈


def safe_shutdown(*_):
    """SIGINT/SIGTERM/进程退出：先夹爪安全收尾，再两臂失能，最后断开端口。"""
    if SHUTDOWN.is_set():
        return
    SHUTDOWN.set()
    stop_continuous(send_hold=False)
    with LOCK:
        for arm in ARMS:
            piper = PIPERS.get(arm)
            if piper is None:
                continue
            try:
                if not DEMO and TOGGLE is not None:
                    TOGGLE.gripper_safe_exit(piper, keep=False)
            except Exception as e:
                print(f"[EXIT] {arm} 夹爪收尾异常: {e}", file=sys.stderr)
            try:
                if TOGGLE is not None:
                    TOGGLE.do_disable(piper)
            except Exception as e:
                print(f"[EXIT] {arm} 失能异常: {e}", file=sys.stderr)
            try:
                if hasattr(piper, "DisconnectPort"):
                    piper.DisconnectPort()
            except Exception:
                pass
    print("[EXIT] 两臂已失能并断开，服务退出")


# ---------------------------------------------------------------------------
# 业务动作（全部在 LOCK 内调用）
# ---------------------------------------------------------------------------
def _check_arm(arm):
    if arm not in PIPERS:
        raise ValueError(f"未知机械臂 {arm}，可选: {list(ARMS)}")
    return PIPERS[arm]


def _require_enabled(piper):
    lst = TOGGLE.joint_enable_list(piper)
    if not lst or not all(lst):
        raise RuntimeError("机械臂未上使能（或未读到使能反馈），请先点「使能」")


def _target_arms(arm):
    """arm='all' 展开为两条臂；其余必须是 ARMS 中的单个名称。"""
    if arm == "all":
        return list(ARMS)
    _check_arm(arm)
    return [arm]


def act_enable(arm):
    results = [TOGGLE.do_enable(_check_arm(a)) for a in _target_arms(arm)]
    return all(results)


def act_disable(arm):
    results = [TOGGLE.do_disable(_check_arm(a)) for a in _target_arms(arm)]
    return all(results)


def act_zero(arm):
    """回零：每个关节每步最多 5° 向 0 靠近，全部到位后夹爪回 0。"""
    arms = _target_arms(arm)
    for a in arms:
        piper = _check_arm(a)
        _require_enabled(piper)
        for _ in range(40):
            angles = TOGGLE.joint_feedback_deg(piper)
            if angles is None:
                raise RuntimeError(f"{a} 读不到关节反馈，不执行回零")
            if all(abs(v) <= ZERO_TOL_DEG for v in angles):
                break
            for i, v in enumerate(angles):
                if abs(v) <= ZERO_TOL_DEG:
                    continue
                if v > 0:
                    target = max(v - ZERO_STEP_DEG, 0.0)
                else:
                    target = min(v + ZERO_STEP_DEG, 0.0)
                act_joint(a, i + 1, target, 30)
        else:
            raise RuntimeError(f"{a} 回零步数超限（40 步），请检查关节反馈")
        TOGGLE.do_gripper_abs(piper, TOGGLE.GRIPPER_MIN_MM, "WEB")
    return True


def _prepare_joint_targets(arm, idx, target, max_step, angles=None):
    """校验单步位移，并把越限的保持轴显式拉回 SDK 命令限位边界。"""
    piper = _check_arm(arm)
    _require_enabled(piper)
    if not 0 <= idx < 6:
        raise ValueError("joint 必须是 1~6")
    if angles is None:
        angles = TOGGLE.joint_feedback_deg(piper)
    if angles is None:
        raise RuntimeError("读不到关节反馈，不发送运动指令")
    delta = target - angles[idx]
    if abs(delta) > max_step + STEP_EPS:
        raise ValueError(
            f"安全测试模式：轴{idx + 1} 单次相对位移 {delta:+.2f}°"
            f"（当前 {angles[idx]:.2f}° → 目标 {target:.2f}°）"
            f"超过 ±{max_step:.0f}°")
    global LAST_NOTE
    LAST_NOTE = ""
    targets = list(angles)
    recovered = []
    for i, (v, (lo, hi)) in enumerate(zip(angles, TOGGLE.JOINT_LIMITS_DEG)):
        if lo - STEP_EPS <= v <= hi + STEP_EPS:
            continue
        if i == idx:
            if not (lo - STEP_EPS <= target <= hi + STEP_EPS):
                raise ValueError(
                    f"轴{idx + 1} 当前 {v:.2f}° 在命令限位外，目标 {target:.2f}°"
                    f"仍未拉回 [{lo:.0f}°, {hi:.0f}°]；请往限位内方向点动")
            continue
        boundary = lo if v < lo else hi
        if abs(boundary - v) > max_step + STEP_EPS:
            raise RuntimeError(
                f"轴{i + 1}距命令限位 {abs(boundary - v):.2f}° 超过 {max_step:.0f}°，"
                "无法自动恢复，请失能后人工调整或校准零点")
        targets[i] = boundary
        recovered.append(f"轴{i + 1} {v:.2f}°→{boundary:.0f}°")
    targets[idx] = target
    if recovered:
        LAST_NOTE = "同时把越限保持轴拉回命令限位：" + "，".join(recovered)
    return piper, targets


def _joint_frame(piper, targets):
    joints = [round(x * TOGGLE.DEG_UNIT) for x in targets]
    piper.JointCtrl(*joints)


def _send_joint_targets(piper, targets, spd, burst_s, set_mode=True):
    joints = [round(x * TOGGLE.DEG_UNIT) for x in targets]
    if set_mode:
        piper.ModeCtrl(0x01, 0x01, spd, 0x00)   # CAN 控制 + MOVE J + 速度%
        time.sleep(0.02)
    t0 = time.monotonic()
    while time.monotonic() - t0 < burst_s:
        piper.JointCtrl(*joints)
        time.sleep(0.02)


def _validate_jog_params(arm, joint, direction, speed, step):
    _check_arm(arm)
    idx = int(joint) - 1
    if not 0 <= idx < 6:
        raise ValueError("joint 必须是 1~6")
    direction = float(direction)
    if direction not in (-1.0, 1.0):
        raise ValueError("direction 必须是 -1 或 1")
    step = float(step)
    if not (0 < step <= MAX_SINGLE_MOVE_DEG + STEP_EPS):
        raise ValueError(f"连续点动步长必须在 0~{MAX_SINGLE_MOVE_DEG:.0f}°")
    spd = int(speed)
    if not 1 <= spd <= 100:
        raise ValueError("speed 必须在 1~100")
    return idx, direction, step, spd


def act_joint(arm, joint, target_deg, speed, max_step=MAX_SINGLE_MOVE_DEG):
    """单次绝对角度控制：只动目标轴，其余轴保持当前反馈角度并等待到位。"""
    idx = int(joint) - 1
    target = float(target_deg)
    spd = int(speed)
    if not 1 <= spd <= 100:
        raise ValueError("speed 必须在 1~100")
    piper, targets = _prepare_joint_targets(arm, idx, target, max_step)
    _send_joint_targets(piper, targets, spd, 0.5)
    time.sleep(0.25)                          # 避开上一目标遗留的到位标志
    t0 = time.monotonic()
    while time.monotonic() - t0 < TOGGLE.MOVE_TIMEOUT_S:
        now = TOGGLE.joint_feedback_deg(piper)
        try:
            st = piper.GetArmStatus()
            ms = st.arm_status.motion_status if st is not None else None
        except Exception:
            ms = None
        if now is not None and abs(now[idx] - target) <= 0.2 and ms == 0x00:
            return True
        time.sleep(0.05)
    return False   # 未确认到位，前端提示目视检查


def act_jog(arm, joint, direction, speed=CONT_SPEED_DEFAULT, step=CONT_STEP_DEG):
    """兼容旧接口：单拍连续点动，只发一帧短促目标；新前端改用 jog_start。"""
    idx, direction, step, spd = _validate_jog_params(arm, joint, direction, speed, step)
    piper = _check_arm(arm)
    _require_enabled(piper)
    angles = TOGGLE.joint_feedback_deg(piper)
    if angles is None:
        raise RuntimeError("读不到关节反馈，不发送运动指令")
    target = angles[idx] + direction * step
    piper, targets = _prepare_joint_targets(arm, idx, target, MAX_SINGLE_MOVE_DEG, angles)
    _send_joint_targets(piper, targets, spd, CONT_JOG_BURST_S)
    return True


def act_stop(arm="all"):
    """停止连续点动：把当前反馈角度作为目标发一帧，机械臂保持在当前位置。"""
    arms = _target_arms(arm or "all")
    for a in arms:
        piper = _check_arm(a)
        angles = TOGGLE.joint_feedback_deg(piper)
        if angles is None:
            continue
        _send_joint_targets(piper, angles, CONT_SPEED_DEFAULT, CONT_STOP_BURST_S)
    global LAST_NOTE
    LAST_NOTE = "已停止连续点动"
    return True


def _continuous_worker(sess):
    """后端持续点动：约 25Hz 读反馈、发当前角度+0.5° 的目标帧。"""
    global CONT_ERROR
    arm = sess["arm"]
    idx = sess["joint"] - 1
    direction = sess["direction"]
    step = sess["step"]
    spd = sess["speed"]
    event = sess["event"]
    try:
        with LOCK:
            piper = _check_arm(arm)
            _require_enabled(piper)
            angles = TOGGLE.joint_feedback_deg(piper)
            if angles is None:
                raise RuntimeError("读不到关节反馈，不发送运动指令")
            piper.ModeCtrl(0x01, 0x01, spd, 0x00)
            time.sleep(0.02)
        while not event.is_set() and not SHUTDOWN.is_set():
            with LOCK:
                angles = TOGGLE.joint_feedback_deg(piper)
                if angles is None:
                    raise RuntimeError("读不到关节反馈，不发送运动指令")
                target = angles[idx] + direction * step
                _piper, targets = _prepare_joint_targets(
                    arm, idx, target, MAX_SINGLE_MOVE_DEG, angles)
                _joint_frame(piper, targets)
                sess["note"] = LAST_NOTE or ""
            if event.wait(CONT_PERIOD_S):
                break
    except Exception as e:
        CONT_ERROR = f"{type(e).__name__}: {e}"
        event.set()
    finally:
        with CONT_LOCK:
            if CONT_SESSION is sess:
                CONT_SESSION = None


def continuous_info():
    with CONT_LOCK:
        sess = CONT_SESSION
        if sess is None:
            return {"active": False, "error": CONT_ERROR}
        return {
            "active": True, "arm": sess["arm"], "joint": sess["joint"],
            "direction": sess["direction"], "speed": sess["speed"],
            "step": sess["step"], "note": sess.get("note", ""),
            "error": CONT_ERROR,
        }


def stop_continuous(arm=None, send_hold=True):
    """停止后台连续点动；send_hold=True 时额外发当前角度保持帧。"""
    global CONT_SESSION, CONT_ERROR
    with CONT_LOCK:
        sess = CONT_SESSION
        CONT_SESSION = None
    if sess is not None:
        sess["event"].set()
        sess["thread"].join(timeout=CONT_JOIN_TIMEOUT_S)
        if sess["thread"].is_alive():
            CONT_ERROR = "连续点动线程停止超时"
    target_arm = arm or (sess["arm"] if sess else None)
    if target_arm == "all":
        target_arm = sess["arm"] if sess else None
    if send_hold and target_arm in ARMS:
        with LOCK:
            act_stop(target_arm)
    return True


def start_continuous(arm, joint, direction, speed=CONT_SPEED_DEFAULT, step=CONT_STEP_DEG):
    """启动后端连续点动线程；先同步预检目标可行性，再进入后台循环。"""
    global CONT_SESSION, CONT_ERROR
    idx, direction, step, spd = _validate_jog_params(arm, joint, direction, speed, step)
    stop_continuous(send_hold=True)
    pre_note = ""
    with LOCK:
        piper = _check_arm(arm)
        _require_enabled(piper)
        angles = TOGGLE.joint_feedback_deg(piper)
        if angles is None:
            raise RuntimeError("读不到关节反馈，不发送运动指令")
        _prepare_joint_targets(arm, idx, angles[idx] + direction * step,
                               MAX_SINGLE_MOVE_DEG, angles)
        pre_note = LAST_NOTE or ""
    sess = {
        "event": threading.Event(), "thread": None, "note": pre_note,
        "arm": arm, "joint": idx + 1, "direction": direction,
        "speed": spd, "step": step,
    }
    t = threading.Thread(target=_continuous_worker, args=(sess,), daemon=True)
    sess["thread"] = t
    with CONT_LOCK:
        CONT_ERROR = ""
        CONT_SESSION = sess
    t.start()
    return True


def act_gripper(arm, target_mm=None, action=None):
    """夹爪只开放给 arm1（需求：臂1包含夹爪）。"""
    if arm != "arm1":
        raise ValueError("夹爪控制仅对 arm1 开放")
    piper = _check_arm(arm)
    if action == "open":
        target = TOGGLE.GRIPPER_MAX_MM
    elif action == "close":
        target = TOGGLE.GRIPPER_MIN_MM
    elif action == "step":
        cur = TOGGLE.gripper_feedback(piper)
        if cur is None:
            raise RuntimeError("读不到夹爪反馈（0x2A8）")
        target = cur[0] + TOGGLE.GRIPPER_STEP_MM
        if target > TOGGLE.GRIPPER_MAX_MM:
            target = cur[0] - TOGGLE.GRIPPER_STEP_MM
    elif target_mm is not None:
        target = float(target_mm)
    else:
        raise ValueError("需要 target_mm 或 action")
    target = max(TOGGLE.GRIPPER_MIN_MM, min(TOGGLE.GRIPPER_MAX_MM, target))
    return TOGGLE.do_gripper_abs(piper, target, "WEB")


def act_estop():
    """急停：先停后台连续点动，再两臂立即失能，臂1夹爪力矩清零（保持行程）。"""
    stop_continuous(send_hold=False)
    for arm in ARMS:
        piper = _check_arm(arm)
        try:
            if not DEMO and arm == "arm1":
                TOGGLE.gripper_safe_exit(piper, keep=False)
            TOGGLE.do_disable(piper)
        except Exception as e:
            print(f"[ESTOP] {arm}: {e}", file=sys.stderr)
    return True


def read_status():
    out = {"demo": DEMO, "time": time.time(), "arms": {}, "continuous": continuous_info()}
    for arm in ARMS:
        piper = PIPERS.get(arm)
        if piper is None:
            continue
        snap = TOGGLE.snapshot(piper, CHANNELS[arm])
        out["arms"][arm] = {
            "channel": CHANNELS.get(arm),
            "angles": TOGGLE.joint_feedback_deg(piper),
            "enable": snap.get("enable"),
            "gripper": snap.get("gripper"),
            "ctrl_mode": snap.get("ctrl_mode"),
            "arm_status": snap.get("arm_status"),
            "motion_status": snap.get("motion_status"),
            "err_code": snap.get("err_code"),
            "comm_fault": snap.get("comm_fault"),
            "angle_limit": snap.get("angle_limit"),
            "can": snap.get("can"),
        }
    return out


# ---------------------------------------------------------------------------
# 灵巧手 + 13 步固定流程（2026-12-07 新增）
# 复用板端 cli/arm/arm_console.py 的 hand_open 与 dual_arm_flow.py 的 JimHandCmd，
# 流程标题/顺序/参数逐字对齐 dual_arm_flow.Flow.build_plan（已实机调试通过）。
# ---------------------------------------------------------------------------
HAND = None                 # JimHandCmd 实例（懒加载）
HAND_ERR = ""               # 懒加载失败原因，避免每次重试都重新打开 ZLG 盒
HAND_LOCK = threading.RLock()

FLOW_PARAMS = {
    "open": 50.0, "clamp": 0.0, "hold": 0.0,
    "f1": 30.0, "a": 40.0, "b": 40.0, "rot": 40.0,
    "hand_speed": 150.0,       # move_finger 速度参数：0=不限速，150≈中速，抑制超调
    "hand_max_step": 10.0,     # 三指实测：10° 分步跟随最稳，大角度分多次下发
    "home": {"f1": 2.0, "f2": 0.0, "f3": 0.0, "r": 20.0},
}
DEFAULT_FLOW_PARAMS = json.loads(json.dumps(FLOW_PARAMS))
FLOW_FAST = True
FLOW_TARGETS = {}           # 手动微调覆盖：{"arm1": [6轴], "arm2": [6轴]}

FLOW_TITLES = [
    "两臂同时上使能",
    "臂1 回 0 位（先回臂1，不动夹爪）",
    "臂2 回 0 位（臂1 到位后才动臂2，避免碰撞）",
    "夹爪张到 50.0 mm（初始行程，出发时不能闭合）",
    "灵巧手清错 + 回初始位（占位的确定起点，避免增量叠加顶指）",
    "臂2 去工作坐标（等到位）",
    "灵巧手占位序列（指1→30° 指2·3→40° 旋转→40° 指1→30° 指2·3→40° "
    "保持 1.0s 指1回 30°/指2·3回 40°）",
    "臂1 去工作坐标（等到位）",
    "夹爪夹紧到 0.0 mm",
    "夹爪夹紧后保持 1.0s",
    "灵巧手回零 + 夹爪复位到 50.0 mm（同时）",
    "臂1 回 0 位（先回臂1）",
    "臂2 回 0 位",
]


def flow_workspace():
    """工作坐标：优先 workspace.json（真源），退化到 flow.json / 内置默认。"""
    default = {"arm1": [-90.0, 0.0, -25.0, 30.0, 2.5, -0.5],
               "arm2": [0.0, 0.0, -45.0, 60.0, 10.0, -90.0]}
    for name in ("workspace.json", "flow.json"):
        p = ROOT / "cli" / "arm" / name
        if not p.is_file():
            continue
        try:
            d = json.loads(p.read_text(encoding="utf-8"))
            out = {}
            for arm in ARMS:
                rec = d.get(arm) or {}
                vals = rec.get("angles", rec.get("work"))
                if vals and len(vals) == 6:
                    out[arm] = [float(v) for v in vals]
            if len(out) == 2:
                return {**out, **FLOW_TARGETS}
        except Exception:  # noqa: BLE001
            pass
    return {**default, **FLOW_TARGETS}


def _hand_cmd():
    """懒加载灵巧手；失败时记录原因，让流程可用「跳过本步」继续。"""
    global HAND, HAND_ERR
    with HAND_LOCK:
        if HAND is not None:
            return HAND
        if HAND_ERR:
            raise RuntimeError(HAND_ERR)
        try:
            armdir = ROOT / "cli" / "arm"
            if str(armdir) not in sys.path:
                sys.path.insert(0, str(armdir))
            import arm_console as AC
            import dual_arm_flow as DAF
            # 10° 分步 + 中速已抑制超调；确认窗口压到 0.45s，避免每块空等
            DAF.JIM_SETTLE = 0.45
            DAF.JIM_CMD_GAP = 0.12
            _, hand = AC.hand_open()
            hand.enabled = False
            jc = DAF.JimHandCmd(hand, log=lambda *a, **k: None, err_cache={})
            _orig_send = jc._send
            def _speed_send(fid, deg, mode=DAF.JIM_MODE_JOINT_POS, arg2=0):
                # 0=不限速会超调；统一换成可调中速
                return _orig_send(fid, deg, mode, int(FLOW_PARAMS["hand_speed"]))
            jc._send = _speed_send
            jc.enable()
            HAND = jc
            return jc
        except Exception as exc:  # noqa: BLE001
            HAND_ERR = "灵巧手未就绪：%s: %s" % (type(exc).__name__, exc)
            raise RuntimeError(HAND_ERR)


def hand_status():
    jc = _hand_cmd()
    out = {"joints": [], "err": 0, "cur": 0}
    for fid in (1, 2, 3, 4):
        s = jc.snap(fid)
        out["joints"].append(float(jc.deg(fid) or 0.0))
        out["err"] |= int(s.get("err") or 0)
        out["cur"] = max(out["cur"], int(s.get("cur") or 0))
    return out


def _flow_arm_to(arm, targets, speed=35):
    """六轴一次直发 + 等到位。快速模式：更高速度、1.0° 容差、4s 上限、30ms 轮询。"""
    piper = _check_arm(arm)
    _require_enabled(piper)
    for i, (v, (lo, hi)) in enumerate(zip(targets, TOGGLE.JOINT_LIMITS_DEG)):
        if not (lo - STEP_EPS <= v <= hi + STEP_EPS):
            raise RuntimeError("%s 轴%d 目标 %.1f° 超出 SDK 命令限位 [%.0f, %.0f]"
                               % (arm, i + 1, v, lo, hi))
    _send_joint_targets(piper, list(targets), speed, 0.5)
    t0 = time.monotonic()
    while time.monotonic() - t0 < (4.0 if FLOW_FAST else 8.0):
        now = TOGGLE.joint_feedback_deg(piper)
        if now and all(abs(now[i] - targets[i]) <= (1.0 if FLOW_FAST else 0.5) for i in range(6)):
            return True
        time.sleep(0.03 if FLOW_FAST else 0.08)
    return False


def _hand_move(jc, fid, deg):
    """固定手速 + 10° 分步（三指实测最稳）；失败后隔 0.3s 补一次。"""
    target = float(deg)
    cur = jc.deg(fid)
    step = max(3.0, min(20.0, float(FLOW_PARAMS["hand_max_step"])))
    if cur is None or abs(target - cur) <= step:
        points = [target]
    else:
        n = int(abs(target - cur) / step) + 1
        points = [cur + (target - cur) * i / n for i in range(1, n + 1)]
    ok = True
    for pt in points:
        ok = bool(jc.move_to(fid, pt)) and ok
        time.sleep(0.05)
    if not ok:
        time.sleep(0.3)
        ok = bool(jc.move_to(fid, target))
    return ok


def _flow_hand_home():
    jc = _hand_cmd()
    jc.clear_error(quiet=True)
    time.sleep(0.3)
    jc.home()          # 官方 reset_joints 后 2.5s 等待不能省
    time.sleep(0.3)
    ok = True
    for fid, key in ((1, "f1"), (2, "f2"), (3, "f3"), (4, "r")):
        ok = _hand_move(jc, fid, FLOW_PARAMS["home"][key]) and ok
        time.sleep(0.1)
    return ok


def _flow_hand_place():
    jc = _hand_cmd()
    p = FLOW_PARAMS
    stages = [
        {1: p["f1"]}, {2: p["a"], 3: p["a"]}, {4: p["rot"]},
        {1: p["f1"]}, {2: p["b"], 3: p["b"]}, None,
        {1: p["f1"], 2: p["a"], 3: p["a"]},
    ]
    ok = True
    for targets in stages:
        if targets is None:
            time.sleep(p["hold"])
            continue
        time.sleep(0.1)
        for fid, deg in targets.items():
            ok = _hand_move(jc, fid, deg) and ok
    return ok


def _flow_gripper(target):
    """夹爪：底层等待超时也以实测行程复核，避免已到位却误判失败。"""
    if act_gripper("arm1", target_mm=target):
        return True
    try:
        fb = TOGGLE.gripper_feedback(_check_arm("arm1"))
        return fb is not None and abs(fb[0] - target) <= 1.5
    except Exception:
        return False


def flow_step(idx):
    """执行第 idx 步，返回 (ok, detail)。所有动作在 LOCK 内串行。"""
    p = FLOW_PARAMS
    w = flow_workspace()
    with LOCK:
        if idx == 1:
            return bool(act_enable("all")), ""
        if idx == 2:
            return _flow_arm_to("arm1", [0.0] * 6), ""
        if idx == 3:
            return _flow_arm_to("arm2", [0.0] * 6), ""
        if idx == 4:
            return _flow_gripper(p["open"]), ""
        if idx == 5:
            return _flow_hand_home(), ""
        if idx == 6:
            return _flow_arm_to("arm2", w["arm2"]), ""
        if idx == 7:
            return _flow_hand_place(), ""
        if idx == 8:
            return _flow_arm_to("arm1", w["arm1"]), ""
        if idx == 9:
            return _flow_gripper(p["clamp"]), ""
        if idx == 10:
            time.sleep(p["hold"])
            return True, ""
        if idx == 11:
            ok_g = _flow_gripper(p["open"])
            try:
                ok_h = _flow_hand_home()
            except Exception as exc:  # noqa: BLE001
                return False, "灵巧手回零失败：%s" % exc
            return ok_g and ok_h, ""
        if idx == 12:
            return _flow_arm_to("arm1", [0.0] * 6), ""
        if idx == 13:
            return _flow_arm_to("arm2", [0.0] * 6), ""
    return False, "未知步骤 %s" % idx


class FlowState:
    def __init__(self):
        self.mode = "idle"          # idle / running / fault / done
        self.idx = 0
        self.total = len(FLOW_TITLES)
        self.fail_detail = ""
        self.lines = []             # (idx, title, ok/str, cost, detail)
        self.halt = threading.Event()
        self.thread = None
        self.t0 = 0.0
        self.elapsed = 0.0      # 只累计动作耗时，不含单步暂停的人工等待
        self.active = 0.0
        self.step_mode = True           # 默认单步调试：每步执行前暂停，确认后放行
        self._pause = threading.Event()
        self._pause.set()

    def set_step_mode(self, on):
        self.step_mode = bool(on)
        if not self.step_mode:
            self._pause.set()

    def next_step(self):
        self._pause.set()

    def snapshot(self):
        return {
            "ok": True, "mode": self.mode, "idx": self.idx, "total": self.total,
            "step_mode": self.step_mode,
            "fail_detail": self.fail_detail, "elapsed": round(self.elapsed, 1),
            "lines": [{"i": i, "title": t, "result": r,
                       "cost": round(c, 1), "detail": d}
                      for i, t, r, c, d in self.lines[-20:]],
        }

    def _run(self, start_idx):
        self.mode = "running"
        self.t0 = time.monotonic()
        i = start_idx
        while i <= self.total:
            if self.halt.is_set():
                self.mode = "idle"
                self.elapsed = self.active
                return
            if self.step_mode:
                self.mode = "paused"
                self._pause.clear()
                self._pause.wait()
                if self.halt.is_set():
                    self.mode = "idle"
                    self.elapsed = self.active
                    return
                self.mode = "running"
            t0 = time.monotonic()
            try:
                ok, detail = flow_step(i)
            except Exception as exc:  # noqa: BLE001
                ok, detail = False, "%s: %s" % (type(exc).__name__, exc)
            cost = time.monotonic() - t0
            self.active += cost
            result = "ok" if ok else "FAIL"
            self.lines.append((i, FLOW_TITLES[i - 1], result, cost, detail))
            self.idx = i
            self.elapsed = self.active
            if not ok:
                self.mode = "fault"
                self.fail_detail = detail or FLOW_TITLES[i - 1] + " 未完成"
                return
            i += 1
        self.mode = "done"
        with HAND_LOCK:
            if HAND is not None:
                try:
                    HAND.clear_error(quiet=True)   # 收尾清掉 0x08 缓存位
                except Exception:
                    pass
        self.elapsed = self.active

    def start(self, start_idx, keep_log=False):
        if self.thread and self.thread.is_alive():
            raise RuntimeError("流程正在运行")
        if not keep_log:
            self.lines = []
        self.fail_detail = ""
        self.halt.clear()
        self.active = 0.0
        self.elapsed = 0.0
        self._pause.set()
        self.idx = start_idx - 1
        self.thread = threading.Thread(target=self._run, args=(start_idx,), daemon=True)
        self.thread.start()


FS = FlowState()


# ---------------------------------------------------------------------------
# HTTP
# ---------------------------------------------------------------------------
class Handler(BaseHTTPRequestHandler):
    server_version = "DualArmWeb/1.0"
    TOKEN = ""

    def log_message(self, fmt, *args):
        print(f"[HTTP] {self.client_address[0]} {fmt % args}")

    def _send(self, code, body, content_type="application/json; charset=utf-8"):
        raw = body.encode("utf-8") if isinstance(body, str) else json.dumps(body, ensure_ascii=False).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(raw)))
        self.send_header("Access-Control-Allow-Origin", "*")
        self.send_header("Access-Control-Allow-Headers", "Content-Type, X-Auth-Token")
        self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
        self.end_headers()
        self.wfile.write(raw)

    def _json_body(self):
        n = int(self.headers.get("Content-Length", "0") or 0)
        if not n:
            return {}
        return json.loads(self.rfile.read(n).decode("utf-8"))

    def _authorized(self):
        if not self.TOKEN:
            return True
        return self.headers.get("X-Auth-Token", "") == self.TOKEN

    def do_OPTIONS(self):
        self._send(200, "")

    def do_GET(self):
        path = urlparse(self.path).path
        if path in ("/", "/index.html"):
            html = (ROOT / "web" / "index.html").read_text(encoding="utf-8")
            return self._send(200, html, "text/html; charset=utf-8")
        if path in ("/console.html", "/console"):
            html = (ROOT / "web" / "console.html").read_text(encoding="utf-8")
            return self._send(200, html, "text/html; charset=utf-8")
        if not self._authorized():
            return self._send(401, {"ok": False, "error": "token 无效"})
        if path == "/api/health":
            return self._send(200, {"ok": True, "demo": DEMO, "arms": list(PIPERS)})
        if path == "/api/limits":
            return self._send(200, {
                "ok": True,
                "joint_limits": [list(x) for x in TOGGLE.JOINT_LIMITS_DEG],
                "max_step_deg": MAX_SINGLE_MOVE_DEG,
                "debug_max_step_deg": DEBUG_MAX_SINGLE_MOVE_DEG,
                "debug_max_step_default": DEBUG_MAX_SINGLE_MOVE_DEG,
                "debug_max_step_ceiling": DEBUG_MAX_STEP_CEILING,
                "continuous_step_deg": CONT_STEP_DEG,
                "continuous_period_ms": round(CONT_PERIOD_S * 1000),
                "continuous_speed_default": CONT_SPEED_DEFAULT,
                "continuous_mode": "backend_loop",
                "safe_mode": True,
                "mode": "relative_step",
                "gripper": {"min": TOGGLE.GRIPPER_MIN_MM, "max": TOGGLE.GRIPPER_MAX_MM},
                "arms": list(ARMS),
            })
        if path == "/api/status":
            try:
                return self._send(200, {"ok": True, **read_status()})
            except Exception as e:
                return self._send(500, {"ok": False, "error": str(e)})
        if path == "/api/flow/status":
            return self._send(200, {"ok": True, **FS.snapshot()})
        if path == "/api/flow/plan":
            return self._send(200, {"ok": True, "titles": FLOW_TITLES,
                                    "params": FLOW_PARAMS,
                                    "workspace": flow_workspace(),
                                    "targets": FLOW_TARGETS,
                                    "step_mode": FS.step_mode})
        if path == "/api/hand/status":
            try:
                return self._send(200, {"ok": True, **hand_status()})
            except Exception as e:
                return self._send(200, {"ok": False, "error": str(e)})
        return self._send(404, {"ok": False, "error": "not found"})

    def do_POST(self):
        path = urlparse(self.path).path
        if not self._authorized():
            return self._send(401, {"ok": False, "error": "token 无效"})
        try:
            body = self._json_body()
        except Exception as e:
            return self._send(400, {"ok": False, "error": f"JSON 解析失败: {e}"})

        action = path.replace("/api/", "", 1)
        global LAST_NOTE
        LAST_NOTE = ""
        if action not in ("jog_start", "jog_stop", "stop") and \
                not action.startswith(("flow/", "hand/")):
            stop_continuous(send_hold=False)
        if action.startswith("flow/"):
            return self._flow_action(action[5:], body)
        if action.startswith("hand/"):
            return self._hand_action(action[5:], body)
        try:
            if action == "estop":
                # 急停必须抢占：不排在其他运动指令的锁后面，直接发失能帧
                result = act_estop()
            elif action == "enable":
                with LOCK: result = act_enable(body.get("arm"))
            elif action == "disable":
                with LOCK: result = act_disable(body.get("arm"))
            elif action == "zero":
                with LOCK: result = act_zero(body.get("arm"))
            elif action == "joint":
                with LOCK:
                    if body.get("debug"):
                        raw_cap = body.get("max_step", DEBUG_MAX_SINGLE_MOVE_DEG)
                        try:
                            max_step = float(raw_cap)
                        except (TypeError, ValueError):
                            raise ValueError("调试单次上限必须是数字")
                        if not (0 < max_step <= DEBUG_MAX_STEP_CEILING + STEP_EPS):
                            raise ValueError(
                                f"调试单次上限必须在 0~{DEBUG_MAX_STEP_CEILING:.0f}°")
                    else:
                        max_step = MAX_SINGLE_MOVE_DEG
                    result = act_joint(body.get("arm"), body.get("joint"),
                                       body.get("target"), body.get("speed", 30),
                                       max_step)
            elif action == "jog_start":
                result = start_continuous(
                    body.get("arm"), body.get("joint"), body.get("direction"),
                    body.get("speed", CONT_SPEED_DEFAULT),
                    body.get("step", CONT_STEP_DEG))
            elif action == "jog":
                with LOCK:
                    result = act_jog(body.get("arm"), body.get("joint"),
                                     body.get("direction"), body.get("speed", CONT_SPEED_DEFAULT),
                                     body.get("step", CONT_STEP_DEG))
            elif action in ("jog_stop", "stop"):
                result = stop_continuous(body.get("arm"), send_hold=True)
            elif action == "gripper":
                with LOCK:
                    result = act_gripper(body.get("arm"),
                                         body.get("target_mm"), body.get("action"))
            else:
                return self._send(404, {"ok": False, "error": "not found"})
            note = "到位未确认，请目视检查" if result is False else LAST_NOTE
            return self._send(200, {"ok": bool(result), "action": action, "note": note})
        except Exception as e:
            return self._send(400, {"ok": False, "error": f"{type(e).__name__}: {e}"})

    # ---- 灵巧手 ----
    def _hand_action(self, name, body):
        try:
            with HAND_LOCK:
                if name == "status":
                    result = hand_status()
                elif name == "jog":
                    fid = int(body.get("fid"))
                    if fid not in (1, 2, 3, 4):
                        raise ValueError("fid 必须是 1~4")
                    _hand_cmd().jog(fid, float(body.get("delta")))
                    result = hand_status()
                elif name == "move":
                    jc = _hand_cmd()
                    fid = int(body.get("fid"))
                    if fid not in (1, 2, 3, 4):
                        raise ValueError("fid 必须是 1~4")
                    if not _hand_move(jc, fid, float(body.get("deg"))):
                        raise RuntimeError("手指未到位")
                    result = hand_status()
                elif name == "home":
                    jc = _hand_cmd()
                    jc.clear_error(quiet=True)
                    jc.home()
                    result = hand_status()
                elif name == "clear":
                    _hand_cmd().clear_error(quiet=True)
                    result = hand_status()
                elif name == "reset":
                    # ZLG 盒曾被占用/未插好时，清掉缓存的失败原因重新加载
                    global HAND, HAND_ERR
                    HAND = None
                    HAND_ERR = ""
                    result = hand_status()
                elif name == "enable":
                    _hand_cmd().enable()
                    result = hand_status()
                elif name == "disable":
                    _hand_cmd().disable()
                    result = hand_status()
                else:
                    return self._send(404, {"ok": False, "error": "not found"})
            return self._send(200, {"ok": True, "action": "hand/" + name, **result})
        except Exception as e:
            return self._send(400, {"ok": False, "error": f"{type(e).__name__}: {e}"})

    # ---- 13 步固定流程 ----
    def _flow_action(self, name, body):
        try:
            if name == "start":
                # 二次确认：前端必须显式带 confirm=1，避免误触发一长串动作
                if body.get("confirm") != 1:
                    raise RuntimeError("缺少二次确认（confirm=1）")
                if FS.thread and FS.thread.is_alive():
                    raise RuntimeError("流程正在运行")
                if "step_mode" in body:
                    FS.set_step_mode(bool(body["step_mode"]))
                FS.start(int(body.get("idx", 1)))
                return self._send(200, {"ok": True, **FS.snapshot()})
            if name == "target":
                arm = body.get("arm")
                if arm not in ARMS:
                    raise RuntimeError("arm 必须是 arm1/arm2")
                angles = body.get("angles")
                if angles is not None:
                    if len(angles) != 6:
                        raise RuntimeError("angles 必须是 6 个数")
                    vals = [float(v) for v in angles]
                else:
                    vals = list(flow_workspace()[arm])
                    j = int(body.get("joint")) - 1
                    if not 0 <= j < 6:
                        raise RuntimeError("joint 必须是 1~6")
                    vals[j] = float(body["value"])
                FLOW_TARGETS[arm] = vals
                return self._send(200, {"ok": True, "workspace": flow_workspace(),
                                        "targets": FLOW_TARGETS})
            if name == "reset_target":
                FLOW_TARGETS.clear()
                return self._send(200, {"ok": True, "workspace": flow_workspace(),
                                        "targets": FLOW_TARGETS})
            if name == "param":
                params = body.get("params") or {}
                for key, val in params.items():
                    if key == "home" and isinstance(val, dict):
                        for hk, hv in val.items():
                            if hk in FLOW_PARAMS["home"]:
                                FLOW_PARAMS["home"][hk] = float(hv)
                    elif key in FLOW_PARAMS and isinstance(FLOW_PARAMS[key], (int, float)):
                        FLOW_PARAMS[key] = float(val)
                return self._send(200, {"ok": True, "params": FLOW_PARAMS})
            if name == "reset_param":
                for key, val in DEFAULT_FLOW_PARAMS.items():
                    FLOW_PARAMS[key] = dict(val) if isinstance(val, dict) else val
                return self._send(200, {"ok": True, "params": FLOW_PARAMS})
            if name == "mode":
                FS.set_step_mode(bool(body.get("on")))
                return self._send(200, {"ok": True, **FS.snapshot()})
            if name == "next":
                FS.next_step()
                return self._send(200, {"ok": True, **FS.snapshot()})
            if name == "retry":
                if FS.mode != "fault":
                    raise RuntimeError("当前不在故障模式")
                with HAND_LOCK:
                    if HAND is not None:
                        HAND.clear_error(quiet=True)
                FS.start(FS.idx, keep_log=True)
                return self._send(200, {"ok": True, **FS.snapshot()})
            if name == "skip":
                if FS.mode != "fault":
                    raise RuntimeError("当前不在故障模式")
                nxt = FS.idx + 1
                if nxt > FS.total:
                    FS.mode = "done"
                else:
                    FS.start(nxt, keep_log=True)
                return self._send(200, {"ok": True, **FS.snapshot()})
            if name == "stop":
                FS.next_step()      # 若停在单步暂停处，先放行线程再急停
                FS.halt.set()
                act_estop()
                return self._send(200, {"ok": True, **FS.snapshot()})
            return self._send(404, {"ok": False, "error": "not found"})
        except Exception as e:
            return self._send(400, {"ok": False, "error": f"{type(e).__name__}: {e}"})


def main():
    ap = argparse.ArgumentParser(description="双臂 PiPER-X Web 控制桥接服务")
    ap.add_argument("--host", default="127.0.0.1", help="监听地址（局域网访问用 0.0.0.0，务必配 --token）")
    ap.add_argument("--port", type=int, default=8080)
    ap.add_argument("--interface", default="socketcan", help="python-can 接口名")
    ap.add_argument("--arm1-channel", default="can_arm1", help="臂1 的 CAN 通道名")
    ap.add_argument("--arm2-channel", default="can_arm2", help="臂2 的 CAN 通道名")
    ap.add_argument("--bitrate", type=int, default=1_000_000)
    ap.add_argument("--sdk-dir", default="", help="piper_sdk 源码根目录（留空自动查找）")
    ap.add_argument("--token", default="", help="可选：X-Auth-Token 校验令牌")
    ap.add_argument("--demo", action="store_true", help="无硬件模拟模式（验证前端/API）")
    ap.add_argument("--cont-period-ms", type=int, default=40,
                    help="连续点动后端发送周期（毫秒，默认40；越小越顺但CAN负载越高）")
    ap.add_argument("--debug-max-step-ceiling", type=float, default=30.0,
                    help="调试区单次上限可调硬上限（度，默认30）")
    args = ap.parse_args()

    global CONT_PERIOD_S, DEBUG_MAX_STEP_CEILING
    CONT_PERIOD_S = max(10, args.cont_period_ms) / 1000.0
    DEBUG_MAX_STEP_CEILING = max(DEBUG_MAX_SINGLE_MOVE_DEG,
                                 float(args.debug_max_step_ceiling))

    init_arms(args)
    Handler.TOKEN = args.token
    signal.signal(signal.SIGINT, safe_shutdown)
    signal.signal(signal.SIGTERM, safe_shutdown)

    srv = ThreadingHTTPServer((args.host, args.port), Handler)
    print(f"[WEB] 控制面板: http://{args.host}:{args.port}/")
    print("[WEB] API: /api/status /api/limits /api/enable /api/disable /api/zero "
          "/api/joint /api/jog_start /api/jog_stop /api/jog /api/stop "
          "/api/gripper /api/estop")
    print("[WEB] 灵巧手: /api/hand/status|jog|home|clear|enable|disable  "
          "流程: /api/flow/status|plan|start|retry|skip|stop (13 步)")
    print(f"[WEB] 连续点动: 后端 {round(CONT_PERIOD_S * 1000)}ms/步 {CONT_STEP_DEG}°；"
          f"调试单步硬上限 {DEBUG_MAX_STEP_CEILING:.0f}°")
    if args.token:
        print("[WEB] 已启用 X-Auth-Token 校验")
    try:
        srv.serve_forever()
    finally:
        safe_shutdown()
        srv.server_close()


if __name__ == "__main__":
    main()
