#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""PiPER-X 机械臂组合控制台（键盘监听，可选单臂/两臂）。

组合了三个能力，一次会话内自由切换（不是写死的流程）：
  - 上/下使能（e/d）
  - 回零（z，SDK 原版 do_go_zero：六轴目标全 0 + 夹爪回 0，速度 30%）
  - 去工作位置（g，workspace.json 六轴一次直发，不动夹爪）
  - 单轴点动微调（1~6 = +step；N+ / N- = ±step；N+X / N-X = 指定步长）
  - 单轴绝对到位（tN X：轴N 直发到 X°，其余 5 轴保持当前反馈角度）
  - 夹爪开/合/行程（o 张开 / c 闭合 / f X 行程到 X mm / fz 设当前位置为0点）

使能策略（与 goto_workspace.py 的关键差异）：
  - 运动全程保持使能；q 退出只释放 CAN，**绝不自动失能**
    （失能即失去力矩保持，伸展姿态会下坠——这是 2026-12-06 实测结论）。
  - Ctrl+C = 急停强退：立即对全部已连接臂下失能并退出。
  - x = 失能并退出（全部已连接臂）；d = 只下使能当前选定臂。

臂选择（连接与指令路由分离）：
  - 启动时两条臂的 CAN 连接**始终都建立**，sa 切换的只是"指令发给哪条臂"，
    切换不切断任何连接。
  - 启动时 --arm arm1 / arm2 / both 决定初始选定（both=两条都发）；不带 --arm
    则交互输入 1 / 2 / b。
  - 会话内 sa 命令随时切换选定（1=arm1 / 2=arm2 / b=两臂）。
  - 选定两臂时，g / 点动 / tN 对两臂同时运动（先分别发送，再分别等到位）。
  - Ctrl+C 急停对两条臂都生效（连接都在）。

命令（回车提交，大小写均可）：
  e  上使能              d  下失能              s  状态（使能/角度/限位/夹爪）
  z  回零（SDK 原版）     g  去工作位置（一次直发）
  1~6  该轴 +step 点动    N+ / N-  该轴 ±step    N+X / N-X  该轴 ±X 度
  tN X  轴N 直发到绝对 X°（其余轴保持）
  o  夹爪张开    c  夹爪闭合    f X  夹爪行程到 X mm（f X E 指定力矩）    fz  夹爪当前位置设为 0 点
  sa 选择/切换臂（1=arm1 / 2=arm2 / b=两臂）
  hn 灵巧手单动作（三指各 +10°、旋转关节 +5°，仅臂2）
  hz 灵巧手回零（分段回零位，仅臂2）
  hs 灵巧手状态（角度/电流/温度/故障，仅臂2）
  step X  设置默认步长（默认 5°，范围 0.5~30）
  w  把当前工作位置目标写入 workspace.json    l  重新加载 workspace.json
  h  帮助
  q  退出（保持使能，只释放 CAN）    x  失能并退出    Ctrl+C  急停（全部失能并强退）

命令行直发（脚本/复现用）：
  python3 cli/arm/arm_console.py --arm arm1 --go --enable --yes
  python3 cli/arm/arm_console.py --arm both --zero --enable
  python3 cli/arm/arm_console.py --arm arm1 --status
  python3 cli/arm/arm_console.py --arm arm2 --go --dry-run

板端（RDK X5）交互示例：
  cd /root/piper_test && rdk_x5/.venv/bin/python3 cli/arm/arm_console.py        # 交互选臂
  cd /root/piper_test && rdk_x5/.venv/bin/python3 cli/arm/arm_console.py --arm arm1

前置条件：完全退出松灵上位机；24V 供电；处于 CAN 模式/从臂模式；
          周围空旷、支架稳固，手不要放在关节运动范围内。
          两臂一起动时确保两条臂的运动空间互不干涉。
"""
import argparse
import importlib.util
import json
import os
import sys
import time
from pathlib import Path
from types import SimpleNamespace

HERE = Path(__file__).resolve().parent
WORKSPACE_FILE = HERE / "workspace.json"
ARMS = ("arm1", "arm2")
CHANNEL_DEFAULT = {"arm1": "can_arm1", "arm2": "can_arm2"}
SPEED_DEFAULT = 20          # 运动速度百分比（回零固定 30%，不受此参数影响）
STEP_DEFAULT = 5.0          # 点动默认步长（度）
TOL_DEFAULT = 0.2           # 到位角度容差（度）
MOVE_TIMEOUT_S = 60.0       # 到位等待上限秒
BURST_S = 0.5               # JointCtrl 连发时长秒


def toggle_search_list():
    """向上 5 层目录找 test_enable_toggle.py（板端 ~/piper_test 布局也覆盖）。"""
    cands = [HERE / "test_enable_toggle.py",
             HERE.parent / "test_enable_toggle.py",
             HERE.parent.parent / "test_enable_toggle.py",
             HERE / "rdk_x5" / "test_enable_toggle.py",
             HERE.parent / "rdk_x5" / "test_enable_toggle.py",
             HERE.parent.parent / "rdk_x5" / "test_enable_toggle.py"]
    base = HERE
    for _ in range(5):
        cands.append(base / "test_enable_toggle.py")
        cands.append(base / "rdk_x5" / "test_enable_toggle.py")
        cands.append(base / "cli" / "arm" / "test_enable_toggle.py")
        if base.parent == base:
            break
        base = base.parent
    out, seen = [], set()
    for p in cands:
        try:
            key = p.resolve()
        except Exception:
            key = p
        if key in seen:
            continue
        seen.add(key)
        out.append(p)
    return out


def load_toggle(explicit=""):
    explicit = explicit or os.environ.get("AC_TOGGLE", "")
    if explicit:
        p = Path(explicit).expanduser().resolve()
        if not p.is_file():
            raise RuntimeError(f"--toggle-path 指定的文件不存在：{p}")
        path = p
    else:
        found = [p for p in toggle_search_list() if p.is_file()]
        if not found:
            raise RuntimeError("找不到 test_enable_toggle.py，请用 --toggle-path 指定。查找过：\n  "
                               + "\n  ".join(str(p) for p in toggle_search_list()))
        path = found[0]
    print(f"[CFG] 复用业务模块: {path}")
    spec = importlib.util.spec_from_file_location("arm_toggle", str(path))
    mod = importlib.util.module_from_spec(spec)
    sys.modules["arm_toggle"] = mod
    spec.loader.exec_module(mod)
    return mod


# ---------------------------------------------------------------------------
# workspace.json 读写
# ---------------------------------------------------------------------------
def load_workspace(path=WORKSPACE_FILE):
    data = {}
    if path.is_file():
        try:
            raw = json.loads(path.read_text(encoding="utf-8"))
        except Exception as e:
            print(f"[WARN] 读取 {path} 失败（{e}），改用内置默认值")
            raw = {}
        for arm in ARMS:
            v = raw.get(arm)
            if isinstance(v, dict):
                v = v.get("angles")
            if isinstance(v, list) and len(v) == 6:
                try:
                    data[arm] = [float(x) for x in v]
                except (TypeError, ValueError):
                    print(f"[WARN] {path} 中 {arm} 角度不是数字，忽略")
    data.setdefault("arm1", [-90.0, 0.0, -26.0, 33.0, 2.5, -0.5])
    data.setdefault("arm2", [-7.0, 0.0, -45.0, 59.0, 9.0, -102.0])
    return data


def save_workspace(data, path=WORKSPACE_FILE):
    payload = {arm: {"angles": [round(float(x), 3) for x in data[arm]]}
               for arm in ARMS if arm in data}
    path.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n",
                    encoding="utf-8")
    print(f"[OK] 已写入 {path}")


# ---------------------------------------------------------------------------
# CAN 接口预检
# ---------------------------------------------------------------------------
def check_can_link(channel):
    if not sys.platform.startswith("linux"):
        return True, ""
    base = Path("/sys/class/net") / channel
    if not base.exists():
        return False, (f"找不到 CAN 接口 {channel}（ls /sys/class/net）。"
                       f"检查 USB-CAN 连接与 99-piper-can.rules，再执行 ./rdk_x5/deploy.sh can")
    try:
        flags = int((base / "flags").read_text().strip(), 16)
    except Exception:
        flags = 0
    try:
        state = (base / "operstate").read_text().strip()
    except Exception:
        state = "unknown"
    if not flags & 0x1:
        return False, (f"{channel} 没有启动（state={state}），发送会全部失败。\n"
                       f"  先执行：cd /root/piper_test && ./rdk_x5/deploy.sh can")
    if state != "up":
        return True, (f"{channel} 已 up 但 state={state}：可能对端没接/机械臂未上电")
    return True, ""


# ---------------------------------------------------------------------------
# 单臂控制台
# ---------------------------------------------------------------------------
class Console:
    def __init__(self, piper, T, *, arm, channel, speed, step, tol,
                 targets, grip_effort=1000, dry_run=False, log=print):
        self.piper = piper
        self.T = T
        self.arm = arm
        self.channel = channel
        self.speed = int(speed)
        self.step = float(step)
        self.tol = float(tol)
        self.targets = list(targets)      # 工作位置目标（g / w / l 用）
        self.grip_effort = int(grip_effort)   # 夹爪力矩（0.001N·m）
        self.dry_run = dry_run
        self.log = log
        self.limits = T.JOINT_LIMITS_DEG
        self._pending = None              # (check_idx, targets) 已发送待确认

    # ---- 状态 ----
    def enabled(self):
        lst = self.T.joint_enable_list(self.piper)
        return bool(lst) and all(lst)

    def feedback(self):
        return self.T.joint_feedback_deg(self.piper)

    def motion_status(self):
        try:
            st = self.piper.GetArmStatus()
            return st.arm_status.motion_status if st is not None else None
        except Exception:
            return None

    def print_status(self):
        lst = self.T.joint_enable_list(self.piper)
        en = "未知" if not lst else ("全部使能" if all(lst) else
                                    ("全部失能" if not any(lst) else "部分使能"))
        angles = self.feedback()
        print(f"  [{self.arm}] channel={self.channel}  使能: {en}  "
              f"速度 {self.speed}%  步长 {self.step:.1f}°  容差 {self.tol:.1f}°"
              f"{'  DRY-RUN' if self.dry_run else ''}")
        if angles is None:
            print("  [WARN] 读不到关节反馈")
            return
        for i in range(6):
            lo, hi = self.limits[i]
            d = self.targets[i] - angles[i]
            print(f"  轴{i + 1}: 当前 {angles[i]:8.2f}°  工作位目标 {self.targets[i]:8.2f}°"
                  f"  差 {d:+8.2f}°  限位[{lo:.0f},{hi:.0f}]")
        g = self.grip_feedback()
        if g is None:
            print("  夹爪: （无反馈 / 不支持 GetArmGripperMsgs）")
        else:
            val_mm, effort, code = g
            en = "使能" if code & 0x40 else "失能"
            flags = []
            if code & 0x01:
                flags.append("电压低")
            if code & 0x02:
                flags.append("电机过温")
            if code & 0x04:
                flags.append("过流")
            if code & 0x10:
                flags.append("传感器异常")
            if code & 0x20:
                flags.append("驱动器错误")
            warn = ("  [WARN] " + ",".join(flags)) if flags else ""
            print(f"  夹爪: 行程 {val_mm:6.1f} mm  力矩 {effort / 1000:.2f} N·m  "
                  f"{en}  状态码 0x{code:02X}  力矩上限 {self.grip_effort / 1000:.2f} N·m{warn}")

    # ---- 夹爪 ----
    def grip_feedback(self):
        """返回 (行程mm, 力矩0.001N·m, 状态码) 或 None（自适应新旧字段名）。"""
        try:
            g = self.piper.GetArmGripperMsgs()
        except Exception:
            return None
        try:
            # g 可能是 (time_stamp, Hz, state) 元组或带 .gripper_state 属性的对象
            state = getattr(g, "gripper_state", None)
            if state is None and isinstance(g, (tuple, list)) and len(g) >= 3:
                state = g[2]
            if state is None:
                return None
            val = getattr(state, "grippers_angle", None)
            if val is None:
                val = getattr(state, "grippers_val", 0)
            code = getattr(state, "status_code", None)
            if code is None:
                code = getattr(state, "foc_status", 0)
            if hasattr(code, "value"):            # IntEnum 兜底
                code = int(code)
            effort = getattr(state, "grippers_effort", 0)
            return (val / 1000.0, effort, int(code))
        except Exception:
            return None

    def grip_send(self, val_mm, effort=None, set_zero=0x00):
        """夹爪行程控制：val_mm 毫米（0=闭合，正=张开），连发数帧确保接收。"""
        if self.dry_run:
            print(f"  [DRY-RUN] GripperCtrl({round(val_mm * 1000)}, {effort or self.grip_effort}, 0x01)")
            return True
        angle = round(val_mm * 1000)
        effort = int(effort if effort is not None else self.grip_effort)
        if not 0 <= effort <= 5000:
            print("  [FAIL] 夹爪力矩范围 0~5000（0.001N·m，即 0~5N·m）")
            return False
        for _ in range(5):                     # 与 JointCtrl 同风格，短连发
            r = self.piper.GripperCtrl(angle, effort, 0x01, set_zero)
            if r is False:
                print("  [ABORT] GripperCtrl 发送失败（CAN 未 up / 未上电）")
                return False
            time.sleep(0.02)
        time.sleep(0.2)
        g = self.grip_feedback()
        if g:
            print(f"  [{self.arm}] [OK] 夹爪目标 {val_mm:.1f} mm 已发出，"
                  f"反馈行程 {g[0]:.1f} mm 状态码 0x{g[2]:02X}（bit6=1 为夹爪使能）")
        else:
            print(f"  [{self.arm}] [OK] 夹爪目标 {val_mm:.1f} mm 已发出（暂无反馈）")
        return True

    # ---- 指令发送 ----
    def send(self, targets):
        joints = [round(x * self.T.DEG_UNIT) for x in targets]
        self.piper.ModeCtrl(0x01, 0x01, self.speed, 0x00)  # CAN + MOVE J + 速度%
        time.sleep(0.05)
        t0 = time.monotonic()
        failed = False
        while time.monotonic() - t0 < BURST_S:
            r = self.piper.JointCtrl(*joints)
            if r is False:
                failed = True
            time.sleep(0.02)
        if failed:
            self.log(f"  [{self.arm}] [ABORT] JointCtrl 发送失败（CAN 未 up / 波特率不对 / 未上电）")
            self.log(f"  排查：ip -details link show {self.channel}；必要时 ./rdk_x5/deploy.sh can")
            return False
        return True

    def wait_arrive(self, check_idx, targets, timeout=None):
        timeout = timeout or MOVE_TIMEOUT_S
        time.sleep(0.25)
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            now = self.feedback()
            if (now is not None and self.motion_status() == 0x00
                    and all(abs(now[i] - targets[i]) <= self.tol for i in check_idx)):
                return True
            time.sleep(0.05)
        return False

    def _preflight(self):
        if not self.enabled():
            self.log(f"  [{self.arm}] [SKIP] 未上使能（按 e），不发任何指令")
            return None
        angles = self.feedback()
        if angles is None:
            self.log(f"  [{self.arm}] [FAIL] 读不到关节反馈，不发送运动指令")
            return None
        return angles

    def _clamp_target(self, idx, target):
        """越限目标钳位到 SDK 命令限位内；返回 (目标, 说明)。

        实测（2026-12-06）：越限目标会被固件整条拒绝，六轴全不动，
        所以默认钳位而不是照发。
        """
        lo, hi = self.limits[idx]
        if lo - 1e-6 <= target <= hi + 1e-6:
            return target, ""
        clamped = max(lo, min(hi, target))
        return clamped, (f"  [{self.arm}] [NOTE] 轴{idx + 1} 目标 {target:.2f}° 超出命令限位 "
                         f"[{lo:.0f}°, {hi:.0f}°]，已钳位到 {clamped:.2f}°"
                         f"（越限会被固件整条拒绝、六轴全不动）")

    def send_all(self, targets, tag="工作位置"):
        """六轴一次直发（只发送不等到位），等待用 wait_pending()。"""
        checked = []
        for i, t in enumerate(targets):
            t2, note = self._clamp_target(i, t)
            if note:
                self.log(note)
            checked.append(t2)
        if self.dry_run:
            self.log(f"  [{self.arm}] [DRY-RUN] 一次直发目标："
                     + " ".join(f"J{i + 1} {t:.2f}°" for i, t in enumerate(checked)))
            return True
        angles = self._preflight()
        if angles is None:
            return False
        if all(abs(t - a) <= self.tol for t, a in zip(checked, angles)):
            self.log(f"  [{self.arm}] [OK] 已在目标位置")
            return True
        self.log(f"  [{self.arm}] 直发{tag}（速度 {self.speed}%，一次到位，不动夹爪）：")
        self.log("    " + " ".join(f"J{i + 1} {a:.1f}->{t:.1f}"
                                   for i, (a, t) in enumerate(zip(angles, checked))))
        if not self.send(checked):
            return False
        self._pending = (list(range(6)), list(checked))
        return True

    def wait_pending(self):
        """等待已发送目标到位（send_all / send_axis 之后调用）。"""
        if not self._pending:
            return True
        check_idx, targets = self._pending
        self._pending = None
        if self.wait_arrive(check_idx, targets):
            now = self.feedback() or targets
            self.log(f"  [{self.arm}] [OK] 全轴到位：" + " ".join(f"{a:.2f}°" for a in now))
            return True
        now = self.feedback()
        cur = " ".join(f"{a:.2f}°" for a in now) if now else "未知"
        self.log(f"  [{self.arm}] [WARN] 未确认到位（当前 {cur}），请目视检查")
        return False

    def move_all(self, targets, tag="工作位置"):
        """六轴一次直发并等到位（单臂便捷入口）。"""
        ok = self.send_all(targets, tag)
        return ok and self.wait_pending()

    def send_axis(self, idx, target, tag=""):
        """单轴一次直发到 target（只发送不等到位），其余 5 轴保持当前反馈角度。"""
        target, note = self._clamp_target(idx, target)
        if note:
            self.log(note)
        if self.dry_run:
            self.log(f"  [{self.arm}] [DRY-RUN] 轴{idx + 1}{tag} 直发 -> {target:.2f}°")
            return True
        angles = self._preflight()
        if angles is None:
            return False
        if abs(target - angles[idx]) <= self.tol:
            self.log(f"  [{self.arm}] [OK] 轴{idx + 1} 已在 {angles[idx]:.2f}°")
            return True
        seg = list(angles)
        seg[idx] = target
        self.log(f"  [{self.arm}] 轴{idx + 1}{tag}: {angles[idx]:.2f}° -> {target:.2f}°"
                 f"（其余轴保持，速度 {self.speed}%）")
        if not self.send(seg):
            return False
        self._pending = ([idx], seg)
        return True

    def move_axis(self, idx, target, tag=""):
        """单轴一次直发并等到位（单臂便捷入口）。"""
        ok = self.send_axis(idx, target, tag)
        return ok and self.wait_pending()

    def jog(self, idx, delta, wait=True):
        """轴 idx+1 相对当前位置点动 delta 度（可正可负）。

        wait=False 时只发送（多臂同时点动：先各臂发送，再统一 wait_pending）。
        """
        if self.dry_run:
            self.log(f"  [{self.arm}] [DRY-RUN] 轴{idx + 1} 点动 {delta:+.2f}°")
            return True
        angles = self._preflight()
        if angles is None:
            return False
        start = angles[idx]
        target = start + delta
        lo, hi = self.limits[idx]
        if not (lo - 1e-6 <= target <= hi + 1e-6):
            self.log(f"  [{self.arm}] [SKIP] 轴{idx + 1} 当前 {start:.2f}°，{delta:+.2f}° 后 "
                     f"{target:.2f}° 超限位 [{lo:.0f}°, {hi:.0f}°]，不动")
            return False
        ok = self.send_axis(idx, target, tag=f" 点动{delta:+.2f}°")
        return ok and self.wait_pending() if wait else ok

    def go_zero(self):
        if self.dry_run:
            print(f"  [{self.arm}] [DRY-RUN] 将调用原版 SDK 回零：六轴目标全 0 + 夹爪回 0（速度 30%）")
            return True
        if not self.enabled():
            print(f"  [{self.arm}] [SKIP] 未上使能，请先按 e")
            return False
        print(f"  [{self.arm}] 原版 SDK 回零：六轴目标全 0 + 夹爪回 0（速度固定 30%）...")
        fn = getattr(self.T, "do_go_zero", None)
        if fn is None:
            print(f"  [{self.arm}] [FAIL] test_enable_toggle.py 没有 do_go_zero()")
            return False
        ok = bool(fn(self.piper))
        self.print_status()
        return ok


HELP = """  e 上使能 | d 下失能 | s 状态 | z 回零(SDK) | g 去工作位置
  1~6 该轴+step | N+ / N- ±step | N+X / N-X ±X度 | tN X 轴N到绝对X°
  o 夹爪张开 | c 夹爪闭合 | f X 夹爪行程到X mm (f X E 指定力矩) | fz 夹爪设0点
  sa 选择/切换臂(1/2/b) | step X 改步长 | w 存工作位置 | l 重载 | h 帮助
  hn 灵巧手单动作(三指+10°,旋转+5°,仅臂2) | hz 灵巧手回零(分段) | hs 灵巧手状态
  q 退出(保持使能,只释放CAN) | x 失能并退出 | Ctrl+C 急停(全部失能并强退)"""


# --------------------------------------------------------------------------
# 灵巧手 DexHand021S（装在臂2末端，走独立的 ZLG USB-CANFD 盒，与臂的 candleLight 互不干扰）
# --------------------------------------------------------------------------
HAND_DF_DEFAULT = 10.0       # 三指默认增量（度）
HAND_DR_DEFAULT = 5.0        # 旋转关节默认增量（度）
_HAND = {"mod": None, "cf": None, "hand": None, "err": ""}


def hand_open():
    """懒加载灵巧手：第一次用到才打开 ZLG 盒子，只用臂1时不占设备。"""
    if _HAND["hand"] is not None:
        return _HAND["cf"], _HAND["hand"]
    if _HAND["err"]:
        raise RuntimeError(_HAND["err"])
    try:
        cands = [HERE.parent / "hand" / "hand_nudge.py", HERE.parent / "hand_nudge.py"]
        path = next((p for p in cands if p.is_file()), None)
        if path is None:
            raise FileNotFoundError(
                "找不到 hand_nudge.py（试过 %s）" % " / ".join(str(c) for c in cands))
        spec = importlib.util.spec_from_file_location("_piper_hand_nudge", path)
        if spec is None or spec.loader is None:
            raise ImportError(f"无法加载 {path}")
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        cf, hand = mod.open_hand(None)
        _HAND.update(mod=mod, cf=cf, hand=hand, err="")
        return cf, hand
    except Exception as exc:  # noqa: BLE001
        _HAND["err"] = f"{type(exc).__name__}: {exc}"
        raise


def hand_close():
    h = _HAND["hand"]
    if h is None:
        return
    try:
        h.close()
        print("  [灵巧手] 已关闭监听并释放 ZLG CANFD 盒")
    except Exception as exc:  # noqa: BLE001
        print(f"  [灵巧手] [WARN] 关闭异常：{exc}")
    _HAND.update(mod=None, cf=None, hand=None, err="")


def hand_nudge_cmd(df=HAND_DF_DEFAULT, dr=HAND_DR_DEFAULT, release=False, dry=False):
    """三指各 +df°、旋转关节 +dr°，四条目标连续下发后统一等到位。"""
    cf, hand = hand_open()
    print(f"  [灵巧手] device_id={hand.dev} firmware={hand.fw} "
          f"三指 {df:+.0f}° / 旋转 {dr:+.0f}°")
    if dry:
        print("  [dry-run] 计划（未发送任何运动指令）：")
        for fid in cf.FINGERS:
            cur = hand.deg(fid)
            d = dr if fid == 4 else df
            want = max(hand.mindeg[fid], min(hand.maxdeg[fid], (cur or 0) + d))
            print("    %s %s° → %.1f°（限位 %.0f~%.0f）" % (
                cf.NAME[fid], "%.1f" % cur if cur is not None else "--",
                want, hand.mindeg[fid], hand.maxdeg[fid]))
        return True
    res = _HAND["mod"].nudge(hand, cf, df, dr)
    ok = _HAND["mod"].format_report(res, cf)
    if release:
        print("  [灵巧手] --release：零力矩下使能")
        hand.disable()
    else:
        print("  [灵巧手] 保持在目标位置（想释放：单独跑 hand_nudge.py --release）")
    return ok


def hand_home_cmd(release=False, dry=False):
    """分段回零到零位姿态（手指1 2° / 指2·3 0° / 旋转 20°），动作前先清故障。"""
    cf, hand = hand_open()
    mod = _HAND["mod"]
    print(f"  [灵巧手] device_id={hand.dev} firmware={hand.fw} 回零")
    if dry:
        print("  [dry-run] 计划（未发送任何运动指令）：")
        for fid in cf.FINGERS:
            cur = hand.deg(fid)
            print("    %s %s° → %.1f°（每步 ≤%g°）" % (
                cf.NAME[fid], "%.1f" % cur if cur is not None else "--",
                mod.HOME_POSE[fid], mod.HOME_STEP))
        return True
    res = mod.home_hand(hand, cf, settle_max=10.0)
    ok = mod.format_report(res, cf)
    if release:
        print("  [灵巧手] --release：零力矩下使能")
        hand.disable()
    else:
        print("  [灵巧手] 已回到零位并保持")
    return ok


def parse_args():
    p = argparse.ArgumentParser(
        description="PiPER-X 机械臂组合控制台（使能/回零/工作位置/点动微调/夹爪，可选单臂两臂）",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    p.add_argument("--arm", default="", choices=list(ARMS) + ["both", ""],
                   help="操作哪条臂：arm1 / arm2 / both（留空=启动时交互选择 1/2/b）")
    p.add_argument("--channel", default="",
                   help="CAN 通道名（仅单臂时有效；留空按臂取 can_arm1/can_arm2）")
    p.add_argument("--interface", default="", help="python-can 接口名（留空按平台默认）")
    p.add_argument("--bitrate", type=int, default=1_000_000)
    p.add_argument("--sdk-dir", default="", help="piper_sdk 源码根目录（留空自动查找）")
    p.add_argument("--workspace-file", default=str(WORKSPACE_FILE))
    p.add_argument("--toggle-path", default="", help="test_enable_toggle.py 路径（留空自动查找）")
    p.add_argument("--set", default="", help="临时覆盖工作位置目标：'1=-90,2=0' 或 6 个逗号角度")
    p.add_argument("--speed", type=int, default=SPEED_DEFAULT, help="运动速度百分比 1~100")
    p.add_argument("--step", type=float, default=STEP_DEFAULT, help="点动默认步长（度）")
    p.add_argument("--grip-effort", type=int, default=1000,
                   help="夹爪力矩（0.001N·m，0~5000，默认 1000=1N·m）")
    p.add_argument("--tol", type=float, default=TOL_DEFAULT, help="到位角度容差（度）")
    p.add_argument("--yes", action="store_true", help="跳过 y 确认")
    p.add_argument("--dry-run", action="store_true", help="只打印计划，不发任何运动指令")
    p.add_argument("--enable", action="store_true", help="命令行直发时若未使能则先上使能")
    p.add_argument("--go", action="store_true", help="直发：去工作位置后退出（保持使能）")
    p.add_argument("--zero", action="store_true", help="直发：SDK 原版回零后退出（保持使能）")
    p.add_argument("--status", action="store_true", help="只读：打印状态后退出")
    p.add_argument("--hand-nudge", action="store_true",
                   help="直发：灵巧手单动作（三指 +df°、旋转 +dr°）后退出（仅臂2）")
    p.add_argument("--hand-home", action="store_true",
                   help="直发：灵巧手分段回零后退出（仅臂2）")
    p.add_argument("--hand-df", type=float, default=HAND_DF_DEFAULT,
                   help="灵巧手三指增量（度）")
    p.add_argument("--hand-dr", type=float, default=HAND_DR_DEFAULT,
                   help="灵巧手旋转关节增量（度）")
    p.add_argument("--hand-release", action="store_true",
                   help="灵巧手动作后零力矩释放（默认保持位置）")
    return p.parse_args()


def parse_set(text):
    out = {}
    text = text.strip()
    if "=" in text:
        for part in text.replace(";", ",").split(","):
            part = part.strip()
            if not part:
                continue
            k, _, v = part.partition("=")
            k = k.strip().lower().lstrip("j")
            if not k.isdigit() or not 1 <= int(k) <= 6:
                raise ValueError(f"轴号必须是 1~6：{part!r}")
            out[int(k)] = float(v)
        if not out:
            raise ValueError("--set 没有解析出任何角度")
        return out
    vals = [float(x) for x in text.replace(" ", "").split(",") if x]
    if len(vals) != 6:
        raise ValueError("--set 逗号形式必须给满 6 个角度")
    return {i + 1: v for i, v in enumerate(vals)}


def confirm(prompt, assume_yes):
    if assume_yes:
        print(f"{prompt}  （--yes 已确认）")
        return True
    try:
        return input(f"{prompt} 输入 y 回车确认，其它键取消 > ").strip().lower() == "y"
    except (KeyboardInterrupt, EOFError):
        print()
        return False


def choose_arms(arg_value):
    """确定初始选定的臂：命令行给定或交互输入。返回 ['arm1'] / ['arm2'] / ['arm1','arm2']。

    注意：无论初始选定哪条，两条臂的连接都会建立；选定只决定指令路由。
    """
    v = (arg_value or "").strip().lower()
    if not v:
        try:
            v = input("选择初始控制的臂 [1=arm1 / 2=arm2 / b=两臂] > ").strip().lower()
        except (KeyboardInterrupt, EOFError):
            print()
            return None
        if not v:
            v = "arm1"
    v = {"1": "arm1", "2": "arm2", "b": "both"}.get(v, v)
    if v == "both":
        return list(ARMS)
    if v in ARMS:
        return [v]
    print(f"[FAIL] 臂选择无效：{arg_value!r}（可用 arm1 / arm2 / both，或交互输入 1 / 2 / b）")
    return None


def main():
    args = parse_args()
    try:
        T = load_toggle(args.toggle_path)
    except RuntimeError as e:
        print(f"[FAIL] {e}")
        return 1
    T._fix_console()
    if not 1 <= args.speed <= 100:
        print("[FAIL] --speed 必须在 1~100")
        return 1
    if not 0.5 <= args.step <= 30:
        print("[FAIL] --step 必须在 0.5~30 度")
        return 1

    arms = choose_arms(args.arm)
    if arms is None:
        return 0

    ws_file = Path(args.workspace_file)
    workspace = load_workspace(ws_file)
    iface, _ = T._default_iface()

    print("=" * 66)
    print(f"PiPER-X 组合控制台  初始选定={'+'.join(arms)}  "
          f"连接=arm1+arm2（两条连接始终保持，sa 只切换指令路由）  "
          f"interface={args.interface or iface}")
    print("=" * 66)
    print("  启动不发任何运动指令。运动全程保持使能；")
    print("  q 退出保持使能只释放 CAN；Ctrl+C 急停=立即全部失能并强退；x=失能并退出。")
    print("  请确认周围空旷、支架稳固，手不要放在关节运动范围内。")
    if len(arms) > 1:
        print("  [两臂模式] g/点动/tN 会同时驱动两条臂，确保运动空间互不干涉！")

    for a in ARMS:
        channel = args.channel if (args.channel and len(arms) == 1 and a == arms[0]) \
            else CHANNEL_DEFAULT[a]
        ok_link, link_msg = check_can_link(channel)
        if link_msg:
            print((f"  [{a}] [WARN] " if ok_link else f"[FAIL] ") + link_msg)
        if not ok_link:
            return 1

    sdk = T.load_sdk(SimpleNamespace(sdk_dir=args.sdk_dir))
    if sdk is None:
        return 1

    consoles = {}
    for a in ARMS:
        channel = args.channel if (args.channel and len(arms) == 1 and a == arms[0]) \
            else CHANNEL_DEFAULT[a]
        targets = list(workspace[a])
        if args.set:
            try:
                for j, v in parse_set(args.set).items():
                    targets[j - 1] = v
            except ValueError as e:
                print(f"[FAIL] --set 解析失败：{e}")
                return 1
        try:
            piper = T.connect(SimpleNamespace(channel=channel,
                                              interface=args.interface or iface,
                                              bitrate=args.bitrate,
                                              sdk_dir=args.sdk_dir), sdk)
        except Exception as e:
            print(f"[{a}] [FAIL] 连接失败：{type(e).__name__}: {e}")
            print("  排查：退出松灵上位机；确认 CAN 接口名（板端 can_arm1 / can_arm2）")
            return 1
        consoles[a] = Console(piper, T, arm=a, channel=channel, speed=args.speed,
                              step=args.step, tol=args.tol, targets=targets,
                              grip_effort=args.grip_effort, dry_run=args.dry_run)

    selected = list(consoles.keys())

    def sel():
        return [consoles[n] for n in selected]

    def sel_tag():
        return "+".join(selected)

    def estop_all():
        print("\n[ESTOP] Ctrl+C 急停：立即对全部已连接臂下失能并退出 ...")
        for name, c in consoles.items():
            try:
                if c.enabled():
                    T.do_disable(c.piper)
                    print(f"  [{name}] 已失能")
                else:
                    print(f"  [{name}] 本来就未使能")
            except Exception as e:
                print(f"  [{name}] [WARN] 失能异常：{e}")

    def wait_all_pending():
        """统一等待所有选定臂的已发送运动到位。"""
        ok = True
        for c in sel():
            if not c.wait_pending():
                ok = False
        return ok

    direct = any((args.go, args.zero, args.status))
    ret = 0
    estopped = False
    try:
        time.sleep(1.0)
        print("  当前状态（工作位置目标来自 workspace.json / --set）：")
        for c in consoles.values():
            c.print_status()

        if args.hand_nudge:
            if "arm2" not in selected:
                print(f"[FAIL] 灵巧手装在臂2末端，当前选定是 {sel_tag()}；请用 --arm arm2")
                return 1
            return 0 if hand_nudge_cmd(args.hand_df, args.hand_dr,
                                       args.hand_release, dry=args.dry_run) else 2

        if args.hand_home:
            if "arm2" not in selected:
                print(f"[FAIL] 灵巧手装在臂2末端，当前选定是 {sel_tag()}；请用 --arm arm2")
                return 1
            return 0 if hand_home_cmd(args.hand_release, dry=args.dry_run) else 2

        if direct:
            if args.status:
                return 0
            for c in sel():
                if not c.enabled():
                    if not args.enable:
                        print(f"[FAIL] {c.arm} 未上使能：加 --enable，或用交互模式按 e")
                        return 1
                    if not T.do_enable(c.piper):
                        return 1
            if args.go:
                sent = all(c.send_all(c.targets) for c in sel())
                if not (sent and wait_all_pending()):
                    ret = 2
            elif args.zero:
                for c in sel():
                    if not c.go_zero():
                        ret = 2
            print("[EXIT] 直发结束退出（保持使能，CAN 已释放）")
            return ret

        print("-" * 66)
        print(HELP)
        print("-" * 66)
        while True:
            try:
                line = input(f"[组合控制台 {sel_tag()}] > ").strip()
            except KeyboardInterrupt:
                estop_all()
                estopped = True
                break
            except EOFError:
                print()
                line = "q"
            cmd = line.lower()
            try:
                if cmd in ("q", "quit", "exit", "退出"):
                    break
                if cmd in ("x", "dq"):
                    print("  [EXIT] 失能全部已连接臂后退出 ...")
                    for name, c in consoles.items():
                        if c.enabled():
                            T.do_disable(c.piper)
                            print(f"  [{name}] 已失能")
                        else:
                            print(f"  [{name}] 本来就未使能")
                    break
                if cmd in ("h", "help", "?", "帮助"):
                    print(HELP)
                    continue
                if cmd == "sa":
                    raw = input("  选择臂 [1=arm1 / 2=arm2 / b=两臂] > ").strip().lower()
                    v = {"1": "arm1", "2": "arm2", "b": "both"}.get(raw, raw)
                    if v == "both":
                        picked = list(consoles.keys())
                    elif v in consoles:
                        picked = [v]
                    else:
                        print(f"  无效选择（已连接：{' / '.join(consoles.keys())}）")
                        continue
                    selected[:] = picked
                    print(f"  [OK] 当前选定臂：{sel_tag()}")
                    continue
                if cmd in ("hn", "hand"):
                    if "arm2" not in selected:
                        print(f"  ✗ 灵巧手装在臂2末端，当前选定是 {sel_tag()}；先 sa 切到 2 或 b")
                        continue
                    if not confirm(f"  灵巧手三指各 {HAND_DF_DEFAULT:+.0f}°、"
                                   f"旋转关节 {HAND_DR_DEFAULT:+.0f}°？", args.yes):
                        print("  已取消")
                        continue
                    try:
                        hand_nudge_cmd(HAND_DF_DEFAULT, HAND_DR_DEFAULT, dry=args.dry_run)
                    except Exception as e:  # noqa: BLE001
                        print(f"  [FAIL] 灵巧手：{type(e).__name__}: {e}")
                    continue
                if cmd in ("hz", "home-hand"):
                    if "arm2" not in selected:
                        print(f"  ✗ 灵巧手装在臂2末端，当前选定是 {sel_tag()}；先 sa 切到 2 或 b")
                        continue
                    if not confirm("  灵巧手分段回零（指1 2°/指2·3 0°/旋转 20°，动作前先清故障）？",
                                   args.yes):
                        print("  已取消")
                        continue
                    try:
                        hand_home_cmd(dry=args.dry_run)
                    except Exception as e:  # noqa: BLE001
                        print(f"  [FAIL] 灵巧手：{type(e).__name__}: {e}")
                    continue
                if cmd == "hs":
                    if "arm2" not in selected:
                        print(f"  ✗ 灵巧手装在臂2末端，当前选定是 {sel_tag()}；先 sa 切到 2 或 b")
                        continue
                    try:
                        cf, hand = hand_open()
                        hand.status("灵巧手状态")
                    except Exception as e:  # noqa: BLE001
                        print(f"  [FAIL] 灵巧手：{type(e).__name__}: {e}")
                    continue
                if cmd == "e":
                    for c in sel():
                        T.do_enable(c.piper)
                    continue
                if cmd == "d":
                    for c in sel():
                        T.do_disable(c.piper)
                    continue
                if cmd in ("s", "status"):
                    for c in sel():
                        c.print_status()
                    continue
                if cmd == "z":
                    if confirm("  回零（六轴到 0 + 夹爪回 0，速度 30%）？", args.yes):
                        for c in sel():          # do_go_zero 内部等待到位，顺序执行
                            c.go_zero()
                    else:
                        print("  已取消")
                    continue
                if cmd in ("g", "a"):
                    for c in sel():
                        angles = c.feedback()
                        if angles:
                            print(f"  [{c.arm}] 计划（一次直发，六轴同时到位）：")
                            for i in range(6):
                                lo, hi = c.limits[i]
                                print(f"    轴{i + 1}: {angles[i]:.2f} -> {c.targets[i]:.2f}°"
                                      f"  限位[{lo:.0f},{hi:.0f}]")
                    if confirm(f"  确认对 {sel_tag()} 执行？", args.yes):
                        all_sent = all(c.send_all(c.targets) for c in sel())
                        if all_sent:
                            wait_all_pending()
                    else:
                        print("  已取消")
                    continue
                if cmd == "l":
                    workspace = load_workspace(ws_file)
                    for c in sel():
                        c.targets[:] = workspace[c.arm]
                    print(f"[OK] 已重载 {ws_file}")
                    for c in sel():
                        c.print_status()
                    continue
                if cmd == "w":
                    for c in sel():
                        workspace[c.arm] = list(c.targets)
                    save_workspace(workspace, ws_file)
                    continue
                if cmd.startswith("step"):
                    parts = cmd.split()
                    if len(parts) == 1:
                        print(f"  当前步长 {sel()[0].step:.1f}°（用法：step 2）")
                    else:
                        try:
                            v = float(parts[1])
                        except ValueError:
                            print("  步长必须是数字")
                            continue
                        if not 0.5 <= v <= 30:
                            print("  步长范围 0.5~30 度")
                            continue
                        for c in consoles.values():
                            c.step = v
                        print(f"  [OK] 步长 -> {v:.1f}°")
                    continue
                if cmd == "o":                       # 夹爪张开
                    for c in sel():
                        c.grip_send(100.0)
                    continue
                if cmd == "c":                       # 夹爪闭合
                    for c in sel():
                        c.grip_send(0.0)
                    continue
                if cmd.startswith("f"):              # f X / f X E / fz
                    rest = cmd[1:].strip()
                    if rest == "z":
                        if confirm("  把夹爪当前位置设为 0 点（set_zero=0xAE）？", args.yes):
                            for c in sel():
                                c.grip_send(0.0, set_zero=0xAE)
                        continue
                    parts = rest.replace(",", " ").split()
                    if not parts:
                        for c in sel():
                            g = c.grip_feedback()
                            cur = f"{g[0]:.1f} mm" if g else "无反馈"
                            print(f"  [{c.arm}] 用法：f 60（行程到 60mm）/ f 60 1500（指定力矩）/ "
                                  f"c 闭合 / o 张开；当前 {cur}")
                        continue
                    try:
                        v = float(parts[0])
                        e = int(parts[1]) if len(parts) > 1 else None
                    except ValueError:
                        print("  用法：f 60  /  f 60 1500")
                        continue
                    if not 0 <= v <= 100:
                        print("  行程范围 0~100 mm（0=闭合；SDK 可能钳到 ~90mm）")
                        continue
                    for c in sel():
                        c.grip_send(v, effort=e)
                    continue
                # tN X：轴N 到绝对角度
                if cmd.startswith("t") and len(cmd) > 1:
                    parts = line[1:].replace(",", " ").split()
                    if not parts or not parts[0].isdigit() or not 1 <= int(parts[0]) <= 6 \
                            or len(parts) < 2:
                        print("  用法：t3 -26  （轴3 直发到 -26°，其余轴保持）")
                        continue
                    j = int(parts[0])
                    try:
                        v = float(parts[1])
                    except ValueError:
                        print("  角度必须是数字")
                        continue
                    if confirm(f"  {sel_tag()} 轴{j} 直发到 {v:.2f}°？", args.yes):
                        all_sent = all(c.send_axis(j - 1, v, tag=" 绝对") for c in sel())
                        if all_sent:
                            wait_all_pending()
                    continue
                # N / N+ / N- / N+X / N-X：点动
                if cmd and cmd[0] in "123456":
                    j = int(cmd[0])
                    rest = cmd[1:].strip()
                    if rest in ("", "+"):
                        delta = sel()[0].step
                    elif rest == "-":
                        delta = -sel()[0].step
                    elif rest.startswith("+"):
                        try:
                            delta = float(rest[1:])
                        except ValueError:
                            print(f"  用法：{j} / {j}+ / {j}- / {j}+2 / {j}-2")
                            continue
                    elif rest.startswith("-"):
                        try:
                            delta = -float(rest[1:])
                        except ValueError:
                            print(f"  用法：{j} / {j}+ / {j}- / {j}+2 / {j}-2")
                            continue
                    else:
                        print(f"  用法：{j} / {j}+ / {j}- / {j}+2 / {j}-2")
                        continue
                    all_sent = all(c.jog(j - 1, delta, wait=False) for c in sel())
                    if all_sent:
                        wait_all_pending()
                    continue
                print("  （未知输入，h 看帮助）")
            except ValueError as e:
                print(f"  [FAIL] {e}")
            except KeyboardInterrupt:
                estop_all()
                estopped = True
                break
    except KeyboardInterrupt:
        estop_all()
        estopped = True
    finally:
        hand_close()
        if not estopped:
            for name, c in consoles.items():
                try:
                    en = c.enabled() if not args.dry_run else False
                    state = "保持使能（未发失能指令）" if en else "未使能"
                    print(f"  [{name}] 退出时{state}")
                    if en:
                        print(f"  [提醒] {name} 仍带电保持当前位置；要失能请重进按 d，"
                              "失能前先去收拢姿态或托住腕部（伸展位失能会下坠）。")
                except Exception:
                    pass
        for name, c in consoles.items():
            try:
                if hasattr(c.piper, "DisconnectPort"):
                    c.piper.DisconnectPort()
                    print(f"  [{name}] DisconnectPort() 已调用，CAN({c.channel}) 已释放")
            except Exception:
                pass
        print("结束。")
    return ret


if __name__ == "__main__":
    sys.exit(main())
