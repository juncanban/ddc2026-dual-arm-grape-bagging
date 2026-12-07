#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""PiPER-X 工作位置到位程序（键盘交互 + 命令行直发，单臂）。

用途：把一条臂从任意位置「一键」摆到预先设定的工作位置（初始工作坐标），
      也可以单轴单独去工作位置角度、原版 SDK 回零、键盘改目标角度。
      （「工作区」只是早期叫法，就是一个固定的初始工作坐标。）

与 test_enable_toggle.py 同一套连接/使能/反馈读取逻辑（本文件按路径加载它，
不改原文件）。启动时不发任何运动指令，必须先按 e 上使能。

工作位置默认值（可用键盘 t 改、w 存到 workspace.json、--set 临时覆盖）：
  臂1: 轴1 -90  轴2 0  轴3 -25  轴4 30  轴5 2.5  轴6 -0.5
  臂2: 轴1 0    轴2 0  轴3 -45  轴4 60  轴5 10   轴6 -90
       （以 workspace.json 为准；臂2 J2 不能为负，SDK 命令限位 [0,180]）

运动策略（与原版 SDK 回零同一套流程）：
  - 去工作位置 = 一次直发：ModeCtrl(CAN/MOVEJ/速度%) -> 0.5s 连发 JointCtrl(六轴目标)
    -> 等 motion_status==0x00 且角度到位（最多 --timeout 秒）。
    不逐轴、不分段、没有单段角度限制，只限速度（默认 20%）；不动夹爪。
  - 单轴（1~6）同样一次直发：只改该轴目标，其余 5 轴目标 = 当前反馈角度（保持不动）。
  - 到位未确认立即中止并提示，不硬发下一条指令。
  - 默认不限位：目标超出 SDK 命令限位只打印告警、照常发送
    （--limit-policy refuse 可改回拒绝，clamp 可钳到限位内）；
    保持轴越限只告警、不自动拉回。
  - 回零（z / --zero）不改写：直接调用 test_enable_toggle.py 的 do_go_zero()
    （官方 piper_ctrl_go_zero.py）：六轴目标全 0 + 夹爪回 0，速度固定 30%。
  - 启动先检查 CAN 接口是否已 up（板端 can_arm1/can_arm2），未 up 直接报错退出，
    避免出现一堆 EnableArm send failed / SEND_MESSAGE_FAILED。

交互按键（回车提交）：
  e  上使能          d  下失能          s  打印当前角度 / 目标 / 差值
  g  去工作位置（一次直发，六轴同时到位）   a  同 g（保留旧按键习惯）
  1~6  只让该轴去工作位置目标（单轴单轴试）
  t  逐轴键盘设定目标（回车=不改）      t3 33  直接把轴3目标设为 33°
  z  回零（原版 SDK：六轴目标全 0 + 夹爪回 0，速度固定 30%）
  w  把当前目标写入 workspace.json      l  重新加载 workspace.json
  q  退出（若仍使能会先自动失能）      Ctrl+C 立即失能并退出

命令行直发（脚本/复现用；未使能时需加 --enable 才会先上使能）：
  python cli/arm/goto_workspace.py --arm arm1 --go --enable --yes   # 到位后自动退出
  python cli/arm/goto_workspace.py --arm arm2 --axis 3 --enable
  python cli/arm/goto_workspace.py --arm arm1 --zero --enable   # SDK 原版回零
  python cli/arm/goto_workspace.py --arm arm1 --status          # 只读
  python cli/arm/goto_workspace.py --arm arm2 --go --dry-run     # 只打印计划
  python cli/arm/goto_workspace.py --arm arm2 --set "0,0,-45,60,10,-90" --go

板端（RDK X5）示例：
  python3 goto_workspace.py --arm arm1 --channel can_arm1 --interface socketcan

前置条件：完全退出松灵上位机；24V 供电；处于 CAN 模式/从臂模式；
          周围空旷、支架稳固，手不要放在关节运动范围内。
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
# test_enable_toggle.py 可能与本文件同目录，也可能还在重构前的位置；按顺序找
TOGGLE_CANDIDATES = (
    HERE / "test_enable_toggle.py",
    HERE.parent / "test_enable_toggle.py",
    HERE.parent.parent / "test_enable_toggle.py",
    HERE / "rdk_x5" / "test_enable_toggle.py",
    HERE.parent / "rdk_x5" / "test_enable_toggle.py",
    HERE.parent.parent / "rdk_x5" / "test_enable_toggle.py",
)
TOGGLE_PATH = TOGGLE_CANDIDATES[0]
WORKSPACE_FILE = HERE / "workspace.json"

ARMS = ("arm1", "arm2")
DEFAULT_WORKSPACE = {
    "arm1": [-90.0, 0.0, -25.0, 30.0, 2.5, -0.5],
    "arm2": [0.0, 0.0, -45.0, 60.0, 10.0, -90.0],
}
WORKSPACE_NOTE = {
    "arm1": "用户给定的工作位置（初始工作坐标）；2026-12-07 调整 J3=-25 / J4=30",
    "arm2": "2026-12-07 调整 J1=0 / J4=60 / J5=10 / J6=-90；J2 保持 0.0"
            "（SDK 命令限位 [0,180]，负值命令会被固件整条拒绝）",
}
CHANNEL_DEFAULT = {"arm1": "can_arm1", "arm2": "can_arm2"}
SPEED_DEFAULT = 20          # 速度百分比（用户指定 20）
TIMEOUT_DIRECT_S = 60.0     # 一次直发后的到位等待上限（大角度一次走完，给足时间）
TOL_DEFAULT = 0.2           # 到位角度容差（度）


# ---------------------------------------------------------------------------
# 加载 test_enable_toggle.py（复用 connect / do_enable / joint_feedback_deg 等）
# ---------------------------------------------------------------------------
def toggle_search_list():
    """TOGGLE_CANDIDATES + 向上 4 层目录的常见摆放位置（板端 ~/piper_test 布局）。"""
    cands = list(TOGGLE_CANDIDATES)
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


def resolve_toggle_path(explicit=""):
    """定位 test_enable_toggle.py；explicit 为 --toggle-path 指定值或 GW_TOGGLE 环境变量。"""
    explicit = explicit or os.environ.get("GW_TOGGLE", "")
    if explicit:
        p = Path(explicit).expanduser().resolve()
        if not p.is_file():
            raise RuntimeError(f"--toggle-path 指定的文件不存在：{p}")
        return p
    cands = toggle_search_list()
    for p in cands:
        if p.is_file():
            return p
    raise RuntimeError("找不到 test_enable_toggle.py，请用 --toggle-path 指定。查找过：\n  "
                       + "\n  ".join(str(p) for p in cands))


def load_toggle(explicit=""):
    path = resolve_toggle_path(explicit)
    print(f"[CFG] 复用业务模块: {path}")
    spec = importlib.util.spec_from_file_location("arm_toggle", str(path))
    mod = importlib.util.module_from_spec(spec)
    sys.modules["arm_toggle"] = mod
    spec.loader.exec_module(mod)
    return mod


# ---------------------------------------------------------------------------
# 工作位置（初始工作坐标）读写
# ---------------------------------------------------------------------------
def load_workspace(path=WORKSPACE_FILE):
    """返回 {"arm1": [6], "arm2": [6]}；文件缺失或某臂缺项时用默认值补齐。"""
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
                    print(f"[WARN] {path} 中 {arm} 角度不是数字，改用默认值")
    for arm, vals in DEFAULT_WORKSPACE.items():
        data.setdefault(arm, list(vals))
    return data


def save_workspace(data, path=WORKSPACE_FILE):
    payload = {
        arm: {"angles": [round(float(x), 3) for x in data[arm]],
              "note": WORKSPACE_NOTE.get(arm, "")}
        for arm in ARMS if arm in data
    }
    path.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n",
                    encoding="utf-8")
    print(f"[OK] 已写入 {path}")


def parse_set(text):
    """解析 --set：'1=-90,2=0' 或 '-90,0,-26,33,2.5,-0.5' -> {轴号: 角度}。"""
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


# ---------------------------------------------------------------------------
# 运动核心
# ---------------------------------------------------------------------------
class Mover:
    def __init__(self, piper, toggle, *, speed, tol, timeout,
                 limit_policy="allow", dry_run=False, log=print, channel=""):
        self.piper = piper
        self.T = toggle
        self.speed = int(speed)
        self.tol = float(tol)
        self.timeout = float(timeout)
        self.limit_policy = limit_policy
        self.over_limit_ok = set()      # 交互模式下人工确认过「越限位仍发送」的轴
        self.dry_run = dry_run
        self.log = log
        self.limits = toggle.JOINT_LIMITS_DEG
        self.channel = channel or "can_arm1"

    # ---- 状态读取 ----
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

    # ---- 指令发送 ----
    def send(self, targets, burst_s=0.5):
        """短时连发 JointCtrl（与点动程序一致）。返回 False = CAN 发送失败。"""
        joints = [round(x * self.T.DEG_UNIT) for x in targets]
        self.piper.ModeCtrl(0x01, 0x01, self.speed, 0x00)  # CAN + MOVE J + 速度%
        time.sleep(0.05)
        t0 = time.monotonic()
        failed = False
        while time.monotonic() - t0 < burst_s:
            r = self.piper.JointCtrl(*joints)
            if r is False:
                failed = True
            time.sleep(0.02)
        if failed:
            self.log("  [ABORT] JointCtrl 发送失败（CAN 未 up / 波特率不对 / 机械臂未上电或未接线）")
            self.log("  排查：ip -details link show " + self.channel + " ；必要时 ./rdk_x5/deploy.sh can")
        return not failed

    def wait_arrive(self, check_idx, targets):
        time.sleep(0.25)                     # 避开上一目标遗留的到位标志
        t0 = time.monotonic()
        while time.monotonic() - t0 < self.timeout:
            now = self.feedback()
            ms = self.motion_status()
            if (now is not None and ms == 0x00
                    and all(abs(now[i] - targets[i]) <= self.tol for i in check_idx)):
                return True
            time.sleep(0.05)
        return False

    # ---- 限位检查 ----
    def out_of_limit(self, idx, target):
        lo, hi = self.limits[idx]
        return not (lo - 1e-6 <= target <= hi + 1e-6)

    def check_target(self, idx, target):
        """返回 (目标, 说明)；越限时按策略处理。"""
        if not self.out_of_limit(idx, target):
            return target, ""
        lo, hi = self.limits[idx]
        msg = (f"轴{idx + 1} 目标 {target:.2f}° 超出 SDK 命令限位 "
               f"[{lo:.0f}°, {hi:.0f}°]")
        if self.limit_policy == "clamp":
            new = max(lo, min(hi, target))
            return new, f"{msg}，已钳到 {new:.2f}°"
        if self.limit_policy == "allow" or idx in self.over_limit_ok:
            return target, f"{msg}，不限位，继续发送"
        raise ValueError(msg + "（可用 --limit-policy clamp/allow，或键盘改目标）")

    def warn_hold_axes(self, angles, moving_idx):
        for i, v in enumerate(angles):
            if i == moving_idx or not self.out_of_limit(i, v):
                continue
            lo, hi = self.limits[i]
            self.log(f"  [WARN] 保持轴{i + 1} 当前 {v:.2f}° 在命令限位 "
                     f"[{lo:.0f}°, {hi:.0f}°] 外，本程序保持原位不动（不自动拉回）")

    # ---- 运动：全部「一次直发」，不逐轴、不分段 ----
    def _prepare(self, targets):
        """限位策略处理后的目标列表 + 告警。"""
        checked = []
        for i, t in enumerate(targets):
            t2, note = self.check_target(i, t)
            if note:
                self.log(f"  [NOTE] {note}")
            checked.append(t2)
        return checked

    def _preflight(self):
        """发送前检查：使能 + 能读到反馈。返回当前角度或 None。"""
        if not self.enabled():
            self.log("  [ABORT] 机械臂未使能/已失能（急停？），不发任何指令")
            return None
        angles = self.feedback()
        if angles is None:
            self.log("  [ABORT] 读不到关节反馈，不发送运动指令")
            return None
        return angles

    def go_direct(self, targets, tag="工作位置"):
        """六轴一次直发到 targets（SDK 回零同款流程，不动夹爪）。返回 True=已到位。"""
        checked = self._prepare(targets)
        if self.dry_run:
            self.log("  [DRY-RUN] 一次直发目标："
                     + " ".join(f"J{i + 1} {t:.2f}°" for i, t in enumerate(checked)))
            return True
        angles = self._preflight()
        if angles is None:
            return False
        if all(abs(t - a) <= self.tol for t, a in zip(checked, angles)):
            self.log("  [OK] 已在目标位置：" + " ".join(f"{a:.2f}°" for a in angles))
            return True
        self.log(f"  直发{tag}（速度 {self.speed}%，一次到位，不分段，不动夹爪）：")
        self.log("    " + " ".join(f"J{i + 1} {a:.1f}->{t:.1f}"
                                   for i, (a, t) in enumerate(zip(angles, checked))))
        if not self.send(checked):
            return False
        if self.wait_arrive(range(6), checked):
            now = self.feedback() or checked
            self.log("  [OK] 全轴已到工作位置：" + " ".join(f"{a:.2f}°" for a in now))
            return True
        now = self.feedback()
        cur_txt = " ".join(f"{a:.2f}°" for a in now) if now else "未知"
        self.log(f"  [ABORT] 未确认到位（当前 {cur_txt}，"
                 f"motion_status={self.motion_status()}），请目视检查")
        return False

    def move_axis(self, idx, target, tag=""):
        """单轴一次直发到 target；其余 5 轴保持当前反馈角度。返回 True=已到位。"""
        target, note = self.check_target(idx, target)
        if note:
            self.log(f"  [NOTE] {note}")
        if self.dry_run:
            self.log(f"  [DRY-RUN] 轴{idx + 1}{tag} 一次直发 -> {target:.2f}°")
            return True
        angles = self._preflight()
        if angles is None:
            return False
        if abs(target - angles[idx]) <= self.tol:
            self.log(f"  [OK] 轴{idx + 1}{tag} 已在目标附近：{angles[idx]:.2f}°")
            return True
        self.warn_hold_axes(angles, idx)
        seg = list(angles)
        seg[idx] = target
        self.log(f"  轴{idx + 1}{tag}: {angles[idx]:.2f}° -> {target:.2f}°"
                 f"（速度 {self.speed}%，一次到位，不分段）")
        if not self.send(seg):
            return False
        if not self.wait_arrive([idx], seg):
            now = self.feedback()
            cur_txt = f"{now[idx]:.2f}°" if now else "未知"
            self.log(f"  [ABORT] 轴{idx + 1} 未确认到位"
                     f"（当前 {cur_txt}，目标 {target:.2f}°，"
                     f"motion_status={self.motion_status()}），请目视检查")
            return False
        self.log(f"  [OK] 轴{idx + 1}{tag} 到位：{target:.2f}°")
        return True


# ---------------------------------------------------------------------------
# 回零：直接用原版 SDK 逻辑（不在本文件里重写）
# ---------------------------------------------------------------------------
def sdk_go_zero(T, piper) -> bool:
    """调用 test_enable_toggle.py 的 do_go_zero()（官方 piper_ctrl_go_zero.py）。

    原版行为：ModeCtrl(0x01,0x01,30,0x00) -> 0.5s 连发 JointCtrl(0,0,0,0,0,0)
    + GripperCtrl(0,1000,0x01,0) -> 等 motion_status==0x00（最多 15s）。
    注意：速度固定 30%（不受 --speed 影响），夹爪也会一起回 0。
    """
    fn = getattr(T, "do_go_zero", None)
    if fn is None:
        print("[FAIL] 加载的 test_enable_toggle.py 没有 do_go_zero()，无法用原版 SDK 回零；"
              "请换用带回零的版本，或用 --toggle-path 指定。")
        return False
    return bool(fn(piper))


# ---------------------------------------------------------------------------
# 打印 / 确认
# ---------------------------------------------------------------------------
def fmt_row(i, cur, tgt, lim):
    lo, hi = lim
    d = tgt - cur
    flag = "" if lo - 1e-6 <= tgt <= hi + 1e-6 else "  <-- 目标超限位"
    return (f"  轴{i + 1}: 当前 {cur:8.2f}°  目标 {tgt:8.2f}°  "
            f"差 {d:+8.2f}°  限位[{lo:.0f},{hi:.0f}]{flag}")


def print_status(mv, targets):
    angles = mv.feedback()
    lst = mv.T.joint_enable_list(mv.piper)
    en = "未知" if not lst else ("全部使能" if all(lst) else
                                ("全部失能" if not any(lst) else "部分使能"))
    print(f"  使能: {en}   速度 {mv.speed}%   一次直发（不逐轴/不分段）   "
          f"容差 {mv.tol:.1f}°   限位策略 {mv.limit_policy}"
          f"{'  DRY-RUN' if mv.dry_run else ''}")
    if angles is None:
        print("  [WARN] 读不到关节反馈")
        return None
    for i in range(6):
        print(fmt_row(i, angles[i], targets[i], mv.limits[i]))
    return angles


def confirm(prompt, assume_yes):
    if assume_yes:
        print(f"{prompt}  （--yes 已确认）")
        return True
    try:
        return input(f"{prompt} 输入 y 回车确认，其它键取消 > ").strip().lower() == "y"
    except (KeyboardInterrupt, EOFError):
        print()
        return False


# ---------------------------------------------------------------------------
# CAN 接口预检（板端：接口没 up 时任何发送都会 SEND_MESSAGE_FAILED）
# ---------------------------------------------------------------------------
def check_can_link(channel):
    """返回 (ok, 提示)。非 Linux（开发机）直接放行。"""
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
    if not flags & 0x1:                      # IFF_UP
        return False, (f"{channel} 没有启动（state={state}），CAN 发送会全部失败，"
                       f"这就是 EnableArm send failed / SEND_MESSAGE_FAILED 的原因。\n"
                       f"  先执行：cd ~/piper_test && ./rdk_x5/deploy.sh can arm1"
                       f"   # 臂2 用 arm2，两臂都起用 can")
    if state != "up":
        return True, (f"{channel} 已 up 但 state={state}：可能对端没接/机械臂未上电，"
                      f"发送可能失败")
    return True, ""


# ---------------------------------------------------------------------------
# 主流程
# ---------------------------------------------------------------------------
def parse_args():
    p = argparse.ArgumentParser(
        description="PiPER-X 工作位置到位程序（键盘交互 / 命令行直发）",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    p.add_argument("--arm", default="arm1", choices=list(ARMS), help="操作哪条臂")
    p.add_argument("--channel", default="", help="CAN 通道名（留空按臂取默认 can_arm1/can_arm2）")
    p.add_argument("--interface", default="", help="python-can 接口名（留空按平台默认）")
    p.add_argument("--bitrate", type=int, default=1_000_000)
    p.add_argument("--sdk-dir", default="", help="piper_sdk 源码根目录（留空自动查找）")
    p.add_argument("--workspace-file", default=str(WORKSPACE_FILE), help="工作位置 JSON 路径（默认 workspace.json）")
    p.add_argument("--toggle-path", default="", help="test_enable_toggle.py 路径（留空自动查找）")
    p.add_argument("--set", default="", help="临时覆盖目标：'1=-90,2=0' 或 6 个逗号分隔角度")
    p.add_argument("--speed", type=int, default=SPEED_DEFAULT, help="速度百分比 1~100")
    p.add_argument("--tol", type=float, default=TOL_DEFAULT, help="到位角度容差（度）")
    p.add_argument("--timeout", type=float, default=0.0,
                   help=f"到位等待上限秒（留空用 {TIMEOUT_DIRECT_S:.0f}s）")
    p.add_argument("--limit-policy", default="", choices=["", "refuse", "clamp", "allow"],
                   help="目标超 SDK 命令限位时的处理（留空：交互=逐轴询问，命令行=拒绝）")
    p.add_argument("--yes", action="store_true", help="跳过 y 确认")
    p.add_argument("--dry-run", action="store_true", help="只打印计划，不发任何运动指令")
    p.add_argument("--enable", action="store_true", help="命令行直发时若未使能则先上使能")
    p.add_argument("--go", action="store_true",
                   help="直发：一次直发去工作位置（六轴同时到位，不动夹爪）")
    p.add_argument("--axis", type=int, default=0, help="直发：只让该轴(1~6)去工作位置目标")
    p.add_argument("--zero", action="store_true",
                   help="直发：原版 SDK 回零（六轴目标全 0 + 夹爪回 0，速度 30%）")
    p.add_argument("--status", action="store_true", help="只读：打印当前角度与目标后退出")
    p.add_argument("--keep-enabled", action="store_true",
                   help="退出时不自动失能（默认退出自动失能并释放 CAN）")
    return p.parse_args()


def main():
    args = parse_args()
    T = load_toggle(args.toggle_path)
    T._fix_console()
    if not 1 <= args.speed <= 100:
        print("[FAIL] --speed 必须在 1~100")
        return 1
    if args.axis and not 1 <= args.axis <= 6:
        print("[FAIL] --axis 必须是 1~6")
        return 1

    ws_file = Path(args.workspace_file)
    workspace = load_workspace(ws_file)
    targets = list(workspace[args.arm])
    if args.set:
        try:
            for j, v in parse_set(args.set).items():
                targets[j - 1] = v
        except ValueError as e:
            print(f"[FAIL] --set 解析失败：{e}")
            return 1

    direct = any((args.go, args.axis, args.zero, args.status))
    interactive = not direct
    iface, _ = T._default_iface()
    channel = args.channel or CHANNEL_DEFAULT[args.arm]

    print("=" * 66)
    print(f"PiPER-X 工作位置到位程序  臂={args.arm}  channel={channel}  "
          f"interface={args.interface or iface}")
    print("=" * 66)
    print("  启动不发任何运动指令；上使能后 6 轴带电保持当前位置。")
    print("  请确认周围空旷、支架稳固，手不要放在关节运动范围内。")

    ok_link, link_msg = check_can_link(channel)
    if link_msg:
        print(("  [WARN] " if ok_link else "[FAIL] ") + link_msg)
    if not ok_link:
        return 1

    sdk = T.load_sdk(SimpleNamespace(sdk_dir=args.sdk_dir))
    if sdk is None:
        return 1
    try:
        piper = T.connect(SimpleNamespace(channel=channel,
                                          interface=args.interface or iface,
                                          bitrate=args.bitrate,
                                          sdk_dir=args.sdk_dir), sdk)
    except Exception as e:
        print(f"[FAIL] 连接失败：{type(e).__name__}: {e}")
        print("  排查：退出松灵上位机；确认 CAN 接口名（板端用 can_arm1 / can_arm2）")
        return 1

    mv = Mover(piper, T, speed=args.speed, tol=args.tol,
               timeout=args.timeout or TIMEOUT_DIRECT_S,
               limit_policy=args.limit_policy or "allow",
               dry_run=args.dry_run, channel=channel)

    def precheck(indices):
        """目标越限位：交互模式逐轴询问；返回 False 表示用户拒绝、取消动作。"""
        for j in indices:
            idx = j - 1
            if not mv.out_of_limit(idx, targets[idx]):
                continue
            lo, hi = mv.limits[idx]
            print(f"  [WARN] 轴{idx + 1} 目标 {targets[idx]:.2f}° 超出 SDK 命令限位 "
                  f"[{lo:.0f}°, {hi:.0f}°]")
            if mv.limit_policy in ("clamp", "allow") or idx in mv.over_limit_ok:
                print("  [NOTE] 不限位，继续发送（要拒绝/钳位请用 --limit-policy refuse/clamp）")
                continue
            if not interactive:
                print("  [FAIL] 命令行模式拒绝；确认要发请加 --limit-policy allow，或用 --set 改目标")
                return False
            if confirm("  仍按该目标发送？", args.yes):
                mv.over_limit_ok.add(idx)
            else:
                return False
        return True

    ret = 0
    try:
        time.sleep(1.0)                      # 先被动收一帧基线反馈
        print("  当前基线（目标 = 工作位置 / 初始工作坐标）：")
        print_status(mv, targets)

        if direct:
            if args.status:
                return 0
            if not mv.enabled():
                if not args.enable:
                    print("[FAIL] 未上使能：加 --enable，或先用交互模式按 e")
                    return 1
                if not T.do_enable(piper):
                    return 1
            try:
                if args.axis:
                    if not precheck([args.axis]):
                        return 1
                    ok = mv.move_axis(args.axis - 1, targets[args.axis - 1])
                elif args.go:
                    if not precheck(range(1, 7)):
                        return 1
                    ok = mv.go_direct(targets)
                else:
                    if mv.dry_run:
                        print("  [DRY-RUN] 将调用原版 SDK 回零：六轴目标全 0 + 夹爪回 0（速度 30%）")
                        ok = True
                    else:
                        ok = sdk_go_zero(T, piper)
            except ValueError as e:
                print(f"[FAIL] {e}")
                return 1
            print_status(mv, targets)
            if not ok:
                print("[WARN] 动作未完成，请目视检查机械臂位置")
                ret = 2
            return ret

        print()
        print("-" * 66)
        print("e 上使能 | d 下失能 | s 状态 | g 去工作位置(一次直发) | a 同 g")
        print("1~6 单轴去工作位置目标 | t 逐轴键盘设定 | t3 33 直接设轴3 | z 回零(SDK原版)")
        print("w 存 workspace.json | l 重载 | q 退出（自动失能） | Ctrl+C 立即失能")
        print("-" * 66)
        while True:
            try:
                line = input("[工作位置] > ").strip()
            except (KeyboardInterrupt, EOFError):
                print()
                print("[EXIT] 收到 Ctrl+C / EOF，立即失能")
                break
            cmd = line.lower()
            try:
                if cmd in ("q", "quit", "exit", "退出"):
                    break
                if cmd == "e":
                    T.do_enable(piper)
                    continue
                if cmd == "d":
                    T.do_disable(piper)
                    continue
                if cmd in ("s", "status"):
                    print_status(mv, targets)
                    continue
                if cmd == "w":
                    workspace[args.arm] = list(targets)
                    save_workspace(workspace, ws_file)
                    continue
                if cmd == "l":
                    workspace = load_workspace(ws_file)
                    targets[:] = workspace[args.arm]
                    print(f"[OK] 已重载 {ws_file}")
                    print_status(mv, targets)
                    continue
                if cmd.startswith("t"):
                    rest = line[1:].strip()
                    if not rest:
                        print("  逐轴输入目标角度，直接回车=保持不变：")
                        for i in range(6):
                            lo, hi = mv.limits[i]
                            raw = input(f"    轴{i + 1} 目标 [{targets[i]:.2f}°] "
                                        f"限位[{lo:.0f},{hi:.0f}] > ").strip()
                            if not raw:
                                continue
                            try:
                                targets[i] = float(raw)
                            except ValueError:
                                print("    （不是数字，保持不变）")
                        print("  目标已更新：")
                        print_status(mv, targets)
                        continue
                    parts = rest.replace(",", " ").split()
                    if not parts[0].isdigit() or not 1 <= int(parts[0]) <= 6 or len(parts) < 2:
                        print("  用法：t3 33  /  t3 -26  /  t3 33.5  /  t（逐轴输入）")
                        continue
                    j = int(parts[0])
                    try:
                        targets[j - 1] = float(parts[1])
                    except ValueError:
                        print("  角度必须是数字")
                        continue
                    print(f"  轴{j} 目标 -> {targets[j - 1]:.2f}°")
                    continue
                if cmd == "z":
                    if not mv.enabled():
                        print("  [SKIP] 未上使能，请先按 e")
                        continue
                    print("  原版 SDK 回零：ModeCtrl(CAN/MOVEJ/30%) -> 六轴目标全 0")
                    print("               + 夹爪回 0 -> 等到位反馈（最多 15s）。")
                    if confirm("  回零（SDK 原版：六轴到 0，夹爪也回 0，速度 30%）？",
                               args.yes):
                        if mv.dry_run:
                            print("  [DRY-RUN] 不发任何指令")
                        else:
                            if not sdk_go_zero(T, piper):
                                print("  [WARN] 回零未确认到位，请目视检查机械臂位置")
                        print_status(mv, targets)
                    else:
                        print("  已取消")
                    continue
                if cmd in ("g", "a"):
                    if not mv.enabled():
                        print("  [SKIP] 未上使能，请先按 e")
                        continue
                    angles = mv.feedback()
                    if angles is None:
                        print("  [FAIL] 读不到关节反馈")
                        continue
                    print("  计划：")
                    for i in range(6):
                        print(fmt_row(i, angles[i], targets[i], mv.limits[i]))
                    print(f"  模式=一次直发（六轴同时，不逐轴、不分段、不动夹爪）  "
                          f"速度={mv.speed}%")
                    if not precheck(range(1, 7)):
                        print("  已取消")
                        continue
                    if not confirm("  确认执行？", args.yes):
                        print("  已取消")
                        continue
                    ok = mv.go_direct(targets)
                    print_status(mv, targets)
                    if not ok:
                        print("  [WARN] 动作未完成，请目视检查机械臂位置")
                    else:
                        print("  [提示] 要跑其他程序：先按 q 退出本程序"
                              "（自动失能 + 释放 CAN），再启动下一个程序；")
                        print("         脚本里可用 --go --enable --yes 到位后自动退出。")
                    continue
                if cmd in ("1", "2", "3", "4", "5", "6"):
                    j = int(cmd)
                    if not mv.enabled():
                        print("  [SKIP] 未上使能，请先按 e")
                        continue
                    cur = mv.feedback()
                    if cur is None:
                        print("  [FAIL] 读不到关节反馈")
                        continue
                    print(fmt_row(j - 1, cur[j - 1], targets[j - 1], mv.limits[j - 1]))
                    if not precheck([j]):
                        print("  已取消")
                        continue
                    if not confirm(f"  确认让轴{j} 去 {targets[j - 1]:.2f}°？", args.yes):
                        print("  已取消")
                        continue
                    if not mv.move_axis(j - 1, targets[j - 1]):
                        print("  [WARN] 动作未完成，请目视检查机械臂位置")
                    continue
                print("  （未知输入：e/d/s/g/a/1~6/t/t3 33/z/w/l/q）")
            except ValueError as e:
                print(f"  [FAIL] {e}")
    finally:
        if mv.enabled() and args.keep_enabled:
            print("[EXIT] --keep-enabled：机械臂保持使能（下一个程序需自行失能/使能）")
        elif mv.enabled():
            print("[EXIT] 退出前仍处于使能状态，自动发送失能指令 ...")
            try:
                T.do_disable(piper)
            except Exception as e:
                print(f"  [WARN] 自动失能异常：{e}")
        try:
            if hasattr(piper, "DisconnectPort"):
                piper.DisconnectPort()
                print("  DisconnectPort() 已调用")
        except Exception:
            pass
        print(f"  [OK] CAN({channel}) 已释放，"
              + ("机械臂仍使能（--keep-enabled）。" if args.keep_enabled
                 else "机械臂已失能。")
              + "现在可以运行其他程序。")
        print("结束。")
    return ret


if __name__ == "__main__":
    sys.exit(main())

