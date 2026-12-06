#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""双机械臂 + 灵巧手 全流程一键执行（v2，独立于 arm_console.py 的固定流程程序）。

v1 实测暴露的三个问题，v2 全部修掉：
  1) v1 用 EmergencyStop(0x01) 做「普通步骤失败」的收尾 —— 固件语义是**快速急停**：
     电机立刻掉力、ctrl_mode 回待机、使能位却仍是 111111，于是两臂当场下坠。
     v2：**普通失败绝不再发急停**，改为「停发 + 保持使能 + 低速保位」，退出码 2。
     只有 Ctrl+C 才走硬急停。
  2) v1 的灵巧手回零判定（四关节 1.5° 容差）一失手就判整步失败，连带摔了两条臂。
     v2：灵巧手步骤允许重试 1 次，且失败只做软停，物理上不可能危及机械臂。
  3) v1 回零用 SDK 原版 do_go_zero：一次性下发、不重试，且会把夹爪一并打到 0（闭合）。
     v2：回零 = 每轮「ModeCtrl + 0.5 s 连发 + 等到位」，最多 N 轮；**不动夹爪**。
     回零顺序强制**臂1 先 → 臂2 后**（反之两臂中途会碰撞）。
  4) v1 采信 hand_nudge 自带的 1.5° 硬判据做灵巧手结论 —— 实测手指1 机械零位 2°、
     常被相邻手指顶住只到 4.0°（偏差 +2.00°，无故障码），于是「回零」永远判 FAIL。
     v2：**自己按实测角度 + 故障码判定**，容差默认 3°（--hand-tol 可调），
     未达标关节再用绝对值补发一次。
  5) 灵巧手「占位」是增量动作，若上电姿态不确定，多次运行会把角度越叠越高（顶到邻指）。
     v2.2：**两臂回零之后立刻对灵巧手清错 + 回初始位**（指1 2° / 指2·3 0° / 旋转 20°），
     让占位与夹爪一样从确定零点出发。

固定流程（12 步，只有标注「同时」的步骤并发）：
   1  两臂同时上使能
   2  臂1 回 0 位（低速多轮，不动夹爪）      ← 必须先回臂1
   3  臂2 回 0 位                            ← 臂1 到位后才回臂2，否则中途碰撞
   4  夹爪张到 50 mm（初始行程：出发时必须是张开的，不能闭合）
   5  灵巧手清错 + 回初始位（占位的确定起点，避免角度叠加顶指）
   6  臂2 去工作坐标（等到位）
   7  灵巧手占位序列（①指1→40° ②指2·3→40° ③旋转→60° ④指1→40° ⑤指2·3→40°
      ⑥保持 1s ⑦三指回 40°；绝对角度、分段推进，装在臂2末端）
   8  臂1 去工作坐标（等到位）
   9  夹爪夹紧到 2 mm（臂1）
  10  灵巧手回零 + 夹爪复位到 50 mm（同时）
  11  臂1 回 0 位（先回臂1）
  12  臂2 回 0 位

调试日志：不打印流水账，**只在某一步失败时**输出该步相关设备的错误码块（[DIAG]：
  arm_status / err_status / 逐关节 foc 标志 / 夹爪状态 / 灵巧手四关节故障码），
  同时全程写入 log/dual_arm_flow_<时间戳>.log（--no-log 关闭，--log-file 指定路径）。

Ctrl+C（任意时刻）：置 halt（逐帧拦截，不再下发任何运动指令）→ 两臂 EmergencyStop(0x01)
  刹停 → 灵巧手零力矩并清错 → 两臂下使能 → ResetPiper() 清错，退出码 130。
  注意：急停会让两臂**立即掉力下垂**（v1 事故就出在这一点上），急停前尽量让臂在低位。

用法（板端 RDK X5，仓库根 /root/piper_test）：
  cd /root/piper_test && rdk_x5/.venv/bin/python cli/arm/dual_arm_flow.py --dry-run
  cd /root/piper_test && rdk_x5/.venv/bin/python cli/arm/dual_arm_flow.py
  cd /root/piper_test && rdk_x5/.venv/bin/python cli/arm/dual_arm_flow.py --yes --speed 15
  cd /root/piper_test && rdk_x5/.venv/bin/python cli/arm/dual_arm_flow.py --home-speed 10 --home-rounds 4

前置：两臂必须处于「正常」状态；若 arm_status=0x01（急停态），先跑
      cli/arm/arm_recover.py 恢复，本程序启动体检时也会直接拒绝运行。
"""
from __future__ import annotations

import argparse
import math
import sys
import threading
import time
from pathlib import Path
from types import SimpleNamespace

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

import arm_console as AC  # noqa: E402  复用现成实现：Console / 灵巧手封装 / workspace

ARMS = AC.ARMS
CHANNEL_DEFAULT = AC.CHANNEL_DEFAULT

GRIP_OPEN_DEFAULT = 50.0        # 初始 / 复位行程（mm，0=闭合）
GRIP_CLAMP_DEFAULT = 2.0        # 夹紧行程（mm）
HAND_DF_DEFAULT = 8.0        # 三指默认增量（度）。原用 arm_console 的 10°，实测常把手指
                             # 顶到邻指/机械零位，触发 0x08 堵转；8° 留出余量（2026-12-06）
HAND_DR_DEFAULT = 4.0        # 旋转关节默认增量（度）。原 5° 同理下调
STAGE_GAP_DEFAULT = 0.5
HOME_SPEED_DEFAULT = 20         # 回零速度百分比（比 SDK 原版 30% 更慢，避免大角度甩动）
HOME_ROUNDS_DEFAULT = 4         # 回零最多重发几轮
HOME_TIMEOUT_DEFAULT = 20.0     # 单轮等到位上限（秒）
HAND_TOL_DEFAULT = 3.0          # 灵巧手到位判定容差（°）
HOME_STEP_DEFAULT = 8.0         # 灵巧手回零单步最大角度（°），同 hand_nudge.HOME_STEP
HAND_MAX_CURRENT_DEFAULT = 420  # 三指最大输出电流（mA，全局设置 0x65，范围 200~500，固件默认 250）
                                 # 说明书 6.3.3：堵转保护电流默认 200 mA，裕量只有 50 mA，
                                 # 手指1 腱绳预紧摩擦最大，最容易误报 0x08
HAND_NUDGE_RETRIES_DEFAULT = 1   # 占位异常时「回零 → 重新占位」的重试次数
HAND_STALL_COOLDOWN_DEFAULT = 0.5  # 堵转后重新下发前的冷却（秒）。
                                  # 原 3.0 s（说明书 4.7 上限）。probe13 时序矩阵实测：
                                  # 只 clear ✔ / clear+0.5s ✔ / clear+3s ✔ / 不清错只等 3s ✘
                                  # → 唯一必要动作是 clear_error()，3 s 冷却是纯浪费。

# ---- 三指「灵敏度」软停模型 ------------------------------------------------------
# 移植自 jim-hand-test/self_written/hand/bagging_console/hand_control.py 的
# ProbeController（L875-1047）与 Hand.recover（L531-650），2026-12-06。
# 这台 021S **没有触觉/压力传感器**（safety.py 里法向力标注「无传感器，仅参考」），
# 所以全部判据只用 SDK 已有的 角度 / 电流 / 速度 / 故障码，不读任何触觉寄存器。
HAND_SENSITIVITY_DEFAULT = 6      # 灵敏度 1(钝)~10(灵)。jim 默认 2(钝)；按「老是堵转」上调
HAND_CUR_RATIO_DEFAULT = 0.75     # 电流达阈值 = ratio_eff × 限流基准
HAND_CUR_TREND_DEFAULT = 35.0     # 电流上升阈值（mA）
HAND_VEL_CONFIRM_DEFAULT = 2.0    # 速度确认阈值（°/s，仅辅助，绝不单独触发软停）
HAND_CUR_CAP_DEFAULT = 200        # 限流基准上限（mA）。说明书 6.3.3：堵转保护电流固定 200 mA
                                  # 且**只读**（SDK/全局设置表都没有写接口），软停必须先于它触发，
                                  # 所以基准取 min(0x65 最大输出电流, 本值)
HAND_WARMUP_DEFAULT = 0.3         # 每次下发后的软停静默期（秒），滤启动电流尖峰
HAND_SOFT_FIDS = (1, 2, 3)        # 只对三指做软停；旋转关节(4)不参与

# ---- 占位序列（v2.4，2026-12-07）------------------------------------------------
# 占位不再是「三指各 +8°」的增量动作，而是**绝对角度**的分阶段序列：
#   ① 手指1 → A   ② 手指2+3 同时 → A   ③ 旋转关节 → R
#   ④ 手指1 → B   ⑤ 手指2+3 同时 → B   ⑥ 保持 hold   ⑦ 手指1+2+3 全回 A
# STEP 5 已把姿态归到 HOME_POSE（指1 2° / 指2·3 0° / 旋转 20°），起点确定，
# 所以可以直接下发绝对角度；每个阶段内部仍按 --hand-place-step 分段推进，
# 避免一次性拉 38° 顶进固件 200 mA 堵转保护（0x08）。
HAND_PLACE_A_DEFAULT = 40.0        # 三指第一档角度（度）
HAND_PLACE_B_DEFAULT = 40.0        # 三指第二档角度（度，原 45° 夹紧档实测不可达）
HAND_PLACE_ROT_DEFAULT = 46.0      # 旋转关节目标（度，原 60° 实测稳定撞停在 47°）
HAND_PLACE_HOLD_DEFAULT = 1.0      # 第二档到位后保持（秒）
HAND_PLACE_STEP_DEFAULT = 8.0      # 占位单步最大角度（度），同回零的 --hand-step
DEG_UNIT = 1000.0

# ---- 软限位（移植 jim-hand-test/self_written/hand/bagging_console/safety.py）----
# 硬限（MIN_DEG/MAX_DEG）已在 control_fingers.DEFAULT_MIN/DEFAULT_MAX 里；
# 这里是 jim 的**建议安全窗口** REC_DEG：占位目标落在窗口外时夹回窗口并告警。
# 注意：回零目标（手指1 2.0°、手指2/3 0.0°、旋转 20°）本身就在窗口外，
# 所以 home 只用硬限夹紧，绝不套建议窗口（否则手指1 永远回不到 2.0°）。
HAND_REC_MIN = {1: 10.0, 2: 10.0, 3: 10.0, 4: 15.0}
HAND_REC_MAX = {1: 60.0, 2: 60.0, 3: 60.0, 4: 90.0}
HAND_NORESP_RETRIES_DEFAULT = 3   # 「指令无响应（err=0）」时清错重发同一段的最大次数
# 回零时先把三指张到这个角度，给旋转关节让出回转空间。
# 2026-12-07 实测：三指收拢（<10°）时旋转关节被机械挡住，46°→20° 四轮 + 三次补正
# 全部无响应（err=0、电流 0 mA）；restore_home.py 用「先张到 40° 再转」一次成功。
HAND_HOME_OPEN_DEFAULT = 40.0
# 分段下发时「已软停」也不能 0.00s 连发：2026-12-07 03:00 实测（400 mA）
# 手指1 回零 5 轮 31.6/24.2/16.8/9.4/2.0 每轮 used=0.00s，指令在几毫秒内连发，
# 手指还在高速运动就被下一条绝对值目标拽住 → 过流 0x08 → 停在 9.00°。
HAND_ROUND_MIN_GAP_DEFAULT = 0.15   # 每轮最少等这么久再发下一段（秒）
# 目标 = 机械零位（mindeg）时顶止点必然过流报 0x08：实测手指1 零力矩自然位 3.00°，
# 离止点 2.0° 只差 1°，属正常过载，不该判异常（否则整段回零/占位被掐断）。
HAND_STOP_SLACK = 3.0               # 目标==mindeg 时，实测 <= mindeg+3° 视为已顶到止点


# ---------------------------------------------------------------------------
# 全程日志（同一份输出同时进终端和文件，方便事后查错）
# ---------------------------------------------------------------------------
class Tee:
    def __init__(self, path):
        self.f = open(path, "a", encoding="utf-8")
        self.stdout = sys.stdout

    def write(self, s):
        self.stdout.write(s)
        self.f.write(s)
        self.f.flush()

    def flush(self):
        self.stdout.flush()
        self.f.flush()

    def close(self):
        try:
            self.f.close()
        except Exception:  # noqa: BLE001
            pass


# ---------------------------------------------------------------------------
# 可中断的臂控制台
# ---------------------------------------------------------------------------
class FlowArm(AC.Console):
    """arm_console.Console + halt 逐帧检查 + 多轮回零 + 低速保位。"""

    def __init__(self, *a, halt=None, **kw):
        super().__init__(*a, **kw)
        self.halt = halt if halt is not None else threading.Event()

    # ---- 基础 ----
    def halted(self) -> bool:
        return self.halt.is_set()

    def status_tuple(self):
        try:
            st = self.piper.GetArmStatus().arm_status
            return int(st.arm_status), int(st.ctrl_mode), int(st.motion_status)
        except Exception:  # noqa: BLE001
            return -1, -1, -1

    def in_estop(self) -> bool:
        return self.status_tuple()[0] == 0x01

    def status_brief(self) -> str:
        a, cm, ms = self.status_tuple()
        name = {0: "正常", 1: "急停", 2: "无解", 4: "目标超限", 5: "关节通信异常",
                6: "刹车未松开", 7: "碰撞", 9: "关节状态异常"}.get(a, "未知")
        return f"arm_status={a if a >= 0 else '?'}[{name}] ctrl_mode={cm} motion={ms}"

    # ---- 发送 ----
    def send(self, targets) -> bool:
        if self.halted():
            self.log(f"  [{self.arm}] [HALT] 已急停，丢弃本次运动指令")
            return False
        joints = [round(x * DEG_UNIT) for x in targets]
        self.piper.ModeCtrl(0x01, 0x01, self.speed, 0x00)
        time.sleep(0.05)
        t0 = time.monotonic()
        failed = False
        while time.monotonic() - t0 < AC.BURST_S:
            if self.halted():
                self.log(f"  [{self.arm}] [HALT] 连发中断（急停）")
                return False
            if self.piper.JointCtrl(*joints) is False:
                failed = True
            time.sleep(0.02)
        if failed:
            self.log(f"  [{self.arm}] [ABORT] JointCtrl 发送失败（CAN 未 up / 未上电）")
            return False
        return True

    def wait_arrive(self, check_idx, targets, timeout=None) -> bool:
        timeout = timeout or AC.MOVE_TIMEOUT_S
        time.sleep(0.25)
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            if self.halted():
                return False
            now = self.feedback()
            if (now is not None and self.motion_status() == 0x00
                    and all(abs(now[i] - targets[i]) <= self.tol for i in check_idx)):
                return True
            time.sleep(0.05)
        return False

    def grip_send(self, val_mm, effort=None, set_zero=0x00) -> bool:
        if self.halted():
            self.log(f"  [{self.arm}] [HALT] 已急停，丢弃夹爪指令")
            return False
        if self.dry_run:
            print(f"  [DRY-RUN] [{self.arm}] GripperCtrl({round(val_mm * 1000)}, "
                  f"{effort or self.grip_effort}, 0x01)")
            return True
        angle = round(val_mm * 1000)
        effort = int(effort if effort is not None else self.grip_effort)
        if not 0 <= effort <= 5000:
            print("  [FAIL] 夹爪力矩范围 0~5000（0.001N·m，即 0~5N·m）")
            return False
        for _ in range(5):
            if self.halted():
                self.log(f"  [{self.arm}] [HALT] 夹爪连发中断（急停）")
                return False
            if self.piper.GripperCtrl(angle, effort, 0x01, set_zero) is False:
                print("  [ABORT] GripperCtrl 发送失败（CAN 未 up / 未上电）")
                return False
            time.sleep(0.02)
        time.sleep(0.2)
        g = self.grip_feedback()
        if g:
            print(f"  [{self.arm}] [OK] 夹爪目标 {val_mm:.1f} mm 已发出，"
                  f"反馈行程 {g[0]:.1f} mm 状态码 0x{g[2]:02X}")
        else:
            print(f"  [{self.arm}] [OK] 夹爪目标 {val_mm:.1f} mm 已发出（暂无反馈）")
        return True

    # ---- 回零（多轮，不动夹爪）----
    def home_multi(self, rounds=HOME_ROUNDS_DEFAULT, speed=HOME_SPEED_DEFAULT,
                   timeout=HOME_TIMEOUT_DEFAULT, tol=0.5) -> bool:
        if self.dry_run:
            self.log(f"  [{self.arm}] [DRY-RUN] 多轮回零（最多 {rounds} 轮，{speed}%，不动夹爪）")
            return True
        for rnd in range(1, rounds + 1):
            if self.halted():
                return False
            self.piper.ModeCtrl(0x01, 0x01, speed, 0x00)     # 每轮都重发，否则固件不吃
            time.sleep(0.05)
            t0 = time.monotonic()
            while time.monotonic() - t0 < AC.BURST_S:
                if self.halted():
                    return False
                self.piper.JointCtrl(0, 0, 0, 0, 0, 0)
                time.sleep(0.02)
            t1 = time.monotonic()
            while time.monotonic() - t1 < timeout:
                if self.halted():
                    return False
                now = self.feedback()
                if (now is not None and self.motion_status() == 0x00
                        and all(abs(v) <= tol for v in now)):
                    self.log(f"  [{self.arm}] [OK] 已回零（{rnd} 轮，{time.monotonic() - t0:.1f}s）："
                             + " ".join(f"{v:+.2f}" for v in now))
                    return True
                time.sleep(0.1)
            now = self.feedback()
            self.log(f"  [{self.arm}] 第 {rnd}/{rounds} 轮未到位："
                     + (" ".join(f"{v:+7.2f}" for v in now) if now else "无反馈")
                     + f"  {self.status_brief()}")
        return False

    # ---- 低速保位（普通失败收尾用，替代急停）----
    def hold_now(self, speed=10) -> bool:
        now = self.feedback()
        if now is None:
            self.log(f"  [{self.arm}] [WARN] 读不到角度，无法保位")
            return False
        joints = [round(v * DEG_UNIT) for v in now]
        try:
            self.piper.ModeCtrl(0x01, 0x01, speed, 0x00)
            time.sleep(0.05)
            t0 = time.monotonic()
            while time.monotonic() - t0 < 0.3:
                self.piper.JointCtrl(*joints)
                time.sleep(0.02)
            self.log(f"  [{self.arm}] [HOLD] 已低速保位在 "
                     + " ".join(f"{v:+.2f}" for v in now) + "（保持使能，未急停、未失能）")
            return True
        except Exception as exc:  # noqa: BLE001
            self.log(f"  [{self.arm}] [WARN] 保位失败：{exc}")
            return False


# ---------------------------------------------------------------------------
# 流程编排
# ---------------------------------------------------------------------------
class Flow:
    def __init__(self, args, T, arms):
        self.args = args
        self.T = T
        self.arms = arms
        self.halt = next(iter(arms.values())).halt if arms else threading.Event()
        self.hand_lock = threading.Lock()
        self.idx = 0
        self.total = 12
        self.records = []
        # 灵巧手软停 / 故障码残留状态（jim-hand-test 的 _err_cleared 同款）
        self._hand_err_cleared = {}        # fid -> 0x08 是否属于 SDK 缓存残留
        self._hand_cur_hist = {}           # fid -> 最近 10 个电流样本
        self._hand_samples = {}            # fid -> 本次下发后的样本数
        self._hand_last_deg = {}           # fid -> 上一次读到的角度
        self._hand_still_since = {}        # fid -> 读数开始静止的时刻
        self._hand_send_at = {}            # fid -> 最近一次下发时刻
        self._hand_start_deg = {}          # fid -> 本次下发前的角度
        self._hand_softstopped = {}        # fid -> 软停原因（真软停：故障码/电流达阈值）
        self._hand_noresp = {}             # fid -> 指令无响应原因（err=0 且电流无证据）
        self._hand_stalled = set()         # 物理卡滞名单（不再重发）
        self._hand_engaged = False
        self._hand_soft_logged = False

    @staticmethod
    def log(msg=""):
        print(msg, flush=True)

    def stage(self, title):
        self.idx += 1
        self.log("")
        self.log("=" * 74)
        self.log(f"[STEP {self.idx}/{self.total}] {title}")
        self.log("=" * 74)

    def gap(self):
        if self.args.gap > 0:
            time.sleep(self.args.gap)

    # ---- 失败诊断：只在该步失败时打印该步设备的错误码，不做流水账 ----
    def diag_arm(self, c, tag):
        self.log(f"  [DIAG] {tag} · {c.arm}（channel={c.channel}）")
        try:
            a, cm, ms = c.status_tuple()
            name = {0: "正常", 1: "急停", 2: "无解", 3: "奇异点", 4: "目标超限",
                    5: "关节通信异常", 6: "关节刹车未松开", 7: "碰撞", 8: "示教超速",
                    9: "关节状态异常", 10: "其他异常"}.get(a, "未知")
            en = self.T.joint_enable_list(c.piper)
            self.log(f"    arm_status={a:#04x}[{name}] ctrl_mode={cm} motion_status={ms} "
                     f"使能位=" + ("".join("1" if x else "0" for x in en) if en else "读不到"))
            now = c.feedback()
            self.log("    角度=" + (" ".join(f"{v:+.2f}" for v in now) if now else "读不到"))
        except Exception as exc:  # noqa: BLE001
            self.log(f"    (状态帧读取异常: {type(exc).__name__}: {exc})")
        try:
            es = c.piper.GetArmStatus().arm_status.err_status
            lim = [f"J{i}" for i in range(1, 7) if getattr(es, f"joint_{i}_angle_limit", False)]
            com = [f"J{i}" for i in range(1, 7)
                   if getattr(es, f"communication_status_joint_{i}", False)]
            self.log(f"    err_status: 角度超限={lim or '无'}  关节通信异常={com or '无'}")
        except Exception as exc:  # noqa: BLE001
            self.log(f"    (err_status 读取异常: {type(exc).__name__}: {exc})")
        try:
            lo = c.piper.GetArmLowSpdInfoMsgs()
            for i in range(1, 7):
                m = getattr(lo, f"motor_{i}", None)
                if m is None:
                    continue
                f = m.foc_status
                flags = [n for n, on in (
                    ("堵转", f.stall_status), ("碰撞", f.collision_status),
                    ("缺相/过流", f.driver_overcurrent), ("驱动过热", f.driver_overheating),
                    ("电机过热", f.motor_overheating), ("欠压", f.voltage_too_low),
                    ("驱动错误", f.driver_error_status)) if on]
                self.log(f"    J{i} {m.vol / 10:.1f}V 驱动{m.foc_temp}℃ 电机{m.motor_temp}℃ "
                         f"母线{m.bus_current} 使能={f.driver_enable_status} "
                         f"标志={','.join(flags) or '无'}")
        except Exception as exc:  # noqa: BLE001
            self.log(f"    (电机低速信息读取异常: {type(exc).__name__}: {exc})")
        try:
            g = c.grip_feedback()
            if g:
                self.log(f"    夹爪: 行程 {g[0]:.1f}mm 力矩 {g[1] / 1000:.2f}N·m 状态码 {g[2]:#04x}")
        except Exception:  # noqa: BLE001
            pass

    def diag_hand(self, tag):
        mod = AC._HAND.get("mod")
        cf = AC._HAND.get("cf")
        hand = AC._HAND.get("hand")
        if not (mod and cf and hand):
            self.log(f"  [DIAG] {tag} · 灵巧手：本步之前未打开（无手数据）")
            return
        self.log(f"  [DIAG] {tag} · 灵巧手 device={getattr(hand, 'dev', '?')} "
                 f"fw={getattr(hand, 'fw', '?')} 使能={getattr(hand, 'enabled', '?')} "
                 f"estopped={getattr(hand, 'estopped', '?')}")
        for fid in cf.FINGERS:
            try:
                s = hand.snap(fid)
                err = s.get("err") or 0
                tgt = hand.target.get(fid) if getattr(hand, "target", None) else None
                dec = getattr(cf, "decode_err", None) or getattr(mod, "decode_err", None)
                self.log(f"    {cf.NAME[fid]} 实测={s.get('deg')} 目标={tgt} "
                         f"电流={s.get('cur')}mA 温度={s.get('temp')}℃ 故障={err}"
                         + (f"（{dec(err)}）" if (err and dec) else ""))
            except Exception as exc:  # noqa: BLE001
                self.log(f"    {cf.NAME[fid]} 读取异常: {exc}")

    def dump_diag(self):
        self.log("")
        self.log("─" * 74)
        self.log(f"第 {self.idx} 步失败：只输出本步相关设备的错误码（正常步骤不打印）")
        self.log("─" * 74)
        self.diag_hand(f"STEP{self.idx}")
        for name, c in self.arms.items():
            self.diag_arm(c, f"STEP{self.idx}")
        self.log("─" * 74)

    def parallel(self, jobs):
        """jobs = [(标签, 无参函数)]，全部同时执行；全部为 True 才返回 True。"""
        results, errors = {}, {}

        def wrap(label, fn):
            try:
                results[label] = bool(fn())
            except BaseException as exc:  # noqa: BLE001
                errors[label] = exc

        threads = [threading.Thread(target=wrap, args=(lbl, fn), name=lbl, daemon=True)
                   for lbl, fn in jobs]
        for t in threads:
            t.start()
        for t in threads:
            while t.is_alive():
                t.join(0.05)          # 轮询 join：主线程能第一时间收到 Ctrl+C
        ok = True
        for lbl, _ in jobs:
            if lbl in errors:
                self.log(f"  [{lbl}] [FAIL] {type(errors[lbl]).__name__}: {errors[lbl]}")
                ok = False
            elif not results.get(lbl):
                ok = False
        return ok

    # ---- 单步动作 ----
    def arm_enable(self, c):
        if c.dry_run:
            self.log(f"  [{c.arm}] [DRY-RUN] do_enable()")
            return True
        if c.in_estop():
            self.log(f"  [{c.arm}] [FAIL] 处于急停态（arm_status=0x01），先跑 arm_recover.py")
            return False
        if c.enabled():
            self.log(f"  [{c.arm}] 已处于使能状态，跳过上使能")
            return True
        return bool(self.T.do_enable(c.piper))

    def arm_home(self, c):
        return bool(c.home_multi(rounds=self.args.home_rounds,
                                 speed=self.args.home_speed,
                                 tol=max(0.5, min(self.args.tol, 1.0))))

    def arm_go(self, c):
        return bool(c.move_all(c.targets, "工作位置"))

    def grip(self, c, mm, tag=""):
        self.log(f"  [{c.arm}] 夹爪{tag} -> {mm:.1f} mm")
        return bool(c.grip_send(mm))

    # ---- 灵巧手到位判定（不采信 hand_nudge 自带的 1.5° 硬判据）----
    # 判定分两层：pos_ok = 位置到位；clean = 故障码为 0。两者分开记，
    # 因为「手指1 停在 4°、离零位只差 2°、但故障码 8（堵转）没被固件清掉」
    # 这种状态物理上已经到位了，不该因为一个残留故障位把整条流程掐断。
    def hand_verify(self, targets, tol, tag, window=0.35):
        """返回 (verdict, detail)。

        必须采样、不能只读一次快照（2026-12-06 实测）：`hand.snap()` 直接取 SDK
        状态缓存，偶发**旧帧覆盖新帧**——move_to 内部刚读到「手指1 = 2.00° 到位」，
        紧接着读到的却是 14.00°，再读又变 8.00°，读数在倒着走。只用一次快照判定，
        会把已经到位的关节判成没到位，然后在补正循环里来回打转。
        这里在 window 秒内每 30 ms 读一轮四个关节，取**末 3 个样本的中位数**。
        窗口取 0.35 s：实测「下发→读数首次变化」约 182 ms，短于这个值就会读到旧帧。

        verdict: "ok"  全部到位且无故障
                 "pos" 位置全部到位，但有故障码残留（= 物理到位、状态未清）
                 "bad" 有关节位置没到位
        detail: [{"fid","want","deg","dev","err","pos_ok","clean","n"}, ...]
        """
        mod = AC._HAND.get("mod")
        cf = AC._HAND.get("cf")
        hand = AC._HAND.get("hand")
        if not (mod and cf and hand):
            self.log(f"  [灵巧手] [WARN] 无手的句柄，跳过{tag}校验")
            return "ok", []
        # 只校验本次下发涉及的关节：占位是分阶段序列，未参与的关节 want=None，
        # 若也参与判定会被恒判成「未到位」，进而误触发回零重来。
        fids = [f for f in cf.FINGERS if targets.get(f) is not None]
        samples = {fid: [] for fid in fids}
        t0 = time.monotonic()
        while time.monotonic() - t0 < window:
            for fid in fids:
                s = hand.snap(fid)
                if s.get("deg") is not None:
                    samples[fid].append(s)
            time.sleep(0.03)
        self.log(f"  [灵巧手] {tag}校验（容差 {tol:.1f}°，采样 {window:.1f}s，故障码 0 为干净）：")
        self.log("    %-8s %9s %9s %9s %6s %5s  %s" % ("关节", "目标°", "实测°", "偏差°", "故障", "样本", "判定"))
        detail = []
        for fid in fids:
            ss = samples[fid]
            want = targets.get(fid)
            if ss:
                tail = ss[-3:]
                degs = sorted(x["deg"] for x in tail)
                deg = degs[len(degs) // 2]          # 末 3 样本中位数，滤旧帧与抖动
                err_raw = ss[-1].get("err") or 0
                # 有效故障码：清错后 0x08 只是 SDK「最后一次错误事件」缓存残留，按已清处理
                err = self._hand_eff_err(fid, err_raw)
                n = len(ss)
            else:
                deg, err_raw, err, n = None, 0, 0, 0
            dev = None if (deg is None or want is None) else deg - want
            pos_ok = deg is not None and want is not None and abs(dev) <= tol
            clean = (err == 0)
            at_stop = False
            if (not pos_ok and deg is not None and want is not None
                    and (err_raw or 0) & 0x08):
                try:
                    stop_lo = float(hand.mindeg[fid])
                except Exception:  # noqa: BLE001
                    stop_lo = None
                # 目标就是机械零位（回零），且实测已经贴到止点附近 → 0x08 是「顶止点」
                # 的正常过载，不是卡滞，按到位处理（否则回零/占位整段被掐断）。
                if (stop_lo is not None
                        and abs(float(want) - stop_lo) <= 0.5
                        and float(deg) <= stop_lo + HAND_STOP_SLACK):
                    pos_ok = True
                    at_stop = True
            detail.append({"fid": fid, "want": want, "deg": deg, "dev": dev,
                           "err": err, "err_raw": err_raw,
                           "pos_ok": pos_ok, "clean": clean, "n": n,
                           "at_stop": at_stop})
            if at_stop:
                mark = "顶到机械零位止点（0x%02X 属正常过载）→ 按到位处理" % err_raw
            elif pos_ok and clean:
                mark = "✓"
            elif pos_ok:
                mark = "位置✓/故障残留 0x%02X（已清错，下条指令前会再清）" % err_raw
            else:
                mark = "⚠"
            self.log("    %-8s %9s %9s %9s %6s %5d  %s" % (
                cf.NAME[fid],
                "%.1f" % want if want is not None else "--",
                "%.2f" % deg if deg is not None else "--",
                "%+.2f" % dev if dev is not None else "--",
                err, n, mark))
        if all(d["pos_ok"] and d["clean"] for d in detail):
            return "ok", detail
        if all(d["pos_ok"] for d in detail):
            return "pos", detail
        return "bad", detail

    # ---- 灵巧手 I/O：并发下发 + 停滞检测（取代 move_to 的串行 settle）----
    # 2026-12-06 耗时分解（RDK X5 + USBCANFD-100U-mini）：
    #   snap() 读一次        0.2 ms   ← 读的是本地缓存，根本不是瓶颈
    #   下发一帧            10.7 ms
    #   下发→读数首次变化   182 ms   ← 超过 move_to 快路径的 0.12 s 门槛
    #   move_to 要真动      1.23 s   ← 必吃满 settle=1.2 s
    #   move_to 已在位      0.13 s
    # 所以「4 个关节串行 move_to = 4×1.2 s」全是白等。并发下发后统一轮询，
    # 只需一次动作时间（约 0.25 s）。判断卡死也不靠睡满，靠「读数连续 0.6 s 不变」。
    # 不开独立线程：读一次 0.2 ms，线程只会引入与 libdexhand 的竞态，没有收益。
    def _hand_send_targets(self, targets):
        """并发下发（四关节依次 _send，受 cmd_gap=80ms 约束），不等待到位。"""
        hand = AC._HAND["hand"]
        cf = AC._HAND["cf"]
        sent = []
        for fid in cf.FINGERS:
            want = targets.get(fid)
            if want is None:
                continue
            try:
                # ★ 每条位置指令前先清错 —— 这是手指1 整轮不动的根因。
                # jim hand_control.py L425-438 `_clear_if_needed` 就是这么做的，
                # 旧实现这里明确注释「不调 _clear_if_needed」，于是：
                #   probe12：0x08 锁存期间固件**静默忽略**所有位置指令；
                #   probe13：唯一必要动作就是 clear_error()，3 s 冷却/零力矩泄力都不需要；
                #   probe14：每条指令前清错 → 8/8 全部正常、零 0x08。
                # 指令被固件静默丢弃时流程只看到 err=0 + 读数不动 → 误判「物理卡滞」
                # → 整轮拉黑 → 用户日志里手指1 停在 9.00° 一动不动还报 OK。
                self._hand_clear_before_send(fid)
                if fid in HAND_SOFT_FIDS:
                    try:
                        self._hand_start_deg[fid] = hand.deg(fid)
                    except Exception:  # noqa: BLE001
                        self._hand_start_deg[fid] = None
                hand._send(fid, want)
                hand.target[fid] = want
                sent.append(fid)
                if fid in HAND_SOFT_FIDS:
                    # 每次下发重置软停采样：rise / 样本数 / 不跟随计时都从这一刻起算
                    self._hand_send_at[fid] = time.monotonic()
                    self._hand_cur_hist[fid] = []
                    self._hand_samples[fid] = 0
                    self._hand_last_deg[fid] = None
                    self._hand_still_since[fid] = None
            except Exception as exc:  # noqa: BLE001
                self.log(f"    ! {cf.NAME[fid]} 下发异常：{exc}")
        return sent

    def _hand_clear_before_send(self, fid):
        """每条位置指令前无条件清一次错（不睡 3 s，代价只有 cmd_gap 80 ms）。"""
        hand = AC._HAND.get("hand")
        cf = AC._HAND.get("cf")
        if hand is None or cf is None:
            return
        try:
            raw = int(hand.snap(fid).get("err") or 0)
        except Exception:  # noqa: BLE001
            raw = 0
        try:
            hand.clear_error(quiet=True)
        except Exception as exc:  # noqa: BLE001
            self.log(f"    ! {cf.NAME[fid]} 下发前清错失败：{exc}")
            return
        self._hand_err_cleared[fid] = bool(raw & 0x08)   # 仅作诊断记录，不再屏蔽判定
        if raw:
            self.log(f"    · {cf.NAME[fid]} 下发前清错（原故障码 0x{raw:02X}）")

    def _hand_reset_soft_fid(self, fid):
        """单个关节重新武装软停/无响应监测（重发同一段之前调用）。"""
        self._hand_softstopped.pop(fid, None)
        self._hand_noresp.pop(fid, None)
        self._hand_stalled.discard(fid)
        self._hand_cur_hist[fid] = []
        self._hand_samples[fid] = 0
        self._hand_last_deg[fid] = None
        self._hand_still_since[fid] = None
        self._hand_send_at[fid] = 0.0
        self._hand_start_deg[fid] = None

    def _hand_clamp(self, fid, deg, home=False):
        """软限位：硬限夹紧 + 建议安全窗口（jim safety.py clamp_degree / clamp_degree_rec）。

        home=True 只用硬限 —— 回零目标（指1 2.0° / 指2·3 0.0° / 旋转 20.0°）本身就在
        建议窗口外，套窗口会让手指1 永远回不到 2.0°。
        """
        hand = AC._HAND["hand"]
        cf = AC._HAND["cf"]
        raw = float(deg)
        lo, hi = float(hand.mindeg[fid]), float(hand.maxdeg[fid])
        deg = max(lo, min(hi, raw))
        if abs(deg - raw) > 1e-6:
            self.log(f"    · {cf.NAME[fid]} 目标 {raw:.1f}° 超出硬限位 "
                     f"[{lo:.1f}, {hi:.1f}]° → 夹到 {deg:.1f}°")
        if home or not getattr(self.args, "hand_soft_limit", True):
            return deg
        rlo, rhi = HAND_REC_MIN.get(fid), HAND_REC_MAX.get(fid)
        if rlo is None:
            return deg
        if deg < rlo or deg > rhi:
            c = max(rlo, min(rhi, deg))
            self.log(f"    · [软限] {cf.NAME[fid]} 目标 {deg:.1f}° 超出建议安全窗口 "
                     f"[{rlo:.0f}, {rhi:.0f}]° → 夹到 {c:.1f}°（--no-hand-soft-limit 可关闭）")
            deg = c
        return deg

    def _hand_run_round(self, rnd, tol, label, retries):
        """下发一轮分段目标；「指令无响应（err=0）」时清错重发**同一段**，最多 retries 次。

        jim `_staged_home`(hand_control.py L402-423) 是无条件全发四关节的，没有任何
        「本轮不再推进 / 提前结束」的拉黑逻辑。旧实现一软停就把关节整轮剔除，
        手指1 因此整轮拿不到任何指令。
        """
        cf = AC._HAND["cf"]
        attempt = 0
        while True:
            self._hand_send_targets(rnd)
            ok_w, _s, used = self._hand_wait(rnd, tol, timeout=1.5, stall=0.6)
            self.log("    %s%s %s（%.2fs%s）" % (
                label, "" if attempt == 0 else "·重发%d" % attempt,
                "、".join(f"{cf.NAME[f]} {v:.1f}°" for f, v in rnd.items()),
                used, "" if ok_w else "，未全到位"))
            if ok_w or attempt >= retries:
                return ok_w
            noresp = [f for f in rnd
                      if f in self._hand_noresp and f not in self._hand_softstopped]
            if not noresp:
                return ok_w
            attempt += 1
            self.log("      → %s 指令无响应（err=0、电流未达阈值），清错后重发同一段（%d/%d）" % (
                "、".join(cf.NAME[f] for f in noresp), attempt, retries))
            for f in noresp:
                self._hand_reset_soft_fid(f)

    def _hand_wait(self, targets, tol, timeout=1.8, stall=0.6):
        """轮询等到位。连续 2 次全在容差内即成功；读数连续 stall 秒不变即判停滞。

        返回 (ok, snap, 耗时)。不睡满 timeout：卡死的关节读数一动不动，
        stall 秒就能下结论。
        """
        hand = AC._HAND["hand"]
        cf = AC._HAND["cf"]
        t0 = time.monotonic()
        # 读数停滞窗口随灵敏度缩放（灵敏度越高越早下结论），但不短于调用方给的 stall
        hold = max(float(stall), self._hand_soft()["hold"])
        part = [f for f in cf.FINGERS if targets.get(f) is not None]
        last_key, key_since = None, t0
        streak = 0
        snap = {}
        while True:
            snap = {fid: hand.snap(fid) for fid in cf.FINGERS}
            self._hand_softstop_check(targets)      # 三指电流/上升/不跟随软停
            now = time.monotonic()
            allok = all(
                snap[fid].get("deg") is not None and targets.get(fid) is not None
                and abs(snap[fid]["deg"] - targets[fid]) <= tol
                for fid in cf.FINGERS if targets.get(fid) is not None
            )
            if allok:
                streak += 1
                if streak >= 2:          # 连判 2 次，滤掉偶发旧帧
                    return True, snap, now - t0
            else:
                streak = 0
            pending = [f for f in cf.FINGERS
                       if targets.get(f) is not None
                       and not (snap[f].get("deg") is not None
                                and abs(snap[f]["deg"] - targets[f]) <= tol)]
            if pending and all(f in self._hand_softstopped for f in pending):
                # 还没到位的手指全部已软停 → 再等也是白等，直接收（缩短流程）。
                # ★ 但必须至少等满一个最小间隔：否则分段下发会变成「几毫秒内连发
                #   24/32/40 三条绝对值目标」，手指还在高速运动就被下一条拽住 →
                #   过流 0x08 → 停在 9.00°（2026-12-07 03:00 实测，每轮 used=0.00s）。
                if now - t0 >= self._hand_round_gap():
                    return False, snap, now - t0
            key = tuple(None if snap[f].get("deg") is None else round(snap[f]["deg"], 1)
                        for f in part)
            if key != last_key:
                last_key, key_since = key, now
            elif now - key_since >= hold:
                return False, snap, now - t0
            if now - t0 >= timeout:
                return False, snap, now - t0
            time.sleep(0.02)

    def _hand_clear_until_clean(self, fids, max_wait=3.0, probe=0.35, rounds=2):
        """清错后**轮询原始故障码是否清零**，而不是死等 3 s（说明书 4.7 的 3 s 是上限）。

        实测清错是即时生效的，所以 probe 秒后还在报故障，只能是**持续性物理故障**
        （手指真被顶住），再等满 3 s 也一样。这一步曾让第 10 步白等 2×3 s。
        旧实现用 _hand_eff_err（把 0x08 当缓存残留屏蔽）判断，于是永远打印
        「故障码已清（0.00s）」——那正是假 OK 的来源之一。现在一律看**原始码**。
        """
        hand = AC._HAND["hand"]
        cf = AC._HAND["cf"]
        for _ in range(max(1, rounds)):
            try:
                self._hand_mark_cleared()
                hand.clear_error(quiet=True)
                self._hand_mark_cleared()
            except Exception as exc:  # noqa: BLE001
                self.log(f"    ! 清错失败：{exc}")
                return False
            t0 = time.monotonic()
            while time.monotonic() - t0 < probe:
                if all(int(hand.snap(f).get("err") or 0) == 0 for f in fids):
                    self.log(f"      故障码已清（{time.monotonic() - t0:.2f}s）")
                    return True
                time.sleep(0.02)
        still = [f for f in fids if int(hand.snap(f).get("err") or 0)]
        if still:
            self.log(f"      ! {'、'.join(cf.NAME[f] for f in still)} 清错 {rounds}×{probe:.2f}s 后仍报"
                     f"故障码（{'、'.join('0x%02X' % int(hand.snap(f).get('err') or 0) for f in still)}）"
                     f"→ 持续性物理故障，不再等 {max_wait:.0f}s 冷却期")
        return False

    def _hand_settle(self, targets, tol, tag, rounds=3):
        """下发目标后把「补正 + 清错」走完，返回 (verdict, detail)。

        补正必须用**绝对值**目标（move_to），不能把增量再加一遍——增量叠加
        会顶到邻指/机械限位，正是现场 0x08 的成因之一。

        「重发才动」是这台手的常态（2026-12-06 实测）：旋转关节停在 24°、目标 20°、
        故障码 0、电流 0 mA，单发一次纹丝不动，连发几轮才挣脱（挣脱那轮电流 125 mA）。
        跟机械臂回零要「每轮 ModeCtrl + 连发」同一类现象。

        但「物理卡死」必须早停：手指1 一旦 0x08 堵转，每次 move_to 内部自己要清错
        再等 3 s，外面清错又等 3 s，4 轮空转把第 10 步拉到 78 s。第 1 轮看到
        「0x08 且位置没动」就把它记进 stuck，之后不再重发——反正也推不动。
        """
        cf = AC._HAND["cf"]
        hand = AC._HAND["hand"]
        verdict, detail = self.hand_verify(targets, tol, tag)
        if verdict == "ok":
            return verdict, detail
        # 停滞关节：读数在 stall 窗口内一动不动，或 0x08 且位置没到。两种都说明
        # 「推不动」，重发没意义；同时作为 _hand_judge 判 warn 的依据（无故障码也算）。
        # 软停手指必须留在卡滞名单里：否则下面 live_bad 会把它重新下发，
        # 那正是「电流已到阈值还继续推」→ 0x08 堵转的成因。
        self._hand_stalled = set(self._hand_softstopped)
        if self._hand_softstopped:
            self.log("  [软停] 真软停（故障码/电流达阈值），不再补正重发：" + "、".join(
                f"{cf.NAME[f]}({r})" for f, r in sorted(self._hand_softstopped.items())))
        if self._hand_noresp:
            self.log("  [无响应] 指令被固件静默丢弃（err=0），继续清错重发：" + "、".join(
                f"{cf.NAME[f]}" for f in sorted(self._hand_noresp)))
        for rnd in range(1, max(1, rounds) + 1):
            # 每轮补正前再采一次：电流已顶到阈值的手指绝不能再被重发（那正是堵转成因）
            self._hand_softstop_check(targets)
            bad_pos = [d["fid"] for d in detail if not d["pos_ok"]]
            faulted = [d["fid"] for d in detail if not d["clean"]]
            if not bad_pos and not faulted:
                break
            live_bad = [f for f in bad_pos if f not in self._hand_stalled]
            live_fault = [f for f in faulted if f not in self._hand_stalled]
            if not live_bad and not live_fault:
                names = "、".join(cf.NAME[f] for f in sorted(set(bad_pos) | set(faulted)))
                self.log(f"  [补正] {names} 已确认物理卡滞（读数停滞 / 0x08），不再空转重发")
                break
            if live_fault:
                # 纯故障残留（位置都已到位）只清错一次：物理已到位，再刷目标没意义
                if not live_bad and rnd > 1:
                    break
                self.log(f"  [补正{rnd}] 清错（故障关节：{'、'.join(cf.NAME[f] for f in live_fault)}）")
                self._hand_clear_until_clean(live_fault)
            if live_bad:
                self.log(f"  [补正{rnd}] 清错 + 重发绝对值目标：{'、'.join(cf.NAME[f] for f in live_bad)}")
                sub = {f: targets.get(f) for f in live_bad}
                for f in live_bad:
                    self._hand_reset_soft_fid(f)
                self._hand_send_targets(sub)      # 内部已「每条指令前清错」
                ok_w, _snap, used = self._hand_wait(sub, max(tol, 2.5), timeout=1.5, stall=0.6)
                if ok_w:
                    self.log(f"      到位（{used:.2f}s）")
                else:
                    # 只有**真软停**（故障码 / 电流达阈值）才拉黑；err=0 的「无响应」
                    # 留给下一轮重发 —— 旧实现在这里无条件拉黑，正是手指1 再也不动的成因。
                    hard = [f for f in live_bad if f in self._hand_softstopped]
                    if hard:
                        self._hand_stalled |= set(hard)
                    self.log(f"      等 {used:.2f}s 未到位（不睡满）；"
                             f"真软停 {len(hard)} 个已记入卡滞名单，其余下一轮重发")
            verdict, detail = self.hand_verify(targets, tol, tag)
            if verdict == "ok":
                return verdict, detail
            for d in detail:
                if not d["pos_ok"] and d["fid"] in self._hand_softstopped:
                    self._hand_stalled.add(d["fid"])
        return verdict, detail

    def _hand_judge(self, verdict, detail, tag):
        """把 verdict 翻译成流程结论，受 --hand-stall-policy 控制。"""
        cf = AC._HAND["cf"]
        hand = AC._HAND["hand"]
        a = self.args
        if verdict == "ok":
            return True
        if verdict == "pos":
            names = "、".join(cf.NAME[d["fid"]] for d in detail if not d["clean"])
            self.log(f"  [WARN] {names} 位置已到位，但故障码未清（{tag}目的地已达成，"
                     "不阻塞后续步骤；故障码留给诊断块）")
            return True
        # verdict == "bad"
        bad = [d for d in detail if not d["pos_ok"]]
        names = "、".join(cf.NAME[d["fid"]] for d in bad)
        hard = [d["fid"] for d in bad
                if ((d.get("err_raw") or 0) & 0x08) or d["fid"] in self._hand_softstopped]
        noresp = [d["fid"] for d in bad if d["fid"] not in hard]
        if noresp:
            # 旧实现把「err=0 + 读数不动」也当成接触/机械卡滞，按 warn 继续 → 假 OK。
            # 实际上这是**指令被固件静默丢弃**（probe12），必须按异常处理：回零重来。
            self.log(f"  [FAIL] {'、'.join(cf.NAME[f] for f in noresp)} 清错+重发后仍无响应"
                     "（故障码 0、电流未达阈值）→ 不是接触/机械卡滞，按异常处理（回零重来）")
            return False
        if hard and a.hand_stall_policy == "warn":
            self.log(f"  [WARN] {names} 读数停滞/堵转且补正无效：判定为接触或机械卡滞，"
                     "不是指令失败 → 按 --hand-stall-policy warn 继续后续步骤")
            return True
        self.log(f"  [FAIL] {names} 未到位（停滞/堵转关节："
                 f"{'、'.join(cf.NAME[f] for f in hard) or '无'}）")
        return False

    # ---- 三指灵敏度软停（移植 jim-hand-test ProbeController）----
    def _hand_soft(self):
        """把「灵敏度 1~10」折算成有效阈值，公式与 jim hand_control.py L891-897 一致。

        softness   = 1.6 - 0.12*sens        10→0.40  6→0.88  2→1.36  1→1.48
        ratio_eff  = clamp(ratio + (5-sens)*0.03, 0.30, 0.95)
        trend_eff  = clamp(trend*softness, 5, 200)
        stall_v_eff= clamp(stall_v*(0.6+0.1*sens), 0.5, 10)
        hold       = max(0.35, 0.6*softness)   读数停滞 / 角度不跟随的判定窗口
        数值越大越灵敏 → 阈值越低 → 越早软停 → 越不容易顶到固件 200 mA 堵转保护。
        """
        a = self.args
        sens = max(1, min(10, int(getattr(a, "hand_sensitivity", HAND_SENSITIVITY_DEFAULT))))
        softness = 1.6 - 0.12 * sens
        ratio = float(getattr(a, "hand_cur_ratio", HAND_CUR_RATIO_DEFAULT))
        ratio_eff = max(0.30, min(0.95, ratio + (5 - sens) * 0.03))
        trend = float(getattr(a, "hand_cur_trend", HAND_CUR_TREND_DEFAULT))
        trend_eff = max(5.0, min(200.0, trend * softness))
        stall_v = float(getattr(a, "hand_vel_confirm", HAND_VEL_CONFIRM_DEFAULT))
        stall_v_eff = max(0.5, min(10.0, stall_v * (0.6 + 0.1 * sens)))
        return {"sens": sens, "softness": softness, "ratio": ratio_eff,
                "trend": trend_eff, "stall_v": stall_v_eff,
                "hold": max(0.35, 0.6 * softness),
                "warmup": max(0.0, float(getattr(a, "hand_warmup", HAND_WARMUP_DEFAULT)))}

    def _hand_round_gap(self):
        """分段下发两轮之间的最小间隔（秒）。"""
        return max(0.0, float(getattr(self.args, "hand_round_gap",
                                      HAND_ROUND_MIN_GAP_DEFAULT)))

    def _hand_reset_soft(self):
        """每次动作（占位 / 回零 / 恢复后重试）开始前清空软停与采样状态。"""
        self._hand_softstopped = {}
        self._hand_noresp = {}
        self._hand_stalled = set()
        for fid in HAND_SOFT_FIDS:
            self._hand_cur_hist[fid] = []
            self._hand_samples[fid] = 0
            self._hand_last_deg[fid] = None
            self._hand_still_since[fid] = None
            self._hand_send_at[fid] = 0.0
            self._hand_start_deg[fid] = None

    def _hand_eff_err(self, fid, raw):
        """有效故障码 = **原始**故障码，不再屏蔽 0x08。

        旧实现（同 jim hand_control.py L251-258）把「清错后仍读到的 0x08」当 SDK
        缓存残留屏蔽掉。实测这是错的：
          · probe12：0x08 锁存期间固件**静默忽略**所有位置指令；
          · 屏蔽后流程只看到 err=0 + 读数不动 → 判「物理卡滞」→ 整轮拉黑 → 假 OK；
          · 用户日志：手指1 全程停在 9.00°、故障码显示 0、流程仍报 OK。
        现在每条指令前都清错（_hand_send_targets），0x08 由 clear_error 真清，
        所以直接用原始码判定。_hand_err_cleared 只留作诊断记录。
        """
        return int(raw or 0)

    def _hand_mark_cleared(self):
        """下发 clear_error 前后调用：把当时带 0x08 的手指标记为「缓存残留」。"""
        hand = AC._HAND.get("hand")
        if hand is None:
            return
        for fid in (1, 2, 3, 4):
            try:
                raw = int(hand.snap(fid).get("err") or 0)
            except Exception:  # noqa: BLE001
                raw = 0
            if raw & 0x08:
                self._hand_err_cleared[fid] = True

    def _hand_limit(self, fid):
        """软停用的限流基准（mA）= min(0x65 读回, --hand-cur-cap)。"""
        cap = int(getattr(self.args, "hand_cur_cap", HAND_CUR_CAP_DEFAULT)
                  or HAND_CUR_CAP_DEFAULT)
        lim = None
        hand = AC._HAND.get("hand")
        if hand is not None:
            try:
                lim = hand.h.get_safe_current(hand.dev, fid)
            except Exception:  # noqa: BLE001
                lim = None
        if not lim or lim <= 0:
            lim = 250            # 0x65 读回是缓存查询，偶发 0/旧值，按固件默认兜底
        return float(min(int(lim), cap))

    def _hand_log_soft(self):
        """每次进程只打印一次三指软停阈值，方便和日志里的电流读数对照。"""
        if getattr(self, "_hand_soft_logged", False):
            return
        cf = AC._HAND.get("cf")
        hand = AC._HAND.get("hand")
        if cf is None or hand is None:
            return
        self._hand_soft_logged = True
        s = self._hand_soft()
        lims = {f: self._hand_limit(f) for f in HAND_SOFT_FIDS}
        cap = int(getattr(self.args, "hand_cur_cap", HAND_CUR_CAP_DEFAULT) or HAND_CUR_CAP_DEFAULT)
        self.log("  [灵巧手] 三指软停阈值（灵敏度 %d/10；本机 021S 无触觉/压力传感器，"
                 "判据只用 角度/电流/速度/故障码）：" % s["sens"])
        self.log("    电流达阈值：≥ %.0f%% × 限流基准 → %s" % (
            s["ratio"] * 100,
            "、".join("%s %.0f mA" % (cf.NAME[f], lims[f]) for f in HAND_SOFT_FIDS)))
        self.log("    电流上升：≥ %.0f mA 且 ≥ max(20, 25%%×基准) 且 |v| ≤ %.1f °/s"
                 "（速度仅辅助确认，绝不单独触发）" % (s["trend"], s["stall_v"] * 3))
        self.log("    角度不跟随：|目标-实际| > max(3°, 容差) 且读数静止 ≥ %.2f s；"
                 "读数停滞窗口 %.2f s；下发后静默 %.2f s" % (
                     s["hold"], s["hold"], s["warmup"]))
        self.log("    ★ 故障码 0 且电流无证据时判「指令无响应」→ 清错重发同一段（最多 %d 次），"
                 "不再判物理卡滞、不再整轮拉黑" % int(
                     getattr(self.args, "hand_noresp_retries", HAND_NORESP_RETRIES_DEFAULT)))
        on = getattr(self.args, "hand_soft_limit", True)
        self.log("    软限位：硬限 手指1 [%.1f, %.1f]° 手指2/3 [%.1f, %.1f]° 旋转 [%.1f, %.1f]°；"
                 "建议安全窗口 %s（三指 %.0f~%.0f°、旋转 %.0f~%.0f°，回零只用硬限）" % (
                     float(hand.mindeg[1]), float(hand.maxdeg[1]),
                     float(hand.mindeg[2]), float(hand.maxdeg[2]),
                     float(hand.mindeg[4]), float(hand.maxdeg[4]),
                     "已启用" if on else "已关闭",
                     HAND_REC_MIN[1], HAND_REC_MAX[1], HAND_REC_MIN[4], HAND_REC_MAX[4]))
        cur065 = int(getattr(self.args, "hand_max_current", 0) or 0)
        if cur065 > cap:
            self.log("    [WARN] 0x65 最大输出电流 %d mA 高于堵转保护电流 %d mA：软停仍按 "
                     "%d mA 基准判定（固件堵转保护电流只读、SDK 无写接口）" % (cur065, cap, cap))

    def _hand_softstop_check(self, targets):
        """采一轮样本并更新三指软停判定，返回本轮**新**触发软停的 {fid: reason}。

        规则同 jim hand_control.py L1005-1018（FIDS=1,2,3），但**真软停**与
        **指令无响应**必须分开（2026-12-07 修正）：

          真软停（进 _hand_softstopped，不再重发）：
            1) **原始**故障码 & (0x01|0x08)                     → 堵转/过载/电流异常
            2) cur ≥ ratio_eff × limit                          → 电流达阈值
            3) rise ≥ trend_eff 且 cur ≥ max(20, 0.25×limit) 且 |vel| ≤ stall_v_eff×3
               → 电流上升（速度只作辅助确认，读数常为 0，绝不单独触发）

          指令无响应（进 _hand_noresp，清错后重发同一段）：
            |目标-实际| > max(3°, 到位容差) 且读数静止 ≥ hold、样本 ≥6，
            **且故障码为 0、电流两条判据都没触发**。
            probe12：0x08 锁存期间固件静默忽略所有位置指令；probe13：唯一必要动作
            是 clear_error()。旧实现把这一类判成「疑似堵转」并整轮拉黑，
            手指1 因此再也拿不到指令（用户日志：全程停在 9.00°，流程仍报 OK）。

        软停 = 不再对这个手指重发目标（它已经顶到东西/电流到位），从而避免顶进堵转。
        """
        hand = AC._HAND.get("hand")
        cf = AC._HAND.get("cf")
        if hand is None or cf is None:
            return {}
        soft = self._hand_soft()
        now = time.monotonic()
        new = {}
        for fid in HAND_SOFT_FIDS:
            want = targets.get(fid)
            if want is None or fid in self._hand_softstopped:
                continue
            try:
                s = hand.snap(fid)
            except Exception:  # noqa: BLE001
                continue
            cur = float(s.get("cur") or 0.0)
            vel = float(s.get("vel") or 0.0)
            deg = s.get("deg")
            err = int(s.get("err") or 0)      # 原始故障码，不屏蔽 0x08
            hist = self._hand_cur_hist.setdefault(fid, [])
            hist.append(cur)
            if len(hist) > 10:
                hist.pop(0)
            self._hand_samples[fid] = self._hand_samples.get(fid, 0) + 1
            samples = self._hand_samples[fid]
            if now - self._hand_send_at.get(fid, 0.0) < soft["warmup"]:
                continue                      # 预热期只采样，不软停
            reason = ""
            # 读数静止计时：角度变化 > 0.05° 才算「还在动」
            still = 0.0
            if deg is not None:
                last = self._hand_last_deg.get(fid)
                if last is None or abs(float(deg) - float(last)) > 0.05:
                    self._hand_last_deg[fid] = float(deg)
                    self._hand_still_since[fid] = now
                still = now - (self._hand_still_since.get(fid) or now)
            soft_reason = ""
            noresp_reason = ""
            if err & (0x01 | 0x08):
                soft_reason = "故障码 0x%02X（堵转/过载或电流异常）" % err
            else:
                tol_f = max(3.0, float(getattr(self.args, "hand_tol", 3.0)))
                far = (deg is not None and samples >= 6 and still >= soft["hold"]
                       and abs(float(want) - float(deg)) > tol_f)
                if samples >= 4:
                    limit = self._hand_limit(fid)
                    rise = cur - min(hist) if hist else 0.0
                    if cur >= soft["ratio"] * limit:
                        soft_reason = ("电流达阈值 %.0f mA（≥ %.0f%% × %.0f mA）"
                                       % (cur, soft["ratio"] * 100, limit))
                    elif (len(hist) >= 4 and rise >= soft["trend"]
                          and cur >= max(20.0, 0.25 * limit)
                          and abs(vel) <= soft["stall_v"] * 3):
                        soft_reason = ("电流上升 +%.0f mA（≥ %.0f mA，|v|=%.1f °/s）"
                                       % (rise, soft["trend"], abs(vel)))
                if far and not soft_reason:
                    # ★ err=0 且电流毫无证据 → 这不是「顶到东西」，而是**指令被固件静默丢弃**
                    # （probe12/13/14）。旧实现在这里判「疑似堵转」并整轮拉黑，
                    # 手指1 因此再也拿不到指令。改为记「无响应」，由 _hand_run_round
                    # 清错后重发同一段。
                    noresp_reason = ("目标 %.1f° / 实际 %.1f°，读数已静止 %.2f s，"
                                     "故障码 0、电流 %.0f mA 未达阈值"
                                     % (float(want), float(deg), still, cur))
            if soft_reason:
                self._hand_softstopped[fid] = soft_reason
                self._hand_noresp.pop(fid, None)
                self._hand_stalled.add(fid)
                new[fid] = soft_reason
                self.log("  [软停] %s：%s" % (cf.NAME[fid], soft_reason))
            elif noresp_reason:
                first = fid not in self._hand_noresp
                self._hand_noresp[fid] = noresp_reason
                if first:
                    self.log("  [无响应] %s：%s → 清错后重发同一目标（不判物理卡滞）"
                             % (cf.NAME[fid], noresp_reason))
        return new

    # ---- 三指电流阈值（全局设置 0x65）----
    def _hand_apply_current(self):
        """把三根手指（1/2/3）的最大输出电流抬到 --hand-max-current。

        说明书 6.3.3：堵转保护电流默认 200 mA、最大输出电流默认 250 mA，裕量只有
        50 mA；手指1 机械零位 2°（腱绳预紧、摩擦最大）最容易顶到 200 mA 误报 0x08。
        SDK 里唯一可写的电流阈值就是 0x65（setSafeCurrent，范围 [200,500] mA）；
        堵转保护电流（舵机数据 0x11）在 SDK 与全局设置表里都没有写接口，只能抬这一项。
        旋转关节（4）不动。进程内只设一次（幂等）。
        """
        a = self.args
        want = int(getattr(a, "hand_max_current", 0) or 0)
        if want <= 0 or getattr(self, "_hand_current_done", False):
            return
        cf = AC._HAND.get("cf")
        hand = AC._HAND.get("hand")
        if cf is None or hand is None:
            return
        self._hand_current_done = True
        want = max(200, min(500, want))
        got = {}
        # 0x65 是逐电机写，背靠背连发实测会丢帧（2026-12-07 03:04 那次读回只有 400）。
        # 写 → 读回 → 只补写没写上的关节，最多 3 轮。
        for attempt in range(3):
            for fid in (1, 2, 3):
                if attempt and got.get(fid) == want:
                    continue
                try:
                    hand.h.set_safe_current(hand.dev, fid, want)
                except Exception as exc:  # noqa: BLE001
                    self.log(f"    ! {cf.NAME[fid]} 设置最大输出电流失败：{exc}")
                time.sleep(0.12)
            got = {}
            for _ in range(5):    # 读回是缓存查询：刚写完会读到旧值甚至 0，最多轮 5 次
                time.sleep(0.15)
                for fid in (1, 2, 3):
                    try:
                        got[fid] = hand.h.get_safe_current(hand.dev, fid)
                    except Exception:  # noqa: BLE001
                        got[fid] = None
                if all(got.get(f) == want for f in (1, 2, 3)):
                    break
            if all(got.get(f) == want for f in (1, 2, 3)):
                break
            if attempt < 2:
                self.log("    · 0x65 读回未达 %d mA（%s）→ 补写第 %d 轮" % (
                    want, "、".join(f"{cf.NAME[f]}={got.get(f)}" for f in (1, 2, 3)
                                    if got.get(f) != want), attempt + 2))
        self.log("  [灵巧手] 三指最大输出电流（0x65）→ %d mA，读回：%s" % (
            want, "、".join(f"{cf.NAME[f]}={got.get(f)}" for f in (1, 2, 3))))
        miss = [f for f in (1, 2, 3) if got.get(f) != want]
        if miss:
            self.log("    [WARN] %s 读回未达 %d mA（写丢帧或固件拒收），本次按固件实际值运行" % (
                "、".join(cf.NAME[f] for f in miss), want))
        self.log("    （旋转关节不改；0x65 由固件保存，跨上电仍生效——要还原用 --hand-max-current 250）")

    def _hand_open(self):
        """打开手并（首次）抬三指电流阈值 + 上使能微动。"""
        AC.hand_open()
        self._hand_apply_current()
        self._hand_engage_once()

    def _hand_engage_once(self):
        """首次开手后做一次 ±engage_step 微动，让驱动真正进入保持。

        control_fingers.enable() L545-547：「目标=当前角度不会让驱动出力，必须做一次
        真实微动才进入保持」。旧流程全程不调 enable()（make_args 里 startup_home=False、
        no_clear=True），用户能徒手把手指1 掰到目标位置 = 该关节根本没进入保持。
        这里**不用** hand.enable()：它内部 _clear_if_needed 见到 0x08 会 sleep(3.0)，
        四个关节最坏白睡 12 s。改为「每条指令前清错 + 自己发微动」。
        """
        if getattr(self, "_hand_engaged", False):
            return
        self._hand_engaged = True
        a = self.args
        if getattr(a, "no_hand_engage", False) or a.dry_run:
            return
        hand = AC._HAND.get("hand")
        cf = AC._HAND.get("cf")
        if hand is None or cf is None:
            return
        step = float(getattr(hand.args, "engage_step", 1.0) or 0.0)
        gap = float(getattr(hand.args, "cmd_gap", 0.08))
        try:
            for _ in range(2):
                hand.clear_error(quiet=True)
                time.sleep(0.05)
            hand.resync()
            if step <= 0:
                self.log("  [灵巧手] --engage-step 0：跳过微动，不保证进入保持")
                return
            for fid in cf.FINGERS:
                base = hand.deg(fid)
                if base is None:
                    continue
                up = base + step
                if up > float(hand.maxdeg[fid]):
                    up = base - step
                up = max(float(hand.mindeg[fid]), min(float(hand.maxdeg[fid]), up))
                self._hand_clear_before_send(fid)
                hand._send(fid, up)
                time.sleep(gap + 0.06)
                self._hand_clear_before_send(fid)
                hand._send(fid, base)
                hand.target[fid] = base
                time.sleep(gap + 0.06)
            hand.enabled = True
            time.sleep(0.2)
            self.log("  [灵巧手] 已上使能：四关节 ±%.1f° 微动后回位（驱动进入保持，"
                     "可用手掰一下确认掰不动）" % step)
        except Exception as exc:  # noqa: BLE001
            self.log(f"  [灵巧手] [WARN] 上使能微动失败：{type(exc).__name__}: {exc}")

    # ---- 占位异常判定 / 恢复 ----
    def _hand_anomaly(self, verdict, detail):
        """占位是否出现需要「先回零再重新占位」的异常。

        判定用**有效**故障码（_hand_eff_err）：清错后的 0x08 只是 SDK
        「最后一次错误事件」的缓存残留，进程内不会归零（旧实现拿它当异常，
        于是每次占位都白跑一遍「清错→冷却 3s→回零→重新占位」，流程被拉到 14.5 s）。

        异常 = 有效故障码非零（真实故障） 或 位置未到位且**不是**软停。
        软停（电流/上升达阈值、角度不跟随）代表手指已经顶到东西或电流到位，
        回零重来只会重复同一个结果，按 --hand-stall-policy warn 继续。
        """
        # 位置全部到位（"ok" / "pos"）一律不算异常：目的地已达成，残留故障码
        # 由下一条指令前的清错处理。旧实现用被屏蔽过的有效码 + 排除软停关节，
        # 结果手指1 偏差 31° 仍判 OK（假 OK）。现在只看「有没有关节没到位」。
        if verdict in ("ok", "pos"):
            return False
        return any(not d["pos_ok"] for d in detail)

    def _hand_anomaly_names(self, detail):
        cf = AC._HAND.get("cf")
        if cf is None:
            return "未知关节"
        fids = [d["fid"] for d in detail if not d["pos_ok"]]
        return "、".join(cf.NAME[f] for f in fids) or "未知关节"

    def _hand_recover_stall(self):
        """恢复前置，按 jim-hand-test hand_control.py L531-650 的 recover() 移植。

        旧实现只有「清错 → 冷却 → 再清错」，缺了三个关键动作，实测手指1 堵转后
        一直卡在 8.00°（err 8）回不到 2.0°：
          1) 故障关节**重写 0x65**（重新设防，jim L595-604）
          2) 故障关节**零力矩泄力** move_finger(..., MODE_ZERO_TORQUE)（jim L605-613）
             —— 不泄力，手指一直带着负载，清错也回不去
          3) 清错 → 冷却 → **补清** → 刷新实时上报订阅（jim L616-623 / refresh_status）
        """
        a = self.args
        cf = AC._HAND["cf"]
        hand = AC._HAND["hand"]
        gap = float(getattr(hand.args, "cmd_gap", 0.08))
        raw = {}
        for fid in cf.FINGERS:
            try:
                raw[fid] = int(hand.snap(fid).get("err") or 0)
            except Exception:  # noqa: BLE001
                raw[fid] = 0
        eff = {fid: self._hand_eff_err(fid, raw[fid]) for fid in cf.FINGERS}
        faulted = [f for f in cf.FINGERS if eff[f]]
        if faulted:
            self.log("    故障关节：%s（原始码 %s / 有效码 %s）" % (
                "、".join(cf.NAME[f] for f in faulted),
                "、".join("%s=0x%02X" % (cf.NAME[f], raw[f]) for f in faulted),
                "、".join("%s=0x%02X" % (cf.NAME[f], eff[f]) for f in faulted)))
            # 1) 重写 0x65 重新设防
            want = int(getattr(a, "hand_max_current", 0) or 0)
            for fid in faulted:
                if fid not in HAND_SOFT_FIDS:
                    continue
                if want <= 0:
                    try:
                        want = int(hand.limits.get(fid, (None, None))[0] or 250)
                    except Exception:  # noqa: BLE001
                        want = 250
                try:
                    hand.h.set_safe_current(hand.dev, fid, max(200, min(500, want)))
                    self.log(f"      重写 0x65 {cf.NAME[fid]} = {max(200, min(500, want))} mA（重新设防）")
                except Exception as exc:  # noqa: BLE001
                    self.log(f"      ! {cf.NAME[fid]} 重写 0x65 失败：{exc}")
                time.sleep(gap)
            # 2) 零力矩泄力
            for fid in faulted:
                try:
                    hand.h.move_finger(hand.dev, fid, 0, 0, cf.MODE_ZERO_TORQUE, 0)
                    self.log(f"      零力矩泄力 {cf.NAME[fid]}（mode=0x00）")
                except Exception as exc:  # noqa: BLE001
                    self.log(f"      ! {cf.NAME[fid]} 泄力失败：{exc}")
                time.sleep(gap)
            time.sleep(0.3)

        # 3) 清错 → 冷却 → 补清
        def _clear():
            try:
                self._hand_mark_cleared()
                hand.clear_error(quiet=True)
                self._hand_mark_cleared()
            except Exception as exc:  # noqa: BLE001
                self.log(f"    ! 清错失败：{exc}")

        _clear()
        wait = max(0.0, float(getattr(a, "hand_stall_cooldown", 3.0)))
        if wait > 0:
            self.log(f"    冷却 {wait:.1f}s（probe13：唯一必要动作是 clear_error()，"
                     "3 s 冷却实测非必需，--hand-stall-cooldown 可调）")
            time.sleep(wait)
        _clear()
        time.sleep(0.1)
        # 4) 刷新实时上报订阅（jim refresh_status：对故障码缓存无效，但对角度/电流读数有用）
        if faulted:
            try:
                hand.h.enable_realtime_response(hand.dev, False)
                time.sleep(0.15)
                hand.h.enable_realtime_response(hand.dev, True)
                time.sleep(0.3)
                self.log("      已重订阅实时上报（刷新角度/电流读数）")
            except Exception:  # noqa: BLE001
                pass
        self._hand_reset_soft()

    def _hand_nudge_once(self):
        """【仅 --hand-legacy】老路径：三指 +df°、旋转 +dr° 的增量占位。"""
        a = self.args
        self._hand_open()
        self._hand_reset_soft()
        self._hand_log_soft()
        cf = AC._HAND["cf"]
        hand = AC._HAND["hand"]
        if a.hand_legacy:                 # 老路径：走 arm_console 的串行 move_to
            AC.hand_nudge_cmd(a.hand_df, a.hand_dr)
            hand = AC._HAND["hand"]
            verdict, detail = self._hand_settle(dict(hand.target), a.hand_tol, "占位")
            return self._hand_judge(verdict, detail, "占位"), verdict, detail
        self._hand_clear_until_clean(list(cf.FINGERS))
        delta = {1: a.hand_df, 2: a.hand_df, 3: a.hand_df, 4: a.hand_dr}
        targets = {}
        for fid in cf.FINGERS:
            cur = hand.deg(fid)
            if cur is None:
                self.log(f"  [FAIL] 读不到 {cf.NAME[fid]} 当前角度（CAN 应答异常）")
                return False, "bad", []
            targets[fid] = max(hand.mindeg[fid], min(hand.maxdeg[fid], cur + delta[fid]))
        self.log("  [灵巧手] 占位目标（并发下发，指令间隔 %.0f ms）：%s" % (
            hand.args.cmd_gap * 1000,
            "、".join(f"{cf.NAME[f]}→{targets[f]:.1f}°" for f in cf.FINGERS)))
        self._hand_send_targets(targets)
        ok_w, _s, used = self._hand_wait(targets, a.hand_tol, timeout=2.5, stall=0.6)
        self.log(f"  [灵巧手] 等待到位 {used:.2f}s（{'到位' if ok_w else '停滞/超时'}）")
        verdict, detail = self._hand_settle(targets, a.hand_tol, "占位")
        return self._hand_judge(verdict, detail, "占位"), verdict, detail

    # ---- 占位序列（v2.4）：绝对角度、分阶段、按要求串/并行 ----
    def _hand_place_stages(self):
        """返回占位阶段列表 [(标题, {fid: 绝对角度} 或 None=保持), ...]。

        ① 手指1 → A        ② 手指2+3 同时 → A     ③ 旋转关节 → R
        ④ 手指1 → B        ⑤ 手指2+3 同时 → B     ⑥ 保持 hold
        ⑦ 手指1+2+3 全回 A
        「同时」= 同一轮内背靠背下发（cmd_gap=80 ms），统一轮询等到位；
        阶段之间严格串行：上一阶段收尾（到位/软停/卡滞）后才发下一阶段。
        """
        a = self.args
        A = float(getattr(a, "hand_place_a", HAND_PLACE_A_DEFAULT))
        B = float(getattr(a, "hand_place_b", HAND_PLACE_B_DEFAULT))
        R = float(getattr(a, "hand_place_rot", HAND_PLACE_ROT_DEFAULT))
        hold = float(getattr(a, "hand_place_hold", HAND_PLACE_HOLD_DEFAULT))
        return [
            ("① 手指1 → %.1f°" % A, {1: A}),
            ("② 手指2+3 同时 → %.1f°" % A, {2: A, 3: A}),
            ("③ 旋转关节 → %.1f°" % R, {4: R}),
            ("④ 手指1 → %.1f°" % B, {1: B}),
            ("⑤ 手指2+3 同时 → %.1f°" % B, {2: B, 3: B}),
            ("⑥ 保持 %.1fs" % hold, None),
            ("⑦ 手指1+2+3 全回 %.1f°" % A, {1: A, 2: A, 3: A}),
        ]

    def _hand_move_stage(self, targets, tag, home=False):
        """把一批关节按 --hand-place-step 分段推到**绝对**目标，返回 (verdict, detail)。

        home=True 时只套硬限位（回零目标 2.0/0.0/0.0 在建议安全窗口 10~60° 之外）。
        """
        a = self.args
        cf = AC._HAND["cf"]
        hand = AC._HAND["hand"]
        targets = {f: self._hand_clamp(f, float(v), home=home) for f, v in targets.items()}
        # 新阶段 = 新指令：清掉这些关节上一阶段的软停/卡滞/无响应标记，重新武装监测。
        # （阶段 ⑦ 是往回松的方向，必须允许重新下发；软停只拦「继续往同一处顶」。）
        for fid in targets:
            self._hand_reset_soft_fid(fid)
        retries = max(0, int(getattr(a, "hand_noresp_retries",
                                     HAND_NORESP_RETRIES_DEFAULT)))
        step = max(1.0, float(getattr(a, "hand_place_step", HAND_PLACE_STEP_DEFAULT)))
        before = {}
        for fid in targets:
            cur = hand.deg(fid)
            before[fid] = targets[fid] if cur is None else float(cur)
        steps, rounds = {}, 0
        for fid in targets:
            dlt = targets[fid] - before[fid]
            k = max(1, int(math.ceil(abs(dlt) / step)))
            steps[fid] = [before[fid] + dlt * (i + 1) / k for i in range(k)]
            rounds = max(rounds, k)
        self.log("  [灵巧手] %s：%s（每步 ≤%.0f°，共 %d 轮）" % (
            tag,
            "、".join(f"{cf.NAME[f]} {before[f]:.1f}°→{targets[f]:.1f}°" for f in targets),
            step, rounds))
        t_all = time.monotonic()
        for i in range(rounds):
            rnd = {fid: steps[fid][i] for fid in targets if i < len(steps[fid])}
            # ★ 不再「已软停 → 本轮不再推进 / 提前结束本阶段」：jim `_staged_home`
            # 是无条件全发四关节的。旧逻辑让手指1 整轮拿不到任何指令。
            ok_w = self._hand_run_round(rnd, max(a.hand_tol, 2.0),
                                        "第 %d/%d 轮" % (i + 1, rounds), retries)
            if not ok_w and i < rounds - 1:
                self.log("      ! 本轮未全到位（停滞/软停/超时），继续下一轮")
        self.log(f"  [灵巧手] {tag} 下发完毕 {time.monotonic() - t_all:.2f}s")
        return self._hand_settle(targets, a.hand_tol, tag)

    def _hand_place_once(self):
        """跑完整个占位序列。返回 (ok, 异常阶段标题或 None, verdict, detail)。"""
        a = self.args
        self._hand_open()
        self._hand_reset_soft()
        self._hand_log_soft()
        if a.hand_legacy:
            ok, verdict, detail = self._hand_nudge_once()
            bad = "占位" if self._hand_anomaly(verdict, detail) else None
            return ok, bad, verdict, detail
        cf = AC._HAND["cf"]
        self._hand_clear_until_clean(list(cf.FINGERS))
        ok_all = True
        bad_title, bad_verdict, bad_detail = None, "ok", []
        for title, targets in self._hand_place_stages():
            if self.halt.is_set():
                self.log("  [占位] 已收到停止信号，中断序列")
                return False, title, "bad", []
            if targets is None:                       # 保持阶段：不下发任何指令
                hold = max(0.0, float(getattr(a, "hand_place_hold",
                                              HAND_PLACE_HOLD_DEFAULT)))
                self.log(f"  [灵巧手] {title}（保持当前姿态，不下发任何指令）")
                t0 = time.monotonic()
                while time.monotonic() - t0 < hold and not self.halt.is_set():
                    time.sleep(0.05)
                self.log(f"    保持结束 {time.monotonic() - t0:.2f}s")
                continue
            verdict, detail = self._hand_move_stage(targets, title)
            ok_all = self._hand_judge(verdict, detail, title) and ok_all
            if self._hand_anomaly(verdict, detail):
                # ★ 2026-12-07 03:00 现场：① 手指1→40° 报 0x08 → 旧实现在这里直接
                #   return，②~⑦ 根本没跑 → 用户看到「只有手指1 动，手指2/3 和旋转
                #   完全不动」。现在只记下首个异常阶段，**其余关节与后续阶段照常执行**，
                #   整段跑完再按用户要求「先回零再整段重来」（hand_nudge 里做）。
                if bad_title is None:
                    bad_title, bad_verdict, bad_detail = title, verdict, detail
                self.log(f"  [占位] {title} 出现异常（{self._hand_anomaly_names(detail)}）"
                         "→ 不中断序列，其余关节/后续阶段照常执行（整段跑完后再回零重来）")
        return ok_all, bad_title, bad_verdict, bad_detail

    def hand_nudge(self):
        a = self.args
        if a.dry_run:
            self.log("  [DRY-RUN] 灵巧手占位序列：" + " → ".join(
                t for t, _ in self._hand_place_stages()))
            return True
        self._hand_reset_soft()
        with self.hand_lock:
            ok, bad, verdict, detail = self._hand_place_once()
            if bad is None:
                return ok
            retries = max(0, int(getattr(a, "hand_nudge_retries", 0)))
            for n in range(1, retries + 1):
                names = self._hand_anomaly_names(detail)
                self.log(f"  [占位] 异常（{bad}：{names}）→ 第 {n}/{retries} 次恢复："
                         f"清错 → 冷却 {a.hand_stall_cooldown:.1f}s → 回零 → 重新执行整个占位序列")
                self._hand_recover_stall()
                home_ok = self._hand_home_locked("恢复回零")
                if not home_ok:
                    self.log("    ! 恢复回零未完全到位，仍按「从当前角度重新占位」继续")
                self._hand_reset_soft()
                ok, bad, verdict, detail = self._hand_place_once()
                if bad is None:
                    self.log(f"  [占位] 第 {n} 次恢复完成（回零后重新占位，"
                             f"结论 {'OK' if ok else 'FAIL'}）")
                    return ok
            self.log(f"  [占位] {retries} 次「回零 + 重新占位」后仍有异常"
                     f"（{bad}：{self._hand_anomaly_names(detail)}），"
                     f"按 --hand-stall-policy 返回 {ok}")
            return ok

    def _hand_home_locked(self, tag="回零"):
        """分段回零。调用方必须已持有 hand_lock 且已 _hand_open()。返回 bool。"""
        a = self.args
        mod = AC._HAND["mod"]
        cf = AC._HAND["cf"]
        hand = AC._HAND["hand"]
        self._hand_reset_soft()
        if a.hand_legacy:                 # 老路径：走 arm_console 的串行 move_to
            try:
                AC.hand_home_cmd()
            except Exception as exc:  # noqa: BLE001
                self.log(f"  [WARN] 分段回零异常：{type(exc).__name__}: {exc}")
            verdict, detail = self._hand_settle(dict(mod.HOME_POSE), a.hand_tol, tag)
            return self._hand_judge(verdict, detail, tag)
        self._hand_clear_until_clean(list(cf.FINGERS))
        # 回零目标只用硬限夹紧（home=True）：建议安全窗口 10~60° 会把手指1 的 2.0° 夹掉
        home = {f: self._hand_clamp(f, float(v), home=True)
                for f, v in dict(mod.HOME_POSE).items()}
        open_deg = float(getattr(a, "hand_home_open", HAND_HOME_OPEN_DEFAULT))
        cur4 = hand.deg(4)
        need_rot = cur4 is None or abs(float(cur4) - home[4]) > max(2.0, float(a.hand_tol))
        phases = []
        if need_rot:
            self.log("  [灵巧手] 旋转关节当前 %s°，离 HOME %.1f° 较远 → 先张开三指让出回转空间"
                     % ("%.1f" % cur4 if cur4 is not None else "--", home[4]))
            phases.append(("A 三指先张开到 %.1f°（给旋转关节让出回转空间）" % open_deg,
                           {f: max(open_deg, home[f]) for f in (1, 2, 3)}, False))
            phases.append(("B 旋转关节 → %.1f°" % home[4], {4: home[4]}, True))
        phases.append(("C 三指 → HOME（指1 %.1f° / 指2·3 %.1f°）" % (home[1], home[2]),
                       {f: home[f] for f in (1, 2, 3)}, True))
        ok_all = True
        for title, tg, is_home in phases:
            verdict, detail = self._hand_move_stage(tg, f"{tag}·{title}", home=is_home)
            ok_all = self._hand_judge(verdict, detail, f"{tag}·{title}") and ok_all
            if verdict == "bad":
                self.log(f"  [{tag}] {title} 未到位 → 中断回零（旋转没回去就收手指只会把它卡死）")
                break
        return ok_all

    def hand_home(self):
        a = self.args
        if a.dry_run:
            self.log("  [DRY-RUN] 灵巧手分段回零（指1 2° / 指2·3 0° / 旋转 20°）")
            return True
        self._hand_reset_soft()
        with self.hand_lock:
            self._hand_open()
            self._hand_log_soft()
            return self._hand_home_locked("回零")

    # ---- 收尾：普通失败 = 软停（绝不急停）----
    def stop_soft(self, reason):
        self.log("")
        self.log(f"[HALT] {reason}：取消后续所有步骤")
        for name, c in self.arms.items():
            c.hold_now()
        self.halt.set()
        self.log("  两臂保持使能、原地低速保位（**未急停、未失能**，不会下坠）。")
        self.log("  排查后可直接重跑本程序；要彻底失能请用 arm_recover.py --disable-only。")

    def _hand_obj(self):
        try:
            return AC._HAND.get("hand")
        except Exception:  # noqa: BLE001
            return None

    def estop_hard(self, reason="Ctrl+C 急停"):
        self.halt.set()
        self.log("")
        self.log("!" * 74)
        self.log(f"[ESTOP] {reason}：刹停全部设备 → 清错 → 下使能")
        self.log("!" * 74)
        for name, c in self.arms.items():
            try:
                c.piper.EmergencyStop(0x01)
                self.log(f"  [{name}] EmergencyStop(0x01) 已发（快速急停，两臂会掉力）")
            except Exception as exc:  # noqa: BLE001
                self.log(f"  [{name}] [WARN] EmergencyStop 异常：{exc}")
        hand = self._hand_obj()
        if hand is None:
            self.log("  [灵巧手] 本流程未打开手，无需释放")
        else:
            got = self.hand_lock.acquire(timeout=2.0)
            try:
                hand.force_release()
            except Exception as exc:  # noqa: BLE001
                self.log(f"  [灵巧手] [WARN] 强制释放异常：{exc}")
            finally:
                if got:
                    self.hand_lock.release()
        self.parallel([(f"{name} 下使能", (lambda p=c.piper: self.T.do_disable(p)))
                       for name, c in self.arms.items()])
        for name, c in self.arms.items():
            try:
                c.piper.ResetPiper()
                self.log(f"  [{name}] ResetPiper() 已发（清错，已失力）")
            except Exception as exc:  # noqa: BLE001
                self.log(f"  [{name}] [WARN] ResetPiper 异常：{exc}")
        self.log("[ESTOP] 急停完成。两臂已失力，伸展姿态会下垂——需要时托住腕部。")

    # ---- 主流程 ----
    def build_plan(self):
        a1, a2 = self.arms["arm1"], self.arms["arm2"]
        a = self.args
        g_open, g_clamp = a.grip_open, a.grip_clamp
        return [
            ("两臂同时上使能", lambda: self.parallel([
                ("arm1 上使能", lambda: self.arm_enable(a1)),
                ("arm2 上使能", lambda: self.arm_enable(a2))])),
            ("臂1 回 0 位（先回臂1，不动夹爪）", lambda: self.arm_home(a1)),
            ("臂2 回 0 位（臂1 到位后才动臂2，避免碰撞）", lambda: self.arm_home(a2)),
            (f"夹爪张到 {g_open:.1f} mm（初始行程，出发时不能闭合）",
             lambda: self.grip(a1, g_open, "初始张开")),
            ("灵巧手清错 + 回初始位（占位的确定起点，避免增量叠加顶到邻指）",
             self.hand_home),
            ("臂2 去工作坐标（等到位）", lambda: self.arm_go(a2)),
            (f"灵巧手占位序列（指1→{a.hand_place_a:.0f}° → 指2·3 同时→{a.hand_place_a:.0f}° → "
             f"旋转→{a.hand_place_rot:.0f}° → 指1→{a.hand_place_b:.0f}° → "
             f"指2·3 同时→{a.hand_place_b:.0f}° → 保持 {a.hand_place_hold:.1f}s → "
             f"三指回 {a.hand_place_a:.0f}°）",
             self.hand_nudge),
            ("臂1 去工作坐标（等到位）", lambda: self.arm_go(a1)),
            (f"夹爪夹紧到 {g_clamp:.1f} mm", lambda: self.grip(a1, g_clamp, "夹紧")),
            (f"灵巧手回零 + 夹爪复位到 {g_open:.1f} mm（同时）",
             lambda: self.parallel([
                 ("灵巧手回零", self.hand_home),
                 (f"arm1 夹爪复位 {g_open:.1f} mm", lambda: self.grip(a1, g_open, "复位"))])),
            ("臂1 回 0 位（先回臂1）", lambda: self.arm_home(a1)),
            ("臂2 回 0 位", lambda: self.arm_home(a2)),
        ]

    def _check_arm_health(self):
        for name, c in self.arms.items():
            if c.in_estop():
                self.log(f"  [{name}] [FAIL] 急停态（arm_status=0x01）——本步动作已被固件拒绝")
                return False
        return True

    def run(self):
        plan = self.build_plan()
        ok = True
        try:
            for title, fn in plan:
                if self.halt.is_set():
                    self.records.append((self.idx + 1, title, "取消", 0.0))
                    continue
                self.stage(title)
                t0 = time.monotonic()
                try:
                    res = bool(fn())
                except KeyboardInterrupt:
                    raise
                except Exception as exc:  # noqa: BLE001
                    self.log(f"  [FAIL] {type(exc).__name__}: {exc}")
                    res = False
                if res and not self._check_arm_health():
                    res = False
                cost = time.monotonic() - t0
                self.records.append((self.idx, title, "OK" if res else "FAIL", cost))
                if not res:
                    ok = False
                    self.log(f"  [FAIL] 本步耗时 {cost:.1f}s")
                    self.dump_diag()
                    self.stop_soft(f"第 {self.idx} 步未完成")
                    break
                self.gap()
        except KeyboardInterrupt:
            self.records.append((self.idx + 1 if self.idx < self.total else self.idx,
                                 "（收到 Ctrl+C）", "急停", 0.0))
            self.estop_hard()
            return 130
        self.summary()
        return 0 if ok else 2

    def summary(self):
        self.log("")
        self.log("=" * 74)
        self.log("流程结果汇总")
        self.log("=" * 74)
        done = {i: (t, r, s) for i, t, r, s in self.records}
        for i in range(1, self.total + 1):
            if i in done:
                title, res, cost = done[i]
                mark = {"OK": "✓", "FAIL": "✗", "取消": "-", "急停": "!"}.get(res, "?")
                self.log(f"  {mark} {i:2d}. {title}  [{res}]  {cost:5.1f}s")
            else:
                self.log(f"  - {i:2d}. （未执行）")
        self.log("=" * 74)
        for name, c in self.arms.items():
            self.log(f"  {name} 收尾状态：{c.status_brief()}  角度="
                     + " ".join(f"{v:+.2f}" for v in (c.feedback() or [])))


# ---------------------------------------------------------------------------
# 命令行
# ---------------------------------------------------------------------------
def parse_args():
    p = argparse.ArgumentParser(
        description="双机械臂 + 灵巧手 固定流程一键执行 v2（普通失败只软停、回零臂1先、回零不动夹爪）",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    p.add_argument("--interface", default="", help="python-can 接口名（留空按平台默认）")
    p.add_argument("--bitrate", type=int, default=1_000_000)
    p.add_argument("--sdk-dir", default="", help="piper_sdk 源码根目录（留空自动查找）")
    p.add_argument("--toggle-path", default="", help="test_enable_toggle.py 路径（留空自动查找）")
    p.add_argument("--workspace-file", default=str(AC.WORKSPACE_FILE), help="工作坐标文件")
    p.add_argument("--speed", type=int, default=AC.SPEED_DEFAULT,
                   help="去工作位的速度百分比")
    p.add_argument("--home-speed", type=int, default=HOME_SPEED_DEFAULT,
                   help="回零速度百分比（比 SDK 原版 30%% 慢）")
    p.add_argument("--home-rounds", type=int, default=HOME_ROUNDS_DEFAULT,
                   help="回零最多重发轮数")
    p.add_argument("--tol", type=float, default=AC.TOL_DEFAULT, help="去工作位的到位容差（度）")
    p.add_argument("--grip-effort", type=int, default=1000,
                   help="夹爪力矩（0.001N·m，0~5000，默认 1000=1N·m）")
    p.add_argument("--grip-open", type=float, default=GRIP_OPEN_DEFAULT,
                   help="夹爪初始 / 复位行程（mm，0=闭合）")
    p.add_argument("--grip-clamp", type=float, default=GRIP_CLAMP_DEFAULT,
                   help="夹爪夹紧行程（mm）")
    p.add_argument("--hand-df", type=float, default=HAND_DF_DEFAULT, help="灵巧手三指增量（度）")
    p.add_argument("--hand-dr", type=float, default=HAND_DR_DEFAULT, help="灵巧手旋转增量（度）")
    p.add_argument("--hand-stall-policy", choices=["warn", "fail"], default="warn",
                   help="灵巧手占位时某指堵转(0x08)如何处置：warn=记警告并继续，fail=判该步失败")
    p.add_argument("--hand-tol", type=float, default=HAND_TOL_DEFAULT,
                   help="灵巧手到位判定容差（度）。hand_nudge 自带的 1.5° 过严："
                        "手指1 机械零位 2°，常被相邻手指顶住只到 4°")
    p.add_argument("--hand-step", type=float, default=HOME_STEP_DEFAULT,
                   help="灵巧手回零单步最大角度（度）。一次拉回会顶到手指1 机械零位过载")
    p.add_argument("--hand-max-current", type=int, default=HAND_MAX_CURRENT_DEFAULT,
                   help="三指(1/2/3)最大输出电流 mA（全局设置 0x65，范围 200~500，固件默认 250）。"
                        "堵转保护电流默认 200 mA、裕量只有 50 mA，手指1 最易误报 0x08；"
                        "0=不改，保持固件当前值。旋转关节(4)不动；该设置由固件保存，跨上电仍生效")
    p.add_argument("--hand-nudge-retries", type=int, default=HAND_NUDGE_RETRIES_DEFAULT,
                   help="占位出现异常（未到位 / 0x08 堵转）时，"
                        "「清错→冷却→回零→重新占位」的重试次数")
    p.add_argument("--hand-stall-cooldown", type=float, default=HAND_STALL_COOLDOWN_DEFAULT,
                   help="堵转后重新下发前的冷却秒数（说明书 4.7：堵转后需等 3 s）")
    p.add_argument("--hand-sensitivity", type=int, default=HAND_SENSITIVITY_DEFAULT,
                   help="三指软停灵敏度 1(钝)~10(灵)，移植 jim-hand-test ProbeController。"
                        "越大越早软停（电流阈值/上升阈值/停滞窗口都收紧），越不容易顶到堵转。"
                        "jim 默认 2；本流程按「老是堵转」上调到 6")
    p.add_argument("--hand-cur-ratio", type=float, default=HAND_CUR_RATIO_DEFAULT,
                   help="电流达阈值 = ratio_eff × 限流基准（ratio_eff 还会按灵敏度修正）")
    p.add_argument("--hand-cur-trend", type=float, default=HAND_CUR_TREND_DEFAULT,
                   help="电流上升阈值 mA（实际用 trend×softness）")
    p.add_argument("--hand-vel-confirm", type=float, default=HAND_VEL_CONFIRM_DEFAULT,
                   help="速度确认阈值 °/s：|v| ≤ 3×本值 才认「电流上升」；速度绝不单独触发软停")
    p.add_argument("--hand-cur-cap", type=int, default=HAND_CUR_CAP_DEFAULT,
                   help="软停限流基准上限 mA。说明书 6.3.3 堵转保护电流固定 200 mA 且只读，"
                        "软停必须先于它触发，所以基准 = min(0x65, 本值)")
    p.add_argument("--hand-warmup", type=float, default=HAND_WARMUP_DEFAULT,
                   help="每次下发后的软停静默期（秒），滤启动电流尖峰")
    p.add_argument("--hand-place-a", type=float, default=HAND_PLACE_A_DEFAULT,
                   help="占位第一档角度（度）：阶段①②的目标，阶段⑦回到这里")
    p.add_argument("--hand-place-b", type=float, default=HAND_PLACE_B_DEFAULT,
                   help="占位第二档角度（度）：阶段④⑤的目标（夹紧档）")
    p.add_argument("--hand-place-rot", type=float, default=HAND_PLACE_ROT_DEFAULT,
                   help="占位旋转关节目标（度，阶段③）")
    p.add_argument("--hand-place-hold", type=float, default=HAND_PLACE_HOLD_DEFAULT,
                   help="占位第二档到位后的保持秒数（阶段⑥，不下发任何指令）")
    p.add_argument("--hand-place-step", type=float, default=HAND_PLACE_STEP_DEFAULT,
                   help="占位每阶段单步最大角度（度）。2°→40° 一次性拉会顶进 "
                        "200 mA 堵转保护，按本值分段推进")
    p.add_argument("--hand-home-open", type=float, default=HAND_HOME_OPEN_DEFAULT,
                   help="回零前先把三指张到这个角度，给旋转关节让出回转空间（三指收拢时转不动）")
    p.add_argument("--hand-round-gap", type=float, default=HAND_ROUND_MIN_GAP_DEFAULT,
                   help="分段下发两轮之间的最小间隔（秒）。已软停的关节也不能 0.00s 连发："
                        "手指还在高速运动就被下一条绝对值目标拽住 → 过流 0x08 → 停在 9.00°")
    p.add_argument("--hand-noresp-retries", type=int, default=HAND_NORESP_RETRIES_DEFAULT,
                   help="「指令无响应（err=0、电流无证据）」时清错重发同一段的最大次数")
    p.add_argument("--hand-soft-limit", dest="hand_soft_limit", action="store_true",
                   default=True,
                   help="占位目标套用建议安全窗口（三指 10~60°、旋转 15~90°）；回零只用硬限")
    p.add_argument("--no-hand-soft-limit", dest="hand_soft_limit", action="store_false",
                   help="关闭建议安全窗口，只保留硬限位夹紧")
    p.add_argument("--no-hand-engage", action="store_true",
                   help="开手后不做 ±engage_step 微动上使能（默认会做）")
    p.add_argument("--hand-legacy", action="store_true",
                   help="灵巧手走 arm_console 的老路径（每次 move_to 睡满 settle=1.2s，慢；"
                        "保留作对照/兜底）")
    p.add_argument("--gap", type=float, default=STAGE_GAP_DEFAULT, help="每步间隔（秒）")
    p.add_argument("--yes", action="store_true", help="跳过 y 确认")
    p.add_argument("--dry-run", action="store_true", help="只打印流程计划，不发任何运动指令")
    p.add_argument("--disable-at-end", action="store_true",
                   help="跑完下使能退出（注意：零位失能后两臂会自然下垂约 35°，默认保持使能）")
    p.add_argument("--no-log", action="store_true", help="不写日志文件（默认写 log/ 下带时间戳的文件）")
    p.add_argument("--log-file", default="", help="日志文件路径（默认 log/dual_arm_flow_<时间戳>.log）")
    return p.parse_args()


def print_plan(args, workspace):
    a1, a2 = workspace["arm1"], workspace["arm2"]
    w = 74
    print("=" * w)
    print("双机械臂 + 灵巧手  固定流程 v2（回零串行：臂1 → 臂2；仅「同时」步骤并发）")
    print("=" * w)
    print("  臂1 工作坐标 J1~J6: " + " ".join(f"{v:7.1f}" for v in a1))
    print("  臂2 工作坐标 J1~J6: " + " ".join(f"{v:7.1f}" for v in a2))
    print(f"  夹爪: {args.grip_open:.1f} → 夹紧 {args.grip_clamp:.1f} → 复位 "
          f"{args.grip_open:.1f} mm（力矩 {args.grip_effort / 1000:.2f} N·m）")
    print(f"  灵巧手占位序列: ①指1→{args.hand_place_a:.0f}° ②指2·3同时→{args.hand_place_a:.0f}° "
          f"③旋转→{args.hand_place_rot:.0f}° ④指1→{args.hand_place_b:.0f}° "
          f"⑤指2·3同时→{args.hand_place_b:.0f}° ⑥保持{args.hand_place_hold:.1f}s "
          f"⑦三指回{args.hand_place_a:.0f}°  （绝对角度，每步 ≤{args.hand_place_step:.0f}°）")
    print(f"  灵巧手阈值: 三指最大输出电流 {args.hand_max_current or '保持固件值'} mA；"
          f"占位异常 → 回零重试 {args.hand_nudge_retries} 次（冷却 {args.hand_stall_cooldown:.1f}s）")
    sens = max(1, min(10, int(args.hand_sensitivity)))
    softness = 1.6 - 0.12 * sens
    ratio_eff = max(0.30, min(0.95, args.hand_cur_ratio + (5 - sens) * 0.03))
    trend_eff = max(5.0, min(200.0, args.hand_cur_trend * softness))
    vel_eff = max(0.5, min(10.0, args.hand_vel_confirm * (0.6 + 0.1 * sens)))
    hold_eff = max(0.35, 0.6 * softness)
    print(f"  三指软停: 灵敏度 {sens}/10（1 钝 ~ 10 灵）  "
          f"电流 ≥{ratio_eff:.0%}×min(0x65,{args.hand_cur_cap}mA)  "
          f"上升 ≥{trend_eff:.0f}mA  |v|≤{vel_eff * 3:.1f}°/s  "
          f"静止窗口 {hold_eff:.2f}s  静默 {args.hand_warmup:.2f}s")
    print("    （无触觉/压力传感器：软停判据只用 角度/电流/速度/故障码）")
    print(f"  速度 {args.speed}%  回零 {args.home_speed}%（≤{args.home_rounds} 轮）  "
          f"容差 {args.tol:.1f}°  步间隔 {args.gap:.1f}s")
    print("-" * w)
    steps = [
        "两臂同时上使能",
        "臂1 回 0 位              ← 必须先回臂1",
        "臂2 回 0 位              ← 臂1 到位后才回臂2（否则中途碰撞）",
        f"夹爪张到 {args.grip_open:.1f} mm（出发时不能闭合）",
        "灵巧手清错 + 回初始位（占位的确定起点）",
        "臂2 去工作坐标",
        f"灵巧手占位序列（指1 {args.hand_place_a:.0f}° → 指2·3 {args.hand_place_a:.0f}° → "
        f"旋转 {args.hand_place_rot:.0f}° → 指1 {args.hand_place_b:.0f}° → "
        f"指2·3 {args.hand_place_b:.0f}° → 保持 {args.hand_place_hold:.1f}s → 三指回 {args.hand_place_a:.0f}°）",
        "臂1 去工作坐标",
        f"夹爪夹紧到 {args.grip_clamp:.1f} mm",
        f"灵巧手回零 + 夹爪复位到 {args.grip_open:.1f} mm（同时）",
        "臂1 回 0 位",
        "臂2 回 0 位",
    ]
    for i, s in enumerate(steps, 1):
        print(f"  {i:2d}. {s}")
    print("-" * w)
    print("  某步失败：打印该步错误码块（[DIAG]）+ 停发 + 保持使能 + 低速保位，取消后续，退出码 2。")
    print("  Ctrl+C  ：硬急停（刹停 + 清错 + 下使能，两臂会掉力），退出码 130。")
    if args.no_log:
        print("  日志：--no-log 已关闭")
    else:
        print(f"  日志：{args.log_file or 'log/dual_arm_flow_<时间戳>.log'}")
    if args.dry_run:
        print("  ** DRY-RUN：全程不发送任何运动指令 **")
    print("=" * w)


def confirm(assume_yes):
    if assume_yes:
        print("  （--yes 已确认）")
        return True
    try:
        return input("  确认周围空旷、支架稳固、手离开运动范围后输入 y 回车开跑 > ").strip().lower() == "y"
    except (KeyboardInterrupt, EOFError):
        print()
        return False


def main():
    args = parse_args()
    # 全程日志：终端输出同时落盘（失败时的 [DIAG] 块也会进去）
    if not args.no_log:
        path = args.log_file
        if not path:
            logdir = HERE.parent.parent / "log"
            try:
                logdir.mkdir(parents=True, exist_ok=True)
                path = str(logdir / f"dual_arm_flow_{time.strftime('%Y%m%d_%H%M%S')}.log")
            except Exception:  # noqa: BLE001
                path = ""
        if path:
            try:
                sys.stdout = Tee(path)
                args.log_file = path
                print(f"[LOG] 输出同时写入 {path}")
            except Exception as exc:  # noqa: BLE001
                print(f"[LOG] [WARN] 日志文件无法打开（{exc}），仅输出到终端")
    try:
        T = AC.load_toggle(args.toggle_path)
    except RuntimeError as e:
        print(f"[FAIL] {e}")
        return 1
    T._fix_console()

    if not 1 <= args.speed <= 100 or not 1 <= args.home_speed <= 100:
        print("[FAIL] --speed / --home-speed 必须在 1~100")
        return 1
    if not 0 <= args.grip_open <= 100 or not 0 <= args.grip_clamp <= 100:
        print("[FAIL] 夹爪行程必须在 0~100 mm")
        return 1
    if args.grip_clamp >= args.grip_open:
        print(f"[FAIL] 夹紧行程 {args.grip_clamp} 必须小于初始行程 {args.grip_open}"
              "（初始必须是张开的，不能闭合出发）")
        return 1

    workspace = AC.load_workspace(Path(args.workspace_file))
    print_plan(args, workspace)
    if not confirm(args.yes):
        print("  已取消（未发送任何指令）")
        return 0

    iface, _ = T._default_iface()
    for a in ARMS:
        channel = CHANNEL_DEFAULT[a]
        ok_link, link_msg = AC.check_can_link(channel)
        if link_msg:
            print((f"  [{a}] [WARN] " if ok_link else "[FAIL] ") + link_msg)
        if not ok_link:
            return 1

    sdk = T.load_sdk(SimpleNamespace(sdk_dir=args.sdk_dir))
    if sdk is None:
        return 1

    halt = threading.Event()
    arms = {}
    for a in ARMS:
        channel = CHANNEL_DEFAULT[a]
        try:
            piper = T.connect(SimpleNamespace(channel=channel,
                                              interface=args.interface or iface,
                                              bitrate=args.bitrate,
                                              sdk_dir=args.sdk_dir), sdk)
        except Exception as e:  # noqa: BLE001
            print(f"[{a}] [FAIL] 连接失败：{type(e).__name__}: {e}")
            print("  排查：退出松灵上位机；确认 CAN 接口名（can_arm1 / can_arm2 已 up）")
            return 1
        arms[a] = FlowArm(piper, T, arm=a, channel=channel, speed=args.speed,
                          step=AC.STEP_DEFAULT, tol=args.tol, targets=list(workspace[a]),
                          grip_effort=args.grip_effort, dry_run=args.dry_run, halt=halt)

    flow = Flow(args, T, arms)
    time.sleep(1.0)

    print("  启动体检：")
    bad = False
    for name, c in arms.items():
        en = "".join("1" if x else "0" for x in (T.joint_enable_list(c.piper) or [])) or "未知"
        print(f"    [{name}] {c.status_brief()}  使能位={en}  角度="
              + " ".join(f"{v:+.2f}" for v in (c.feedback() or [])))
        if c.in_estop() and not args.dry_run:
            bad = True
    if bad:
        print("\n[FAIL] 有臂处于急停态（arm_status=0x01），本程序拒绝运行。")
        print("       先执行：cd /root/piper_test && rdk_x5/.venv/bin/python cli/arm/arm_recover.py")
        for c in arms.values():
            try:
                c.piper.DisconnectPort()
            except Exception:  # noqa: BLE001
                pass
        return 1

    rc = 2
    estopped = False
    try:
        rc = flow.run()
        estopped = rc == 130
    except KeyboardInterrupt:
        flow.estop_hard()
        estopped = True
        rc = 130
    finally:
        try:
            AC.hand_close()
        except Exception as exc:  # noqa: BLE001
            print(f"  [灵巧手] [WARN] 关闭异常：{exc}")
        if args.disable_at_end and not estopped and not args.dry_run:
            for name, c in arms.items():
                try:
                    print(f"  [{name}] --disable-at-end：下使能 ...")
                    T.do_disable(c.piper)
                except Exception as exc:  # noqa: BLE001
                    print(f"  [{name}] [WARN] 下使能异常：{exc}")
            print("  [提醒] 零位失能后两臂会自然下垂约 35°（已实测），下次运行会先上使能再回零。")
        elif not estopped and not args.dry_run:
            for name, c in arms.items():
                try:
                    if c.enabled():
                        print(f"  [{name}] 退出时保持使能（未发失能）；要失能："
                              "arm_recover.py --disable-only")
                except Exception:  # noqa: BLE001
                    pass
        for name, c in arms.items():
            try:
                if hasattr(c.piper, "DisconnectPort"):
                    c.piper.DisconnectPort()
                    print(f"  [{name}] DisconnectPort() 已调用，CAN({c.channel}) 已释放")
            except Exception:  # noqa: BLE001
                pass
        print("结束。")
    return rc


if __name__ == "__main__":
    sys.exit(main())
