#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""两臂急停态恢复：解除急停 → 低速回 0 位 → 下使能。

用于 dual_arm_flow.py 跑到一半被 EmergencyStop 打到「急停」态之后：
此时 arm_status=0x01、ctrl_mode 回 0（待机）、使能位可能仍是 111111，
机械臂掉力但没下使能，直接跑正常程序会看起来「发指令但六轴不动」。

回零顺序**强制 arm1 → arm2**（反之两臂中途会碰撞），臂1 到位后才动臂2。

下发节奏（2026-12-06 实测）：固件不吃「只发一次 ModeCtrl 然后长刷 JointCtrl」，
必须照 arm_console.send() 的写法——**每轮 ModeCtrl + 0.5 s 连发 + 等到位**，
一轮没动就再来一轮。单发一次后连刷 115 s、六轴一个刻度都没动，就是这个原因。

用法（板端）：
  cd /root/piper_test && rdk_x5/.venv/bin/python cli/arm/arm_recover.py
  cd /root/piper_test && rdk_x5/.venv/bin/python cli/arm/arm_recover.py --speed 5 --keep-enable
  cd /root/piper_test && rdk_x5/.venv/bin/python cli/arm/arm_recover.py --status-only
  cd /root/piper_test && rdk_x5/.venv/bin/python cli/arm/arm_recover.py --only arm2

安全：回零低速执行并实时打印角度；Ctrl+C 只停止下发并保持使能（不失能，避免二次坠落）。
"""
from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path
from types import SimpleNamespace

HERE = Path(__file__).resolve().parent
for p in (str(HERE), str(HERE.parent)):
    if p not in sys.path:
        sys.path.insert(0, p)

import test_enable_toggle as T  # noqa: E402

CH = {"arm1": "can_arm1", "arm2": "can_arm2"}
ORDER = ("arm1", "arm2")          # 强制顺序：臂1 必须先回零，否则两臂碰撞
ZERO_KEYS = ("J1", "J2", "J3", "J4", "J5", "J6")
EST = 3.0            # 使能 / 失能确认超时
ZERO_TOL = 0.5       # 回零到位容差（度）
BURST_S = 0.5        # 每轮连发时长（同 arm_console.BURST_S）
BURST_GAP = 0.02


def st_num(v):
    try:
        return int(v)
    except Exception:  # noqa: BLE001
        return {"STANDBY": 0, "CAN_CTRL": 1, "TEACHING": 2}.get(str(v), -1)


def stat_tuple(piper):
    try:
        st = piper.GetArmStatus().arm_status
        return st_num(st.arm_status), st_num(st.ctrl_mode), st_num(st.motion_status)
    except Exception:  # noqa: BLE001
        return -1, -1, -1


def arm_status_line(piper):
    a, cm, ms = stat_tuple(piper)
    name = {0: "正常", 1: "急停", 2: "无解", 3: "奇异点", 4: "目标超限", 5: "关节通信异常",
            6: "关节刹车未松开", 7: "碰撞", 9: "关节状态异常", 10: "其他异常"}.get(a, "未知")
    return f"ctrl_mode={cm} arm_status={a:#04x}[{name}] motion_status={ms}"


def angles(piper):
    return T.joint_feedback_deg(piper)


def ensure_enable(piper):
    t0 = time.monotonic()
    while time.monotonic() - t0 < EST:
        lst = T.joint_enable_list(piper)
        if lst and all(lst):
            print(f"    [OK] 六关节已使能（{time.monotonic() - t0:.2f}s）")
            return True
        piper.EnablePiper()
        time.sleep(0.02)
    print(f"    [FAIL] 使能确认超时，关节使能位：{T.joint_enable_list(piper)}")
    return False


def ensure_disable(piper):
    t0 = time.monotonic()
    while time.monotonic() - t0 < EST:
        lst = T.joint_enable_list(piper)
        if lst and not any(lst):
            print(f"    [OK] 六关节已失能（{time.monotonic() - t0:.2f}s）")
            return True
        piper.DisablePiper()
        time.sleep(0.02)
    print(f"    [FAIL] 失能确认超时，关节使能位：{T.joint_enable_list(piper)}")
    return False


def send_round(piper, targets, speed):
    """一轮：ModeCtrl → 0.5 s 连发 JointCtrl（arm_console.send 的节奏）。"""
    joints = [round(v * 1000) for v in targets]
    piper.ModeCtrl(0x01, 0x01, speed, 0x00)
    time.sleep(0.05)
    t0 = time.monotonic()
    while time.monotonic() - t0 < BURST_S:
        piper.JointCtrl(*joints)
        time.sleep(BURST_GAP)


def home_zero(piper, args, tag):
    """多轮下发直到到位；每轮之间重发 ModeCtrl（固件只认这种节奏）。"""
    t0 = time.monotonic()
    rnd = 0
    while time.monotonic() - t0 < args.zero_timeout:
        a = angles(piper)
        if a is None:
            print("    [WARN] 读不到角度反馈")
            time.sleep(0.5)
            continue
        if all(abs(v) <= ZERO_TOL for v in a):
            print(f"    [OK] {tag} 已在零位（{time.monotonic() - t0:.1f}s，{rnd} 轮下发）")
            return True
        rnd += 1
        send_round(piper, [0.0] * 6, args.speed)
        t1 = time.monotonic()
        moved = False
        last = a
        while time.monotonic() - t1 < args.round_wait:
            now = angles(piper)
            if now and last and any(abs(x - y) > 0.3 for x, y in zip(now, last)):
                moved = True
                last = now
            if now and all(abs(v) <= ZERO_TOL for v in now):
                print(f"    [OK] {tag} 已回零（{time.monotonic() - t0:.1f}s，{rnd} 轮）")
                return True
            time.sleep(0.1)
        a2 = angles(piper) or []
        print(f"    第 {rnd} 轮: " + " ".join(f"{v:+7.2f}" for v in a2)
              + f"  本轮{'有' if moved else '无'}位移  {arm_status_line(piper)}")
        if not moved and rnd >= args.max_stall_rounds:
            print(f"    [FAIL] 连续 {args.max_stall_rounds} 轮无位移：指令未被固件执行。")
            print("           排查：是否仍急停(arm_status=0x01) / 上位机占用 CAN / 24V 供电 / 关节刹车")
            return False
    print("    [WARN] 超时未回零，当前：" + " ".join(f"{v:+7.2f}" for v in (angles(piper) or [])))
    return False


def status_report(arm, piper):
    """只读：打印状态，**不下发任何指令**（不解急停、不切模式、不回零）。

    2026-12-06 修：以前 --status-only 只跳过了最后一步下使能，
    前面的解急停 + ModeCtrl + 回零照样执行，实际把臂2 从工作位搬回了零位。
    排查用的只读开关不该有动作。
    """
    a, _cm, _ms = stat_tuple(piper)
    try:
        lst = T.joint_enable_list(piper)
    except Exception:  # noqa: BLE001
        lst = None
    en = "".join("1" if v else "0" for v in lst) if lst else "?"
    ang = angles(piper) or []
    print(f"\n{'=' * 66}")
    print(f"[{arm}] channel={CH[arm]}  {arm_status_line(piper)}  使能位={en}")
    if ang:
        print(f"[{arm}] 角度: " + " ".join(f"{k}={v:+.2f}" for k, v in zip(ZERO_KEYS, ang)))
        dev = max(abs(v) for v in ang)
        print(f"[{arm}] 离零位最大偏差 {dev:.2f}° → " + ("已在零位" if dev <= ZERO_TOL else "不在零位"))
    else:
        print(f"[{arm}] 角度: 无反馈（未收到 0x2A1 状态帧，检查 CAN 与 24V 供电）")
    if a == 0x01:
        print(f"[{arm}] 判定：急停态 → 需跑 arm_recover.py（去掉 --status-only）才能恢复")
    elif en == "000000":
        print(f"[{arm}] 判定：未使能（已失力）")
    print(f"[{arm}] 只读：本程序未下发任何指令")
    return True


def recover_one(arm, piper, args):
    if args.status_only:
        return status_report(arm, piper)
    print(f"\n{'=' * 66}\n[{arm}] {arm_status_line(piper)}")
    a0 = angles(piper) or []
    print(f"[{arm}] 起始角度: " + " ".join(f"{k}={v:+.2f}" for k, v in zip(ZERO_KEYS, a0)))

    if st_num(piper.GetArmStatus().arm_status.arm_status) == 0x01:
        print(f"[{arm}] 1) 解除急停 EmergencyStop(0x02)")
        piper.EmergencyStop(0x02)
        time.sleep(0.5)
    else:
        print(f"[{arm}] 1) 非急停态，跳过解除急停")

    print(f"[{arm}] 2) 控制模式 -> CAN / MOVE J / {args.speed}%")
    piper.ModeCtrl(0x01, 0x01, args.speed, 0x00)
    time.sleep(0.15)
    print(f"    {arm_status_line(piper)}")

    print(f"[{arm}] 3) 确认使能")
    if not ensure_enable(piper):
        return False

    print(f"[{arm}] 4) 低速回零（{args.speed}%，容差 {ZERO_TOL}°，每轮 ModeCtrl + 0.5s 连发）")
    if not home_zero(piper, args, arm):
        return False

    print(f"[{arm}] 5) 完成：{arm_status_line(piper)}  " + " ".join(
        f"{k}={v:+.2f}" for k, v in zip(ZERO_KEYS, angles(piper) or [])))
    return True


def main():
    ap = argparse.ArgumentParser(description="两臂急停态恢复：解急停 → 低速回零 → 下使能",
                                 formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    ap.add_argument("--speed", type=int, default=10, help="回零速度百分比")
    ap.add_argument("--zero-timeout", type=float, default=90.0, help="单臂回零总等待上限（秒）")
    ap.add_argument("--round-wait", type=float, default=2.0, help="每轮下发后最多等多久（秒）")
    ap.add_argument("--max-stall-rounds", type=int, default=3, help="连续几轮无位移即判失败")
    ap.add_argument("--keep-enable", action="store_true", help="回零后保持使能（默认下使能）")
    ap.add_argument("--status-only", action="store_true",
                    help="只读：打印状态，不下发任何指令（不解急停、不切模式、不回零）")
    ap.add_argument("--sdk-dir", default="")
    ap.add_argument("--only", choices=list(CH), default=None, help="只处理某一条臂")
    ap.add_argument("--disable-only", action="store_true",
                    help="跳过回零，只对两臂下使能（回零与失能分两步做时用）")
    args = ap.parse_args()

    T._fix_console()
    sdk = T.load_sdk(SimpleNamespace(sdk_dir=args.sdk_dir))
    if sdk is None:
        return 1
    iface, _ = T._default_iface()

    if args.status_only:
        print("只读模式：只打印两臂状态，不下发任何指令")
    else:
        print("回零顺序（强制）：" + " -> ".join(ORDER) + "   ← 臂1 必须先回零，否则两臂碰撞")
    ok = True
    for arm in ORDER:
        if args.only and arm != args.only:
            continue
        ch = CH[arm]
        try:
            piper = T.connect(SimpleNamespace(channel=ch, interface=iface,
                                              bitrate=1_000_000, sdk_dir=""), sdk)
        except Exception as exc:  # noqa: BLE001
            print(f"[{arm}] [FAIL] 连接失败：{type(exc).__name__}: {exc}")
            ok = False
            continue
        try:
            time.sleep(0.6)
            if args.disable_only:
                print(f"\n[{arm}] 仅下使能：{arm_status_line(piper)}")
                print(f"[{arm}] 当前角度: " + " ".join(
                    f"{k}={v:+.2f}" for k, v in zip(ZERO_KEYS, angles(piper) or [])))
                if not ensure_disable(piper):
                    ok = False
            elif not recover_one(arm, piper, args):
                ok = False
            elif not (args.status_only or args.keep_enable):
                print(f"[{arm}] 6) 下使能")
                if not ensure_disable(piper):
                    ok = False
        except KeyboardInterrupt:
            print(f"\n[{arm}] 收到 Ctrl+C：停止下发，**保持使能**（避免二次坠落）")
            print(f"       当前：{angles(piper)}  {arm_status_line(piper)}")
            print("       需要断电请直接断 24V 或按示教器急停。")
            ok = False
        finally:
            try:
                piper.DisconnectPort()
            except Exception:  # noqa: BLE001
                pass

    print("\n" + "=" * 66)
    if args.status_only:
        print("状态读取完成（只读，未动任何关节）" if ok else "状态读取有异常，看上面 [FAIL]")
    else:
        print("恢复完成" if ok else "恢复未全部成功，看上面 [FAIL]/[WARN]")
    return 0 if ok else 2


if __name__ == "__main__":
    sys.exit(main())
