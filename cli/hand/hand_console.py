#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""DexHand021 S 三指灵巧手 · 三指并拢调试控制台（行命令，回车提交）。

目的：为「三指并拢夹紧」（水果套袋聚口动作的最终目标姿态）做调试。
调试阶段只需要：
  - 三个手指的角度**可分别可整体调节**（点动 / 绝对到位）
  - 并拢后**保持握紧不掉力**（驱动位置保持，靠真实微动进入）
  - 键盘命令自由组合：上使能 / 回零 / 清错 / 急停 / 强制释放 / 状态

复用说明：直接 import 同目录 control_fingers.py 里经过 2026-12-06 实测的
Hand 类（0x44 关节位置模式、±微动上使能保持、堵转清错+等3s、自动急停、
机械零位下限 2,0,0,0 等），本脚本只提供行命令外壳，不重复实现协议细节。

命令（回车提交，大小写均可）：
  e            上使能（±1° 微动真正进入保持；急停锁定也按 e 解除）
  d            下使能（零力矩，手指可徒手掰动）
  x            **急停**（四关节立即零力矩 + 锁定）
  f            **强制释放**（连发 3 轮零力矩 + 清错，卡死兜底）
  c            清错
  s            打印四关节状态（角度/电流/速度/温度/故障码）
  0            回零 = 官方初始姿态 reset_joints（手指 0~1°、旋转关节 20°）
  z            全关节发 0°（旋转关节 0° 会让手指贴近相邻手指，慎用）
  hold         重新上使能/保持（对四关节再做 ±1° 微动回位，进入保持）
  step X       设置点动步长（默认 5°，范围 0.5~30）
  1 + / 1 -    手指1 ±step 点动（2 / 3 同理；1 也可写成 f1）
  1 45         手指1 绝对到位 45°（软限位自动夹紧）
  r + / r -    旋转关节 ±step 点动（r 20 = 绝对 20°；r 即手指4）
  g            **三指并拢**：三指同时弯到上次并拢角度（默认 60°）
  g 60         三指全部弯到 60°
  g 60 55 50   三指分别弯到 60/55/50°（1/2/3 各不同）
  o            张开（三指回到各自角度下限，旋转关节不动）
  q            安全退出（回官方初始姿态 → 失能 → 零力矩兜底）
  qh           **退出但保持握紧**（不回零、不发零力矩，手保持当前夹紧状态）
  h            帮助

保持不掉力的原理（control_fingers.py 实测结论 #2/#9）：
  驱动只有做过「真实运动」才进入位置保持；只发「目标=当前角度」不出力。
  所以 e / hold / 每次点动 / g 并拢之后手指都是掰不动的。
  判断是否保持请用手掰，不要看电流（手指电流读数常恒 0）。
  qh 退出后手保持夹紧；下次要释放：重开本脚本按 f，或直接断电。

安全边界（继承 control_fingers.py）：
  - 每次启动默认强制「清错 3 轮 + 回官方初始姿态」（手指会动，约 3 s）；
    --no-startup-home 可跳过（旋转关节卡死、只想读状态时用）。
  - 角度软件限位：手指 [min,75°]（手指1 下限 2°，发 0° 会顶死堵转），旋转 [0,108°]。
  - 堵转(0x08)：自动清错 + 等 3 s；--estop-on-stall 可改为急停锁定。
  - 任意退出路径默认零力矩兜底；qh / --keep-hold 例外。

用法（开发机仓库根目录执行）：
  python cli/hand/hand_console.py                    # 交互调试
用法（板端 RDK X5，~/piper_test/ 下执行，cli/ 为平铺布局）：
  LD_LIBRARY_PATH=$PWD/sdk/dexrobot/dexhand_sdk_python/cpp/sdk/lib/linux/aarch64:$PWD/sdk/dexrobot/dexhand_sdk_cpp/lib/linux/aarch64 \
  PYTHONPATH=$PWD/sdk/dexrobot/dexhand_sdk_python \
  rdk_x5/.venv/bin/python3 cli/hand_console.py
  python cli/hand/hand_console.py --grasp 55         # 并拢默认角度改 55°
  python cli/hand/hand_console.py --exec "e, g 60, s, qh"   # 脚本化回放（逗号分隔）
  python cli/hand/hand_console.py --no-startup-home  # 跳过启动强制复位
  python cli/hand/hand_console.py --max-current 400  # 调高最大输出电流（默认250，裕量小易堵转）

非交互一键并拢示例（脚本/复现用）：
  python cli/hand/hand_console.py --exec "e, g 60, s, qh"
  python cli/hand/hand_console.py --exec "e, g 60, hold, s, qh"   # 夹紧后补一次保持
"""
import argparse
import sys
import time

import os

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)

# 复用实测过的 Hand 类与常量（import 时会完成 SDK/dll 初始化）
from control_fingers import (  # noqa: E402
    FINGERS, NAME, DEFAULT_MAX, DEFAULT_MIN, OFFICIAL_HOME, decode_err, Hand,
)

HELP = """
命令（回车提交，大小写均可）：
  e            上使能（±1° 微动进入保持；解除急停锁定也按 e）
  d            下使能（零力矩，手指可徒手掰动）
  x            **急停**（零力矩 + 锁定）      f  **强制释放**（卡死兜底）
  c            清错                          s  状态（角度/电流/温度/故障）
  0            回零 = 官方初始姿态（手指 0~1°、旋转关节 20°）
  z            全关节发 0°（旋转关节 0° 会让手指贴在一起，慎用）
  hold         重新进入保持（四关节 ±1° 微动回位）
  step X       设置点动步长（当前 {step}°）
  1 + / 1 -    手指1 ±{step}° 点动（2 / 3 同理）
  1 45         手指1 绝对到位 45°
  r + / r -    旋转关节 ±{step}° 点动（r 20 = 绝对 20°）
  g            **三指并拢**（三指同时弯到上次并拢角度，默认 {grasp}°）
  g 60         三指全部到 60°
  g 60 55 50   三指分别到 60/55/50°（指1/指2/指3）
  o            张开（三指回各自角度下限）
  q            安全退出（回官方初始 → 失能 → 零力矩兜底）
  qh           **退出但保持握紧**（不回零、不发零力矩）
  h            帮助

提示：
  * 保持不掉力：e / hold / 点动 / g 之后驱动都处于位置保持（掰不动）。
    判断保持请用手掰，不要看电流（手指电流读数常恒 0）。
  * 堵转(0x08)常见原因：目标低于机械零位（手指1 约 2°）、手指互顶、指令连发。
    脚本会自动清错并等 3 s；仍不行按 f 强制释放，再不行断电等 5 s 重启。
  * 卡死时：x 急停（零力矩，可徒手掰开）→ c 清错 → e 恢复点动。
""".strip()


def parse_move(tok):
    """'+'/'-'/'数字' -> 相对/绝对角度；其余返回 None。"""
    if tok in ("+", "-"):
        return ("rel", 1.0 if tok == "+" else -1.0)
    try:
        return ("abs", float(tok))
    except ValueError:
        return None


def main():
    ap = argparse.ArgumentParser(description="DexHand021 S 三指并拢调试控制台（行命令）")
    ap.add_argument("--step", type=float, default=5.0, help="点动步长（默认 5°）")
    ap.add_argument("--grasp", type=float, default=60.0,
                    help="三指并拢默认角度（默认 60°，g 无参数时使用）")
    ap.add_argument("--rot-max", type=float, default=None,
                    help="旋转关节角度上限（默认按手册 108°；SDK 注释允许到 160）")
    ap.add_argument("--settle", type=float, default=1.2, help="单次到位等待上限秒")
    ap.add_argument("--delay", type=int, default=10, help="SDK exec_delay 毫秒")
    ap.add_argument("--adapter", choices=["mini", "200u", "lys"], default="mini")
    ap.add_argument("--device-id", type=int, default=None)
    ap.add_argument("--cmd-gap", type=float, default=0.08,
                    help="任意两条指令最小间隔秒（默认 0.08，防连发堆积）")
    ap.add_argument("--clear-before-move", action="store_true",
                    help="每条运动前都清错（默认只在有故障时清）")
    ap.add_argument("--engage-step", type=float, default=1.0, help="上使能微动幅度（默认 1°）")
    ap.add_argument("--estop-on-stall", action="store_true",
                    help="堵转时也急停锁定（默认只告警+清错+等 3 s）")
    ap.add_argument("--min-deg", default=None,
                    help='各关节角度下限，逗号分隔"指1,指2,指3,旋转"，默认 "2,0,0,0"')
    ap.add_argument("--max-current", type=int, default=None,
                    help="最大输出电流 mA（全局设置 0x65，范围 200~500，默认 250）")
    ap.add_argument("--no-auto-estop", dest="auto_estop", action="store_false",
                    help="关闭自动急停（故障/超温/超流）")
    ap.add_argument("--keep-hold", action="store_true",
                    help="默认退出保持握紧（等效每次 qh；默认退出走零力矩兜底）")
    ap.add_argument("--no-startup-home", dest="startup_home", action="store_false",
                    help="跳过启动强制清错+回官方初始姿态")
    ap.set_defaults(auto_estop=True, startup_home=True)
    ap.add_argument("--exec", dest="exec_cmds", default=None,
                    help='非交互回放，逗号分隔，如 "e, g 60, s, qh"')
    ap.add_argument("--csv", default=None, help="把每条指令与电流写入 CSV")
    args = ap.parse_args()

    # 兜底：control_fingers.Hand 会直接读取若干 args.xxx 属性。本控制台只暴露
    # 常用参数，这里补齐其余属性的默认值，避免 Namespace 缺属性崩溃
    # （也防止以后 control_fingers.py 新增读取项时又要改一遍）。
    for _k, _v in {"rot_max": None, "no_home_on_exit": False, "json": None,
                   "keys": None, "gap": 0.6}.items():
        if not hasattr(args, _k):
            setattr(args, _k, _v)

    hand = Hand(args)
    grasp_deg = args.grasp
    print(HELP.format(step="%g" % args.step, grasp="%g" % grasp_deg))
    print("快捷流程：e 上使能 → g 三指并拢（g 60 / g 60 55 50 可调）→ s 状态 → "
          "qh 退出保持握紧；卡死 x 急停 → c 清错 → e 恢复\n")

    def do_grasp(parts):
        nonlocal grasp_deg
        degs = [float(p) for p in parts] if parts else []
        if not degs:
            degs = [grasp_deg]
        if len(degs) == 1:
            degs = degs * 3
        if len(degs) != 3:
            print("    ✗ 用法：g [X] 或 g X1 X2 X3（指1 指2 指3）")
            return
        grasp_deg = degs[0] if len(set(degs)) == 1 else sum(degs) / 3.0
        print("    → 三指并拢：指1 %.1f° 指2 %.1f° 指3 %.1f° ..." % tuple(degs))
        if not hand.enabled:
            print("    ✗ 未使能：请先按 e 上使能")
            return
        # 逐指发送（脚本内部有 80ms 指令节流），再逐指等到位
        for fid, deg in zip((1, 2, 3), degs):
            hand.move_to(fid, deg, tag="并拢")
        print("    ✓ 并拢指令完成。请用手掰确认保持（掰不动=保持成功）；"
              "若某指被顶住堵转，脚本已自动清错等 3 s，可调小角度或 g 分别指定")

    def do_finger(fid, parts, tag="点动"):
        pm = parse_move(parts[0]) if parts else None
        if pm is None:
            print("    ✗ 用法：%d + / %d - / %d 角度" % (fid, fid, fid))
            return
        kind, val = pm
        if not hand.enabled:
            print("    ✗ 未使能：请先按 e 上使能")
            return
        if kind == "rel":
            hand.jog(fid, val * args.step)
        else:
            hand.move_to(fid, val, tag=tag)

    def do_rot(parts):
        if not parts:
            print("    ✗ 用法：r + / r - / r 角度")
            return
        do_finger(4, parts, tag="旋转")

    def do_open():
        if not hand.enabled:
            print("    ✗ 未使能：请先按 e 上使能")
            return
        for fid in (1, 2, 3):
            hand.move_to(fid, hand.mindeg[fid], tag="张开")
        print("    ✓ 三指已回下限（旋转关节保持不动）")

    def quit_exit(keep_hold):
        if keep_hold:
            print("\n[退出] qh：保持当前夹紧状态退出（不回零、不发零力矩）")
            hand.args.keep_hold = True
        else:
            print("\n[退出] 先回官方初始姿态再失能 ...")
            if hand.enabled:
                hand.home()
                hand.disable()
        return True

    def handle(line):
        """执行一条命令；返回 True 表示要退出。"""
        parts = line.strip().split()
        if not parts:
            return False
        cmd = parts[0].lower()
        rest = parts[1:]
        if cmd in ("e", "enable"):
            hand.enable()
        elif cmd in ("d", "disable"):
            hand.disable()
        elif cmd in ("x", "estop"):
            hand.estop("手动急停（命令）")
        elif cmd in ("f", "free"):
            hand.force_release()
        elif cmd in ("c", "clear"):
            hand.clear_error()
        elif cmd in ("s", "status"):
            hand.status()
        elif cmd in ("0", "home"):
            hand.home()
        elif cmd == "r":
            do_rot(rest)
        elif cmd in ("z", "zero"):
            hand.zero_all()
        elif cmd == "hold":
            print("    → 重新进入保持（四关节 ±1° 微动回位）...")
            hand.enable()
        elif cmd == "step":
            if rest and rest[0].replace(".", "", 1).isdigit():
                v = float(rest[0])
                args.step = max(0.5, min(30.0, v))
                print("    ✓ 步长 = %g°" % args.step)
            else:
                print("    ✗ 用法：step X（0.5~30，当前 %g）" % args.step)
        elif cmd in ("1", "f1"):
            do_finger(1, rest)
        elif cmd in ("2", "f2"):
            do_finger(2, rest)
        elif cmd in ("3", "f3"):
            do_finger(3, rest)
        elif cmd in ("4", "f4", "rot"):
            do_rot(rest)
        elif cmd in ("g", "grasp"):
            do_grasp(rest)
        elif cmd in ("o", "open"):
            do_open()
        elif cmd == "qh":
            return quit_exit(keep_hold=True)
        elif cmd in ("q", "quit", "exit"):
            return quit_exit(keep_hold=args.keep_hold)
        elif cmd in ("h", "help", "?"):
            print(HELP.format(step="%g" % args.step, grasp="%g" % grasp_deg))
        else:
            print("    ? 未知命令 %r，按 h 看帮助" % cmd)
        return False

    # ---- 主循环 ----
    scripted = None
    if args.exec_cmds:
        scripted = [c.strip() for c in args.exec_cmds.split(",") if c.strip()]
    try:
        if args.startup_home:
            hand.startup_reset()
            hand.status("启动强制复位后的状态")
        else:
            print("\n[启动] --no-startup-home：跳过强制清错/回零（本次不发运动指令）")
            hand.status("启动状态（未发任何运动指令）")

        done = False
        while not done:
            if scripted is not None:
                if not scripted:
                    break
                line = scripted.pop(0)
                print("\n[回放] > %s" % line)
                time.sleep(0.4)
            else:
                try:
                    line = input("hand> ").strip()
                except EOFError:
                    break
            if not line:
                continue
            try:
                done = handle(line)
            except Exception as exc:  # noqa: BLE001
                print("    ! 命令执行出错: %s（继续，手未失能）" % exc)
        hand.status("退出前状态")
    except KeyboardInterrupt:
        print("\n[退出] Ctrl+C：急停兜底")
        try:
            hand.estop("Ctrl+C")
        except Exception:  # noqa: BLE001
            pass
    finally:
        hand.close()
        print("[done] 已关闭状态上报与监听。")
    return 0


if __name__ == "__main__":
    try:
        code = main()
    except KeyboardInterrupt:
        print("\n[退出] Ctrl+C")
        code = 130
    except Exception as exc:  # noqa: BLE001
        print("FATAL %s: %s" % (type(exc).__name__, exc))
        code = 1
    sys.stdout.flush()
    os._exit(code)
