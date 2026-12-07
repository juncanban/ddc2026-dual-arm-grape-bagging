#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""DexHand021S 单动作测试：三指各 +N°、旋转关节 +M°（默认 +10° / +5°）。

独立程序，不走 Web 控制台。复用同目录 `control_fingers.py` 的 `Hand` 类
（SDK 加载、Linux 依赖预加载、限位/故障/自动急停都在里面，不重复实现）。

「同时」的实现方式：CAN 是串行总线，真同时不可能。这里把四条目标指令
**背靠背连续下发**（只留最小指令间隔 cmd_gap=80 ms），下发完再统一等到位，
比逐个 move_to 等待更接近同时，整体动作约 1 s 内完成。

用法：
  python3 cli/hand/hand_nudge.py                    # 三指 +10°、旋转 +5°
  python3 cli/hand/hand_nudge.py --home             # 分段回零（指1 2°/指2·3 0°/旋转 20°）
  python3 cli/hand/hand_nudge.py --df 5 --dr 2      # 自定义增量
  python3 cli/hand/hand_nudge.py --dry-run          # 只打印计划，不发任何运动指令
  python3 cli/hand/hand_nudge.py --release          # 动作后零力矩释放（默认保持）
  python3 cli/hand/hand_nudge.py --no-enable        # 已使能时跳过使能微动
  python3 cli/hand/hand_nudge.py --json out.json    # 结果写 JSON（供集成调用）

动作前默认**强制清故障**（故障未清时固件会忽略控制指令），`--no-clear` 可跳过。

前置：ZLG USBCANFD 盒子空闲（**先停掉 bagging_console.py 等占用 CAN 的程序**）。
"""
import argparse
import importlib.util
import json
import math
import os
import sys
import time
from pathlib import Path
from types import SimpleNamespace

HERE = Path(__file__).resolve().parent

# 零位姿态：官方 reset_joints 的初始位置，但手指1 取 2° 而不是 0°
# （实测 0° 会顶在机械零位，回零瞬间三指同时 EE 堵转，固件 27143）
HOME_POSE = {1: 2.0, 2: 0.0, 3: 0.0, 4: 20.0}
HOME_STEP = 8.0        # 回零单步最大角度（一次拉回会过载）
HOME_GAP = 0.02        # 每轮步间附加间隔（_send 内部还有 cmd_gap 兜底）


# --------------------------------------------------------------------------
# 定位并加载 control_fingers.py（本地 cli/hand/ 与板端 cli/ 平铺两种布局）
# --------------------------------------------------------------------------
def find_control_fingers(explicit=None):
    cands = []
    if explicit:
        cands.append(Path(explicit))
    cands += [HERE / "control_fingers.py",
              HERE.parent / "control_fingers.py",
              HERE.parent / "hand" / "control_fingers.py"]
    for p in cands:
        if p.is_file():
            return p
    raise FileNotFoundError(
        "找不到 control_fingers.py，试过：\n  " + "\n  ".join(str(c) for c in cands))


def load_control_fingers(path=None):
    """按文件路径导入 control_fingers，返回模块（含 Hand / NAME / FINGERS）。"""
    p = find_control_fingers(path)
    spec = importlib.util.spec_from_file_location("_piper_control_fingers", p)
    if spec is None or spec.loader is None:
        raise ImportError("无法加载 %s" % p)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


# --------------------------------------------------------------------------
# 构造 Hand 需要的 args 命名空间（字段对齐 control_fingers.main 的默认值）
# --------------------------------------------------------------------------
def make_args(**over):
    ns = dict(
        adapter="mini", device_id=None, rot_max=None, min_deg=None,
        max_current=None, csv=None, json=None, keys=None, gap=0.6,
        cmd_gap=0.08, delay=10, settle=1.2, engage_step=1.0,
        auto_estop=True, estop_on_stall=False, clear_before_move=False,
        keep_hold=True,          # 默认动作后保持，不自动零力矩
        no_home_on_exit=True, startup_home=False, step=5.0, no_clear=True,
    )
    ns.update(over)
    return SimpleNamespace(**ns)


def open_hand(cf_path=None, **over):
    """加载 control_fingers 并建立 Hand 连接。返回 (mod, hand)。"""
    mod = load_control_fingers(cf_path)
    hand = mod.Hand(make_args(**over))
    return mod, hand


# --------------------------------------------------------------------------
# 运动前清故障
# --------------------------------------------------------------------------
def clear_all_faults(hand, mod, rounds=3, verbose=True):
    """运动前强制清错（不检查当前是否有故障）。

    故障状态下固件会直接忽略控制指令，所以每次动作前都清一遍。
    注意 SDK 的 get_error_code 是「最后一次错误事件」的缓存，进程内可能
    不归零（固件 27143 实测），因此只清不拦：清完仍有 0x08 会额外等 3 s
    再补清一次，然后如实告警继续。
    """
    FINGERS, NAME = mod.FINGERS, mod.NAME
    before = {fid: (hand.snap(fid)["err"] or 0) for fid in FINGERS}
    if verbose:
        bad = [f for f, e in before.items() if e]
        print("\n[清故障] 清错前：%s" % (
            "四关节全 0" if not bad else
            ", ".join("%s=%s" % (NAME[f], mod.decode_err(before[f])) for f in bad)))
    after = before
    for rnd in range(rounds):
        try:
            hand.clear_error(quiet=True)
        except Exception as exc:  # noqa: BLE001
            if verbose:
                print("    ! 第 %d 轮清错失败: %s" % (rnd + 1, exc))
        time.sleep(0.2)
        after = {fid: (hand.snap(fid)["err"] or 0) for fid in FINGERS}
        if not any(after.values()):
            break
        if any(e & 0x08 for e in after.values()):
            # 堵转后固件需约 3 s 才重新接受指令（说明书 4.7）
            time.sleep(3.0)
    if verbose:
        left = [f for f, e in after.items() if e]
        if left:
            print("    ! 清错后仍读到：%s（可能是 SDK 故障码缓存残留；"
                  "若动作不响应请断电重启灵巧手）" % ", ".join(
                      "%s=%s" % (NAME[f], mod.decode_err(after[f])) for f in left))
        else:
            print("    ✓ 四关节故障码已清")
    return before, after


# --------------------------------------------------------------------------
# 核心动作：三指 +df，旋转 +dr（近似同时）
# --------------------------------------------------------------------------
def nudge(hand, mod, df=10.0, dr=5.0, settle_max=3.5, do_enable=True,
          clear_faults=True):
    FINGERS, NAME = mod.FINGERS, mod.NAME
    delta_of = {1: df, 2: df, 3: df, 4: dr}

    def targets():
        out = {}
        for fid in FINGERS:
            cur = hand.deg(fid)
            if cur is None:
                raise RuntimeError("读不到 %s 当前角度（CAN 应答异常）" % NAME[fid])
            want = max(hand.mindeg[fid], min(hand.maxdeg[fid], cur + delta_of[fid]))
            out[fid] = (cur, want)
        return out

    # 故障未清时固件会忽略控制指令，所以动作前先清
    if clear_faults:
        clear_all_faults(hand, mod)

    plan = targets()
    if do_enable and not hand.enabled:
        print("\n[使能] 未使能，先上使能（含 ±%g° 微动）..." % hand.args.engage_step)
        hand.enable()
        plan = targets()          # 使能微动会改变实际角度，重新取基准
    if hand.estopped:
        raise RuntimeError("急停锁定中，先清错并按 e 解除（或 --release 后重试）")

    print("\n[下发] 四条目标连续发送（指令间隔 %.0f ms）..." % (hand.args.cmd_gap * 1000))
    for fid in FINGERS:
        hand._clear_if_needed(fid)
        hand._send(fid, plan[fid][1])
        hand.target[fid] = plan[fid][1]
        print("    → %s 目标 %.1f° (arg1=%d)" %
              (NAME[fid], plan[fid][1], int(round(plan[fid][1] * 10))))

    t0 = time.time()
    snap = {}
    while time.time() - t0 < settle_max:
        snap = {fid: hand.snap(fid) for fid in FINGERS}
        done = all(snap[f]["deg"] is not None and abs(snap[f]["deg"] - plan[f][1]) <= 1.5
                   for f in FINGERS)
        if done and time.time() - t0 > 0.15:
            break
        time.sleep(0.05)
    cost = time.time() - t0
    if not snap:
        snap = {fid: hand.snap(fid) for fid in FINGERS}

    rows, all_ok = [], True
    for fid in FINGERS:
        cur0, want = plan[fid]
        s = snap[fid]
        act = s["deg"]
        dev = None if act is None else act - want
        ok = act is not None and abs(dev) <= 1.5
        all_ok = all_ok and ok
        rows.append(dict(fid=fid, name=NAME[fid], before=cur0, target=want,
                         actual=act, dev=dev, cur=s["cur"], temp=s["temp"],
                         err=s["err"], ok=ok))
    return dict(rows=rows, ok=all_ok, elapsed=cost,
                enabled=hand.enabled, estopped=hand.estopped)


def home_hand(hand, mod, step_max=HOME_STEP, settle_max=10.0,
              do_enable=True, clear_faults=True):
    """分段回零到 HOME_POSE（手指1 2° / 指2·3 0° / 旋转 20°）。

    不用官方 reset_joints：实测它从握紧位置一次性拉回 0°，69 ms 后三指
    同时 EE 堵转（0° 顶手指1 机械零位）。这里每步 ≤step_max，多关节交织
    推进（每轮每个关节各走一步），整体同时收敛且不冲过载。
    """
    FINGERS, NAME = mod.FINGERS, mod.NAME
    if clear_faults:
        clear_all_faults(hand, mod)

    before = {}
    for fid in FINGERS:
        cur = hand.deg(fid)
        if cur is None:
            raise RuntimeError("读不到 %s 当前角度（CAN 应答异常）" % NAME[fid])
        before[fid] = cur

    if do_enable and not hand.enabled:
        print("\n[使能] 未使能，先上使能（含 ±%g° 微动）..." % hand.args.engage_step)
        hand.enable()
        for fid in FINGERS:
            cur = hand.deg(fid)
            if cur is not None:
                before[fid] = cur
    if hand.estopped:
        raise RuntimeError("急停锁定中，先清错并按 e 解除（或 --release 后重试）")

    # 每个关节拆成 n 步，交织下发
    steps = {}
    for fid in FINGERS:
        d = HOME_POSE[fid] - before[fid]
        n = max(1, int(math.ceil(abs(d) / step_max)))
        steps[fid] = [before[fid] + d * (i + 1) / n for i in range(n)]

    nround = max(len(v) for v in steps.values())
    print("\n[回零] 目标 %s，分 %d 轮（每步 ≤%g°）..." % (
        " / ".join("%s %.1f°" % (NAME[f], HOME_POSE[f]) for f in FINGERS),
        nround, step_max))
    t0 = time.time()
    for i in range(nround):
        line = []
        for fid in FINGERS:
            if i < len(steps[fid]):
                hand._send(fid, steps[fid][i])
                hand.target[fid] = steps[fid][i]
                line.append("%s %.1f°" % (NAME[fid], steps[fid][i]))
        print("    第 %d/%d 轮: %s" % (i + 1, nround, "  ".join(line)))
        time.sleep(HOME_GAP)

    # 等到位
    snap = {}
    while time.time() - t0 < settle_max:
        snap = {fid: hand.snap(fid) for fid in FINGERS}
        if all(snap[f]["deg"] is not None
               and abs(snap[f]["deg"] - HOME_POSE[f]) <= 1.5 for f in FINGERS):
            break
        time.sleep(0.05)
    cost = time.time() - t0
    if not snap:
        snap = {fid: hand.snap(fid) for fid in FINGERS}

    rows, all_ok = [], True
    for fid in FINGERS:
        s = snap[fid]
        act = s["deg"]
        dev = None if act is None else act - HOME_POSE[fid]
        ok = act is not None and abs(dev) <= 1.5
        all_ok = all_ok and ok
        rows.append(dict(fid=fid, name=NAME[fid], before=before[fid],
                         target=HOME_POSE[fid], actual=act, dev=dev,
                         cur=s["cur"], temp=s["temp"], err=s["err"], ok=ok))
    return dict(rows=rows, ok=all_ok, elapsed=cost,
                enabled=hand.enabled, estopped=hand.estopped)


def format_report(res, mod):
    mod_name = getattr(mod, "decode_err", lambda c: "-")
    print("\n--- 动作结果（%.2f s）---" % res["elapsed"])
    print("    %-8s %8s %8s %8s %8s %8s %6s  %s" %
          ("关节", "动作前°", "目标°", "实测°", "偏差°", "电流mA", "温度℃", "判定"))
    for r in res["rows"]:
        print("    %-8s %8.1f %8.1f %8s %8s %8s %6s  %s %s" % (
            r["name"], r["before"], r["target"],
            "%.2f" % r["actual"] if r["actual"] is not None else "--",
            "%+.2f" % r["dev"] if r["dev"] is not None else "--",
            r["cur"] if r["cur"] is not None else "--",
            r["temp"] if r["temp"] is not None else "--",
            "✓" if r["ok"] else "⚠",
            "" if not r["err"] else mod_name(r["err"])))
    bad = [r for r in res["rows"] if r["err"]]
    if bad:
        print("    ! 有故障：%s（已尝试清错）" % ", ".join(
            "%s=%s" % (r["name"], mod_name(r["err"])) for r in bad))
    print("    总结：%s" % ("四关节全部到位" if res["ok"] else "存在未到位关节，见上表"))
    return res["ok"]


# --------------------------------------------------------------------------
# CLI
# --------------------------------------------------------------------------
def main():
    ap = argparse.ArgumentParser(
        description="DexHand021S 单动作/回零：三指各 +df°、旋转关节 +dr°（默认 10/5）；"
                    "--home 分段回零")
    ap.add_argument("--df", type=float, default=10.0, help="手指1/2/3 增量角度（默认 10）")
    ap.add_argument("--dr", type=float, default=5.0, help="旋转关节增量角度（默认 5）")
    ap.add_argument("--adapter", choices=["mini", "200u", "lys"], default="mini")
    ap.add_argument("--device-id", type=int, default=None)
    ap.add_argument("--settle-max", type=float, default=3.5, help="全部到位的等待上限秒")
    ap.add_argument("--cmd-gap", type=float, default=0.08, help="指令最小间隔秒")
    ap.add_argument("--home", action="store_true",
                    help="回零：分段回到零位（手指1 2° / 指2·3 0° / 旋转 20°）")
    ap.add_argument("--no-clear", dest="clear_faults", action="store_false",
                    help="动作前不清故障（默认先强制清错）")
    ap.add_argument("--no-enable", dest="do_enable", action="store_false",
                    help="已使能时跳过使能流程（避免多余微动）")
    ap.add_argument("--release", action="store_true",
                    help="动作结束后零力矩释放（默认保持位置）")
    ap.add_argument("--dry-run", action="store_true", help="只打印计划，不发任何运动指令")
    ap.add_argument("--cf", default=None, help="control_fingers.py 路径（默认自动查找）")
    ap.add_argument("--json", default=None, help="结果写入 JSON")
    args = ap.parse_args()

    print("=" * 64)
    if args.home:
        print("DexHand021S 回零（分段）：%s" % " / ".join(
            "关节%s %.1f°" % (k, v) for k, v in sorted(HOME_POSE.items())))
    else:
        print("DexHand021S 单动作测试：三指 %+g° / 旋转 %+g°" % (args.df, args.dr))
    print("=" * 64)

    mod, hand = open_hand(args.cf, adapter=args.adapter, device_id=args.device_id,
                          cmd_gap=args.cmd_gap)
    rc = 0
    try:
        hand.status("动作前")
        if args.dry_run:
            print("\n[dry-run] 计划：")
            for fid in mod.FINGERS:
                cur = hand.deg(fid)
                if args.home:
                    want = HOME_POSE[fid]
                    note = "（分段回零，每步 ≤%g°）" % HOME_STEP
                else:
                    d = args.dr if fid == 4 else args.df
                    want = max(hand.mindeg[fid], min(hand.maxdeg[fid], (cur or 0) + d))
                    note = ""
                print("    %s %s° → %.1f°（限位 %.0f~%.0f）%s" % (
                    mod.NAME[fid], "%.1f" % cur if cur is not None else "--",
                    want, hand.mindeg[fid], hand.maxdeg[fid], note))
            print("\n[dry-run] 未发送任何运动指令。")
            return 0

        if args.home:
            res = home_hand(hand, mod, settle_max=max(args.settle_max, 10.0),
                            do_enable=args.do_enable, clear_faults=args.clear_faults)
        else:
            res = nudge(hand, mod, args.df, args.dr,
                        settle_max=args.settle_max, do_enable=args.do_enable,
                        clear_faults=args.clear_faults)
        ok = format_report(res, mod)
        rc = 0 if ok else 2

        if args.release:
            print("\n[释放] --release：零力矩下使能 ...")
            hand.disable()
        else:
            print("\n[保持] 手指保持在目标位置（--release 可零力矩释放）")

        if args.json:
            out = dict(ok=res["ok"], elapsed=res["elapsed"], mode="home" if args.home else "nudge",
                       df=args.df, dr=args.dr, device_id=hand.dev, firmware=hand.fw,
                       joints=[{k: v for k, v in r.items()} for r in res["rows"]])
            p = Path(args.json).resolve()
            p.parent.mkdir(parents=True, exist_ok=True)
            p.write_text(json.dumps(out, ensure_ascii=False, indent=2), encoding="utf-8")
            print("    JSON -> %s" % p)
    except KeyboardInterrupt:
        print("\n[中断] Ctrl+C：零力矩兜底 ...")
        try:
            hand.force_release()
        except Exception:  # noqa: BLE001
            pass
        rc = 130
    except Exception as exc:  # noqa: BLE001
        print("\n[FAIL] %s: %s" % (type(exc).__name__, exc))
        rc = 1
    finally:
        hand.close()
        print("[done] 已关闭状态上报与监听。")
    return rc


if __name__ == "__main__":
    sys.exit(main())
