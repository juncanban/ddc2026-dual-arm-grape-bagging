#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""piper_console.py — PiPER 极简数字键盘控制台（启动即「测试模式」）。

设计来源：2026-12-07 用户给出的交互日志 + 数字键盘键位图。
一句话：**调试全程只用数字键盘，底部常驻键位提示，无需记忆；日志也极简。**

    $ python piper_console.py
    [a1] 使能 6/6 ok · [a2] 使能 6/6 ok
    [a1] 回零 ok · [a2] 回零 ok · [g] 50mm ok · [h] 标定加载 ok
    ┌──────────────────────────────────────────────────────────┐
    │ 测试模式 · a1 臂1 · J1 · 步长 1.0°                        │
    │ J1 0.0 J2 0.0 J3 0.0 J4 0.0 J5 0.0 J6 0.0 | 0x00         │
    ├──────────────────────────────────────────────────────────┤
    │ 1-6 选轴  +/- 点动  . 步长  7 状态  8 基准  9 跑流程     │
    │ Enter 存点  0 软急停  * / 切设备  NumLock/Esc 安全退出   │
    │ 轴序 臂=J1..J6(1-6) 手=f1 f2 f3 r(1-4) 夹爪=行程(1)    │
    │ 步长 . 循环 0.1→1→5→10   故障: +清错重试 -跳过 0急停   │
    └──────────────────────────────────────────────────────────┘

键位（单键即响应，不用回车）：
    NumLock / Esc / q   安全退出（保持位 → 下使能 → 夹爪 50mm 复位 → 释放 CAN）
    /  *                切设备 ◀ / ▶      a1 臂1 → a2 臂2 → g 夹爪 → h 灵巧手
    1  2  3  4  5  6    选轴（臂 = J1..J6；灵巧手 = f1 f2 f3 r 只用 1-4；夹爪 = 行程只用 1）
    -  +                点动 ∓step / ±step
    .                   步长循环 0.1° → 1° → 5° → 10°（夹爪单位 mm；步长按设备各自记忆）
    7                   状态一行（不刷屏）
    8                   回基准位（当前设备：臂=六轴 0 / 夹爪=50mm / 手=官方初始位）
    9                   跑流程（先确认：Enter=是，0=取消），8 步，读 flow.json
    Enter               把当前设备的当前位姿存进 flow.json
    0                   软急停：停发 + 清错 + 保持使能原地保位（**不下使能、不掉力**）

故障模式（跑流程某步失败时自动变键，屏幕会提示）：
    +  清错重试该步     -  跳过本步继续     0  急停中止流程

关于两处刻意的安全偏离（与用户手写日志字面不同，按 2026-12-06 实测结论）：
  1) 日志写「0 = 软急停（刹车+清错+掉力）」。实测：**失能即失去力矩保持，
     伸展姿态会下坠**，所以默认 0 只停发+清错+保持使能保位，不掉力；
     确需掉力请加 --estop-drop（改走硬急停）。
  2) 日志写「NumLock 保持位、下使能」。默认安全退出先让两臂回 0 位（收拢安全姿态）
     再下使能、夹爪复位 50mm；加 --exit-no-home 可保持当前位直接下使能（有下坠风险）。

实现：复用 cli/arm/arm_console.py 的 Console（两臂点动/回零/夹爪/使能）与
      cli/arm/dual_arm_flow.py 的 JimHandCmd（jim-hand 实测命令版灵巧手，
      含 0x08 故障码缓存残留屏蔽），不重复造 SDK/CAN 连接。
      两臂固定走 can_arm1 / can_arm2（udev 序列号绑定），**不要**再跑官方
      can_activate.sh / can_config.sh / deploy.sh can usb。

    --sim   完全不连 CAN / SDK，用内存假设备跑通全部交互（本地演示、自测、CI）。
            绝不会向机械臂/夹爪/灵巧手发任何指令。
    --plain 不用 ANSI 常驻面板（管道 / 不支持 VT 的终端），逐行极简输出。

用法（板端 RDK X5，仓库根 /root/piper_test）：
    cd /root/piper_test && rdk_x5/.venv/bin/python cli/arm/piper_console.py
    cd /root/piper_test && rdk_x5/.venv/bin/python cli/arm/piper_console.py --sim
    cd /root/piper_test && rdk_x5/.venv/bin/python cli/arm/piper_console.py --no-init --plain
    # 板子直连键盘 + 显示器时，用 --evdev 才能读到真正的 NumLock 键

前置：24V 供电、周围空旷、支架稳固、已退出松灵上位机、处于 CAN/从臂模式。
      两臂必须分开测：一次只驱动当前选中的一条臂，切设备用 * /。
"""
from __future__ import annotations

import argparse
import json
import os
import queue
import shutil
import sys
import threading
import time
import unicodedata
from pathlib import Path
from types import SimpleNamespace

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

import arm_console as AC  # noqa: E402  现成实现：Console / 灵巧手句柄 / workspace

# ---------------------------------------------------------------------------
# 键位与设备模型
# ---------------------------------------------------------------------------
DEVICES = ("a1", "a2", "g", "h")
DEV_LABEL = {"a1": "臂1", "a2": "臂2", "g": "夹爪", "h": "灵巧手"}
AXES = {
    "a1": ("J1", "J2", "J3", "J4", "J5", "J6"),
    "a2": ("J1", "J2", "J3", "J4", "J5", "J6"),
    "g": ("行程",),
    "h": ("f1", "f2", "f3", "r"),
}
STEPS = (0.1, 1.0, 5.0, 10.0)     # . 循环
STEP_START = 1                     # 默认 1.0
FLOW_FILE = HERE / "flow.json"

# 8 步固定流程（读 flow.json 的点位）
FLOW_STEPS = (
    ("init", "准备/使能"),
    ("a1.work", "a1→work"),
    ("a2.work", "a2→work"),
    ("hand.seq", "hand seq"),
    ("grip.close", "grip close"),
    ("grip.open", "grip open"),
    ("hand.home", "hand home"),
    ("home", "回零"),
)

DEFAULT_FLOW = {
    "version": 1,
    "note": "piper_console.py 点位文件。work=工作位六轴(度)，grip 单位 mm，hand 单位度。"
            "按 Enter 存点会覆盖对应字段；9 跑流程按 FLOW_STEPS 顺序读取。",
    "arm1": {"work": [-90.0, 0.0, -25.0, 30.0, 2.5, -0.5],
             "home": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]},
    "arm2": {"work": [0.0, 0.0, -45.0, 60.0, 10.0, -90.0],
             "home": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]},
    "grip": {"open": 50.0, "pick": 44.5, "close": 0.0},
    "hand": {"seq": [{"f1": 11.0, "f2": 10.0, "f3": 10.0, "r": 10.0}],
             "home": {"f1": 2.0, "f2": 0.0, "f3": 0.0, "r": 20.0}},
}


def load_flow(path: Path) -> dict:
    if not path.is_file():
        save_flow(DEFAULT_FLOW, path)
        return json.loads(json.dumps(DEFAULT_FLOW))
    try:
        d = json.loads(path.read_text(encoding="utf-8"))
    except Exception as exc:  # noqa: BLE001
        raise RuntimeError("flow.json 解析失败：%s" % exc)
    for k, v in DEFAULT_FLOW.items():
        d.setdefault(k, json.loads(json.dumps(v)))
    return d


def save_flow(d: dict, path: Path):
    path.write_text(json.dumps(d, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


# ---------------------------------------------------------------------------
# 极简屏幕：ANSI 滚动区 + 底部常驻面板（--plain 时退化为逐行输出）
# ---------------------------------------------------------------------------
def _width(s: str) -> int:
    return sum(2 if unicodedata.east_asian_width(c) in "WF" else 1 for c in s)


def _pad(s: str, width: int) -> str:
    return s + " " * max(0, width - _width(s))


PANEL_W = 62
PANEL_H = 9
_RULE = "─" * PANEL_W


class Screen:
    def __init__(self, ansi: bool = True):
        # 持有真实终端：真机后端会把 sys.stdout 换成日志 sink，面板不能跟着被吞
        self.out = sys.stdout
        self.ansi = bool(ansi and self.out.isatty())
        self.rows = shutil.get_terminal_size((80, 24)).lines
        self.scroll_end = max(1, self.rows - PANEL_H)
        self._plain_hint_printed = False

    def _write(self, s: str):
        self.out.write(s)
        self.out.flush()

    def _line(self, s: str):
        self._write(s + "\n")

    def start(self):
        if not self.ansi:
            return
        self._write("\x1b[2J\x1b[H")
        self._write("\x1b[1;%dr" % self.scroll_end)      # 日志只在上方滚动
        self._write("\x1b[%d;1H" % self.scroll_end)

    def log(self, msg: str = ""):
        self._line(msg)

    def note(self, msg: str):
        """按键反馈：一行，极简。"""
        self._line("屏幕: " + msg)

    def panel(self, lines: list[str]):
        if not self.ansi:
            if not self._plain_hint_printed:
                self._plain_hint_printed = True
                for ln in lines:
                    self._line(ln)
            return
        out = ["\x1b7", "\x1b[%d;1H" % (self.scroll_end + 1)]
        for ln in lines[:PANEL_H]:
            out.append("\x1b[2K" + ln)
        out.append("\x1b8")
        self._write("".join(out))

    def stop(self):
        if self.ansi:
            self._write("\x1b[r\x1b[%d;1H" % self.rows)


# ---------------------------------------------------------------------------
# 单键读取：Windows msvcrt / Linux termios raw / 管道 / 可选 evdev(NumLock)
# ---------------------------------------------------------------------------
def normalize_keys(text: str) -> list[str]:
    """--keys 回放串：数字与符号原样；| 或 E = Enter；~ 或 X = 安全退出。"""
    out = []
    for ch in text:
        if ch in ("|", "E"):
            out.append("ENTER")
        elif ch in ("~", "X"):
            out.append("~")
        elif ch in "0123456789/*-+.":
            out.append(ch)
        elif ch in "\r\n":
            out.append("ENTER")
    return out


class KeyReader:
    def __init__(self, keys_text: str = "", use_evdev: bool = False):
        self.q: queue.Queue = queue.Queue()
        self.on_key = None
        self._stop = threading.Event()
        if keys_text:
            for k in normalize_keys(keys_text):
                self.q.put(k)
            self.q.put("~")                     # 回放完自动安全退出
            self._thread = None
        else:
            self._thread = threading.Thread(target=self._stdin_loop, daemon=True)
            self._thread.start()
        if use_evdev:
            self._start_evdev()

    def _emit(self, key):
        if self.on_key:
            try:
                self.on_key(key)
            except Exception:  # noqa: BLE001
                pass
        self.q.put(key)

    @staticmethod
    def _translate(ch: str):
        if ch in "\r\n":
            return "ENTER"
        if ch == "\x03":
            return "CTRLC"
        if ch == "\x1b":
            return "ESC"
        if ch in "0123456789/*-+.":
            return ch
        if ch.lower() == "q":
            return "~"
        return None

    def _stdin_loop(self):
        is_tty = sys.stdin.isatty()
        fd = None
        old = None
        if is_tty and sys.platform.startswith("win"):
            import msvcrt
            while not self._stop.is_set():
                ch = msvcrt.getwch()
                if ch in ("\x00", "\xe0"):        # 功能键前缀，吞掉第二字节
                    try:
                        msvcrt.getwch()
                    except Exception:
                        pass
                    continue
                k = self._translate(ch)
                if k:
                    self._emit(k)
            return
        if is_tty:
            import termios
            import tty
            fd = sys.stdin.fileno()
            old = termios.tcgetattr(fd)
            tty.setraw(fd)
        try:
            while not self._stop.is_set():
                if is_tty:
                    ch = os.read(fd, 1).decode("utf-8", "replace")
                    if ch == "\x1b":              # 吞掉 Esc 序列（方向键 / 小键盘 application 模式）
                        import select
                        if select.select([fd], [], [], 0.02)[0]:
                            while select.select([fd], [], [], 0.01)[0]:
                                os.read(fd, 1)
                        self._emit("ESC")
                        continue
                else:
                    ch = sys.stdin.read(1)
                    if not ch:
                        self._emit("~")           # 管道输入结束 → 安全退出
                        return
                k = self._translate(ch)
                if k:
                    self._emit(k)
        except (OSError, ValueError):
            self._emit("~")
        finally:
            if old is not None:
                try:
                    import termios
                    termios.tcsetattr(fd, termios.TCSADRAIN, old)
                except Exception:  # noqa: BLE001
                    pass

    def _start_evdev(self):
        """可选：Linux 本地直连键盘时捕获真正的 NumLock / 小键盘按键。

        SSH 终端里键盘事件来自客户端主机，板端 /dev/input 读不到，此时用 Esc/q 代替。
        """
        try:
            import evdev
            from evdev import InputDevice, ecodes
        except Exception as exc:  # noqa: BLE001
            print("[WARN] --evdev 需要 python-evdev：%s（改用 Esc/q 退出）" % exc, flush=True)
            return
        names = {
            "KEY_NUMLOCK": "~", "KEY_ESC": "~",
            "KEY_KP1": "1", "KEY_KP2": "2", "KEY_KP3": "3", "KEY_KP4": "4",
            "KEY_KP5": "5", "KEY_KP6": "6", "KEY_KP7": "7", "KEY_KP8": "8",
            "KEY_KP9": "9", "KEY_KP0": "0", "KEY_KPPLUS": "+", "KEY_KPMINUS": "-",
            "KEY_KPDOT": ".", "KEY_KPENTER": "ENTER", "KEY_KPSLASH": "/",
            "KEY_KPASTERISK": "*",
        }
        code_map = {}
        for name, key in names.items():
            code = getattr(ecodes, name, None)
            if code is not None:
                code_map[code] = key
        kbs = []
        for p in evdev.list_devices():
            try:
                d = InputDevice(p)
                caps = d.capabilities().get(ecodes.EV_KEY, [])
                if getattr(ecodes, "KEY_NUMLOCK", -1) in caps:
                    kbs.append(d)
            except Exception:  # noqa: BLE001
                pass
        if not kbs:
            print("[WARN] 未找到带 NumLock 的键盘设备，仍用字符键（Esc/q 退出）", flush=True)
            return

        def loop(dev):
            try:
                for ev in dev.read_loop():
                    if ev.type == ecodes.EV_KEY and ev.value == 1 and ev.code in code_map:
                        self._emit(code_map[ev.code])
            except Exception:  # noqa: BLE001
                pass

        for d in kbs:
            threading.Thread(target=loop, args=(d,), daemon=True).start()
        print("[键位] evdev 已接入 %d 个键盘，NumLock 可直接安全退出" % len(kbs), flush=True)

    def get(self, timeout=None):
        return self.q.get(timeout=timeout)

    def stop(self):
        self._stop.set()


# ---------------------------------------------------------------------------
# 后端：SimBackend（不碰硬件） / RealBackend（复用 arm_console + JimHandCmd）
# ---------------------------------------------------------------------------
ARM_LIMITS = ((-175.0, 175.0), (-100.0, 100.0), (-150.0, 150.0),
              (-150.0, 150.0), (-120.0, 120.0), (-175.0, 175.0))
HAND_MIN = (2.0, 0.0, 0.0, 0.0)
HAND_MAX = (75.0, 75.0, 75.0, 108.0)
GRIP_MIN, GRIP_MAX = 0.0, 50.0


class _LogSink:
    """接住底层 SDK/Console 的所有 print，只落盘不占终端。"""

    def __init__(self, path: str):
        self.path = path

    def write(self, s):
        if self.path and s:
            try:
                with open(self.path, "a", encoding="utf-8") as f:
                    f.write(s)
            except Exception:  # noqa: BLE001
                pass

    def flush(self):
        pass

    def isatty(self):
        return False


class SimBackend:
    """内存假设备：用于 --sim 本地演示 / 自测，绝不发任何硬件指令。"""

    name = "SIM"

    def __init__(self, flow: dict, fail_step: int = 0):
        self.flow = flow
        self.v = {"a1": [0.0] * 6, "a2": [0.0] * 6,
                  "g": 50.0, "h": [2.0, 0.0, 0.0, 20.0]}
        self.en = {d: True for d in DEVICES}
        self.err = 0x00
        self.fail_step = int(fail_step)
        self._fail_used = False
        self.halt = threading.Event()

    def setup(self):
        return ["[a1] 使能 6/6 ok · [a2] 使能 6/6 ok",
                "[a1] 回零 ok · [a2] 回零 ok · [g] 50mm ok · [h] 标定加载 ok"]

    def values(self, dev):
        if dev in ("a1", "a2", "h"):
            return list(self.v[dev])
        return [self.v["g"]]

    def state(self, dev):
        if dev in ("a1", "a2"):
            return " ".join("%.1f" % x for x in self.v[dev]) + " | 0x%02X" % self.err
        if dev == "g":
            return "%.1fmm | 0x%02X" % (self.v["g"], self.err)
        return "/".join("%.0f" % x for x in self.v["h"]) + \
               " | 0x%02X | I:310mA" % self.err

    def jog(self, dev, idx, delta):
        self.halt.clear()
        if dev == "g":
            self.v["g"] = max(GRIP_MIN, min(GRIP_MAX, self.v["g"] + delta))
            return True, "%.1fmm" % self.v["g"]
        cur = self.v[dev][idx]
        if dev == "h":
            lo, hi = HAND_MIN[idx], HAND_MAX[idx]
        else:
            lo, hi = ARM_LIMITS[idx]
        new = max(lo, min(hi, cur + delta))
        self.v[dev][idx] = new
        return True, "%.1f°" % new

    def home(self, dev):
        if dev in ("a1", "a2"):
            self.v[dev] = [0.0] * 6
        elif dev == "g":
            self.v["g"] = 50.0
        else:
            self.v["h"] = [2.0, 0.0, 0.0, 20.0]
        return True, "回基准 ok"

    def step(self, spec, idx):
        time.sleep(0.03)
        if self.halt.is_set():
            return False, "已被软急停中止"
        if self.fail_step == idx and not self._fail_used:
            self._fail_used = True
            self.err = 0x08
            return False, "f1 超差 -8.2° 0x08"
        self.err = 0x00
        a1, a2 = self.flow["arm1"], self.flow["arm2"]
        g, hd = self.flow["grip"], self.flow["hand"]
        if spec == "init":
            self.v["g"] = float(g["open"])
        elif spec == "a1.work":
            self.v["a1"] = [float(x) for x in a1["work"]]
        elif spec == "a2.work":
            self.v["a2"] = [float(x) for x in a2["work"]]
        elif spec == "hand.seq":
            for act in hd["seq"]:
                self.v["h"] = [float(act[k]) for k in ("f1", "f2", "f3", "r")]
        elif spec == "grip.close":
            self.v["g"] = float(g["close"])
        elif spec == "grip.open":
            self.v["g"] = float(g["open"])
        elif spec == "hand.home":
            p = hd["home"]
            self.v["h"] = [float(p[k]) for k in ("f1", "f2", "f3", "r")]
        elif spec == "home":
            self.v["a1"] = [float(x) for x in a1["home"]]
            self.v["a2"] = [float(x) for x in a2["home"]]
        return True, ""

    def clear_error(self):
        self.err = 0x00
        return "清错 ok"

    def estop(self, drop=False):
        self.halt.set()
        if drop:
            self.en = {d: False for d in DEVICES}
            return "硬急停 ok（刹车+清错+掉力）"
        return "软急停 ok（停发+清错+保位保使能，不掉力）"

    def shutdown(self, exit_no_home=False):
        if not exit_no_home:
            self.v["a1"] = [0.0] * 6
            self.v["a2"] = [0.0] * 6
        self.v["g"] = 50.0
        self.en = {d: False for d in DEVICES}
        return "保持位、下使能 ok · [g] 50mm 复位 ok · bye"


class RealBackend:
    """真机后端：两臂走 AC.Console，灵巧手走 dual_arm_flow.JimHandCmd。"""

    name = "REAL"

    def __init__(self, flow: dict, args, log=print):
        self.flow = flow
        self.args = args
        self.log = log
        self.T = None
        self.arms = {}
        self.hand = None
        self.jc = None
        self.err_cache = {}
        self.halt = threading.Event()
        self._hand_error = ""
        self._old_stdout = None
        self.log_path = ""
        if not self.args.no_log:
            try:
                logdir = HERE.parent.parent / "log"
                logdir.mkdir(parents=True, exist_ok=True)
                self.log_path = str(logdir / ("piper_console_%s.log" %
                                              time.strftime("%Y%m%d_%H%M%S")))
            except Exception:  # noqa: BLE001
                self.log_path = ""

    def install_log_sink(self):
        """把底层 AC.Console / JimHandCmd 的流水账 stdout 全部导到日志文件。

        终端只留下本控制台的极简行；底层细节排查看
        log/piper_console_<时间戳>.log（--no-log 关闭）。
        """
        self._old_stdout = sys.stdout
        sys.stdout = _LogSink(self.log_path)

    def restore_stdout(self):
        if getattr(self, "_old_stdout", None) is not None:
            sys.stdout = self._old_stdout
            self._old_stdout = None

    # -- 连接与启动初始化 --
    def setup(self):
        try:
            T = AC.load_toggle(self.args.toggle_path)
        except RuntimeError as exc:
            raise RuntimeError(str(exc))
        T._fix_console()
        self.T = T
        iface, _ = T._default_iface()
        for a in AC.ARMS:
            ok, msg = AC.check_can_link(AC.CHANNEL_DEFAULT[a])
            if msg:
                self.log(("  [%s] [WARN] " % a if ok else "[FAIL] ") + msg)
            if not ok:
                raise RuntimeError("CAN 接口未就绪：%s" % AC.CHANNEL_DEFAULT[a])
        sdk = T.load_sdk(SimpleNamespace(sdk_dir=self.args.sdk_dir))
        if sdk is None:
            raise RuntimeError("piper_sdk 加载失败")
        for a in AC.ARMS:
            ch = AC.CHANNEL_DEFAULT[a]
            piper = T.connect(SimpleNamespace(channel=ch,
                                              interface=self.args.interface or iface,
                                              bitrate=self.args.bitrate,
                                              sdk_dir=self.args.sdk_dir), sdk)
            self.arms[a] = AC.Console(
                piper, T, arm=a, channel=ch, speed=self.args.speed,
                step=self.args.step, tol=self.args.tol,
                targets=list(self.flow[a]["work"]),
                grip_effort=self.args.grip_effort, dry_run=False)
        time.sleep(0.6)

        lines = []
        for a in AC.ARMS:
            T.do_enable(self.arms[a].piper)
        lines.append("[a1] 使能 6/6 ok · [a2] 使能 6/6 ok")
        if self.args.no_init:
            lines.append("[a1] 跳过回零 · [a2] 跳过回零 · [g] 跳过复位 · [h] 标定加载 ok"
                         "（--no-init）")
            return lines
        # 回零顺序：臂1 先 → 臂2 后（反之两臂中途会碰撞，2026-12-06 实测）
        ok1 = self._arm_to("arm1", [0.0] * 6)
        ok2 = self._arm_to("arm2", [0.0] * 6)
        g_ok = self.arms["arm1"].grip_send(float(self.flow["grip"]["open"]))
        lines.append("[a1] 回零 %s · [a2] 回零 %s · [g] %.0fmm %s · [h] 标定加载 ok" % (
            "ok" if ok1 else "✗", "ok" if ok2 else "✗",
            float(self.flow["grip"]["open"]), "ok" if g_ok else "✗"))
        return lines

    # -- 灵巧手懒加载（不重复打开 ZLG CANFD 盒） --
    def _hand_cmd(self):
        if self.jc is not None:
            return self.jc
        if self._hand_error:
            raise RuntimeError(self._hand_error)
        try:
            _, hand = AC.hand_open()
            hand.enabled = False
            import dual_arm_flow as DAF
            jc = DAF.JimHandCmd(hand, log=self.log, err_cache=self.err_cache)
            jc.enable()
            self.hand = hand
            self.jc = jc
            return jc
        except Exception as exc:  # noqa: BLE001
            self._hand_error = "灵巧手未就绪：%s: %s" % (type(exc).__name__, exc)
            raise RuntimeError(self._hand_error)

    # -- 单臂六轴一次直发 + 等到位 --
    def _arm_to(self, arm, targets):
        if self.halt.is_set():
            return False
        c = self.arms[arm]
        return bool(c.send_all(list(targets)) and c.wait_pending())

    # -- 状态 / 数值 --
    # 面板设备代号 a1/a2 → AC.ARMS 的句柄键 arm1/arm2
    _ARM_KEY = {"a1": "arm1", "a2": "arm2"}

    def values(self, dev):
        if dev in ("a1", "a2"):
            return list(self.arms[self._ARM_KEY[dev]].feedback() or [0.0] * 6)
        if dev == "g":
            g = self.arms["arm1"].grip_feedback()
            return [g[0] if g else 0.0]
        jc = self._hand_cmd()
        return [float(jc.deg(f) or 0.0) for f in (1, 2, 3, 4)]

    def state(self, dev):
        if dev in ("a1", "a2"):
            c = self.arms[self._ARM_KEY[dev]]
            ang = c.feedback() or [0.0] * 6
            ms = c.motion_status()
            return " ".join("%.1f" % x for x in ang) + " | 0x%02X" % (
                ms if ms is not None else 0)
        if dev == "g":
            g = self.arms["arm1"].grip_feedback()
            if not g:
                return "无反馈 | 0x--"
            return "%.1fmm | 0x%02X" % (g[0], g[2])
        jc = self._hand_cmd()
        vals = [float(jc.deg(f) or 0.0) for f in (1, 2, 3, 4)]
        err, cur = 0, 0
        for f in (1, 2, 3, 4):
            s = jc.snap(f)
            err |= int(s.get("err") or 0)
            cur = max(cur, int(s.get("cur") or 0))
        return "/".join("%.0f" % x for x in vals) + " | 0x%02X | I:%dmA" % (err, cur)

    # -- 动作 --
    def jog(self, dev, idx, delta):
        # 软急停只终止「当前正在执行的动作」；下一次显式点动视为恢复
        if self.halt.is_set():
            self.halt.clear()
            self.log("  [恢复] 已解除软急停，继续执行新动作")
        if dev == "g":
            g = self.arms["arm1"].grip_feedback()
            cur = g[0] if g else float(self.flow["grip"]["open"])
            want = max(GRIP_MIN, min(GRIP_MAX, cur + delta))
            ok = self.arms["arm1"].grip_send(want)
            return bool(ok), "%.1fmm" % want
        if dev == "h":
            jc = self._hand_cmd()
            jc.jog(idx + 1, delta)
            return True, "%.1f°" % float(jc.deg(idx + 1) or 0.0)
        c = self.arms[self._ARM_KEY[dev]]
        ok = c.jog(idx, delta)
        ang = c.feedback() or [0.0] * 6
        return bool(ok), "%.1f°" % ang[idx]

    def home(self, dev):
        if dev in ("a1", "a2"):
            ok = self._arm_to(self._ARM_KEY[dev], [0.0] * 6)
            return ok, "回基准 ok" if ok else "回基准 ✗"
        if dev == "g":
            ok = self.arms["arm1"].grip_send(float(self.flow["grip"]["open"]))
            return bool(ok), "回基准 ok"
        jc = self._hand_cmd()
        jc.home()
        return True, "回基准 ok"

    def step(self, spec, idx):
        if self.halt.is_set():
            return False, "已被软急停中止"
        a1, a2 = self.flow["arm1"], self.flow["arm2"]
        g, hd = self.flow["grip"], self.flow["hand"]
        if spec == "init":
            for a in AC.ARMS:
                self.T.do_enable(self.arms[a].piper)
            return bool(self.arms["arm1"].grip_send(float(g["open"]))), ""
        if spec == "a1.work":
            return self._arm_to("arm1", a1["work"]), ""
        if spec == "a2.work":
            return self._arm_to("arm2", a2["work"]), ""
        if spec == "hand.seq":
            jc = self._hand_cmd()
            ok = True
            for act in hd["seq"]:
                for fid, key in ((1, "f1"), (2, "f2"), (3, "f3"), (4, "r")):
                    ok = bool(jc.move_to(fid, float(act[key]))) and ok
            return ok, "" if ok else "hand.seq 有未到位关节"
        if spec in ("grip.close", "grip.open"):
            mm = float(g["close"] if spec == "grip.close" else g["open"])
            return bool(self.arms["arm1"].grip_send(mm)), ""
        if spec == "hand.home":
            jc = self._hand_cmd()
            jc.home()
            return True, ""
        if spec == "home":
            ok1 = self._arm_to("arm1", a1["home"])
            ok2 = self._arm_to("arm2", a2["home"])
            return (ok1 and ok2), ""
        return False, "未知步骤 %s" % spec

    def clear_error(self):
        # 只清灵巧手的故障锁存（0x08 期间固件会静默忽略位置指令）。
        # 两臂**不动 ResetPiper()**：SDK 该接口会连带失力，伸展姿态会下坠。
        if self.jc is not None:
            self.jc.clear_error(quiet=True)
        self.halt.clear()
        return "清错 ok"

    def estop(self, drop=False):
        self.halt.set()
        if drop:
            for a in AC.ARMS:
                try:
                    self.arms[a].piper.EmergencyStop(0x01)
                except Exception:  # noqa: BLE001
                    pass
            if self.hand is not None:
                try:
                    self.hand.force_release()
                except Exception:  # noqa: BLE001
                    pass
            for a in AC.ARMS:
                try:
                    self.T.do_disable(self.arms[a].piper)
                except Exception:  # noqa: BLE001
                    pass
            return "硬急停 ok（刹车+清错+掉力，注意下坠）"
        if self.jc is not None:
            try:
                self.jc.clear_error(quiet=True)
            except Exception:  # noqa: BLE001
                pass
        return "软急停 ok（停发+清错+保位保使能，不掉力）"

    def shutdown(self, exit_no_home=False):
        if not exit_no_home and not self.halt.is_set():
            self._arm_to("arm1", [0.0] * 6)
            self._arm_to("arm2", [0.0] * 6)
        try:
            self.arms["arm1"].grip_send(50.0)
        except Exception:  # noqa: BLE001
            pass
        if self.jc is not None:
            try:
                self.jc.disable()
            except Exception:  # noqa: BLE001
                pass
        for a in AC.ARMS:
            try:
                self.T.do_disable(self.arms[a].piper)
            except Exception:  # noqa: BLE001
                pass
        try:
            AC.hand_close()
        except Exception:  # noqa: BLE001
            pass
        for a in AC.ARMS:
            try:
                self.arms[a].piper.DisconnectPort()
            except Exception:  # noqa: BLE001
                pass
        return "保持位、下使能 ok · [g] 50mm 复位 ok · bye"


# ---------------------------------------------------------------------------
# 控制台主体
# ---------------------------------------------------------------------------
class ConsoleApp:
    def __init__(self, backend, flow: dict, flow_file: Path, screen: Screen, args):
        self.b = backend
        self.flow = flow
        self.flow_file = flow_file
        self.s = screen
        self.args = args
        self.dev = "a1"
        self.axis = {d: 0 for d in DEVICES}
        # 步长按设备各自记忆：切到夹爪不会继承臂上刚调好的 10° 粗调步长
        self.step_idx = {d: STEP_START for d in DEVICES}
        self.mode = "test"            # test / confirm / fault
        self.fault_idx = 0
        self.fault_detail = ""
        self.flow_t0 = 0.0
        self.running = True

    # -- 面板 --
    def panel_lines(self):
        dev = self.dev
        ax = AXES[dev][self.axis[dev]]
        step = STEPS[self.step_idx[dev]]
        unit = "mm" if dev == "g" else "°"
        head = "测试模式 · %s %s · %s · 步长 %.1f%s" % (
            dev, DEV_LABEL[dev], ax, step, unit)
        try:
            state = self.b.state(dev)
        except Exception as exc:  # noqa: BLE001
            state = "[设备不可用] %s" % exc
        lines = [
            "┌" + _RULE + "┐",
            "│ " + _pad(head, PANEL_W - 2) + " │",
            "│ " + _pad(state, PANEL_W - 2) + " │",
            "├" + _RULE + "┤",
        ]
        if self.mode == "fault":
            lines += [
                "│ " + _pad("┌─ 故障模式 " + "─" * 44 + "┐", PANEL_W - 2) + " │",
                "│ " + _pad("[%d/8] %s ✗ %s" % (
                    self.fault_idx, FLOW_STEPS[self.fault_idx - 1][1], self.fault_detail),
                    PANEL_W - 2) + " │",
                "│ " + _pad("[+] 清错重试 STEP%d   [-] 跳过本步   [0] 急停中止" % self.fault_idx,
                            PANEL_W - 2) + " │",
                "│ " + _pad("故障模式下其它键无效（屏幕会提示）", PANEL_W - 2) + " │",
            ]
        elif self.mode == "confirm":
            lines += [
                "│ " + _pad("9 跑流程 · 确认?  [Enter=是   0=取消]", PANEL_W - 2) + " │",
                "│ " + _pad("流程 8 步，点位来自 flow.json", PANEL_W - 2) + " │",
                "│ " + _pad("1-6 选轴  +/- 点动  . 步长  7 状态  8 基准  9 跑流程", PANEL_W - 2) + " │",
                "│ " + _pad("Enter 存点  0 软急停  * / 切设备  NumLock/Esc 安全退出", PANEL_W - 2) + " │",
            ]
        else:
            lines += [
                "│ " + _pad("1-6 选轴  +/- 点动  . 步长  7 状态  8 基准  9 跑流程",
                            PANEL_W - 2) + " │",
                "│ " + _pad("Enter 存点  0 软急停  * / 切设备  NumLock/Esc 安全退出",
                            PANEL_W - 2) + " │",
                "│ " + _pad("轴序 臂=J1..J6(1-6) 手=f1 f2 f3 r(1-4) 夹爪=行程(1)",
                            PANEL_W - 2) + " │",
                "│ " + _pad("步长 . 循环 0.1→1→5→10   故障: +清错重试 -跳过 0急停",
                            PANEL_W - 2) + " │",
            ]
        lines.append("└" + _RULE + "┘")
        return lines

    def render(self):
        self.s.panel(self.panel_lines())

    # -- 流程执行 --
    def exec_steps(self, start_idx):
        # 软急停只终止上一轮动作；新一次「跑流程 / 清错重试 / 跳过」视为恢复
        self.b.halt.clear()
        i = start_idx
        while i <= len(FLOW_STEPS):
            spec, title = FLOW_STEPS[i - 1]
            t0 = time.monotonic()
            try:
                ok, detail = self.b.step(spec, i)
            except Exception as exc:  # noqa: BLE001
                ok, detail = False, "%s: %s" % (type(exc).__name__, exc)
            cost = time.monotonic() - t0
            self.s.log("[%d/%d] %s %s %.1fs" % (
                i, len(FLOW_STEPS), title,
                "ok" if ok else "✗ " + detail, cost))
            self.render()
            if not ok:
                return i, detail
            i += 1
        self.s.log("流程完成 %.1fs" % (time.monotonic() - self.flow_t0))
        return 0, ""

    # -- 按键分发 --
    def handle(self, key):
        # 任何时刻：安全退出 / Ctrl+C / 软急停（故障模式下 0 由故障分支处理）
        if key in ("~", "ESC", "CTRLC"):
            return "quit"
        if key == "0" and self.mode != "fault":
            if self.mode == "confirm":
                self.mode = "test"
                self.s.note("已取消跑流程")
            else:
                self.s.note(self.b.estop(drop=self.args.estop_drop))
            return None

        if self.mode == "fault":
            if key == "+":
                self.s.note(self.b.clear_error() + "，重试 STEP%d" % self.fault_idx)
                fail, detail = self.exec_steps(self.fault_idx)
                self._after_steps(fail, detail)
            elif key == "-":
                self.s.note("跳过 STEP%d" % self.fault_idx)
                fail, detail = self.exec_steps(self.fault_idx + 1)
                self._after_steps(fail, detail)
            elif key == "0":
                self.s.note(self.b.estop(drop=self.args.estop_drop))
                self.mode = "test"
            else:
                self.s.note("故障模式下仅 + / - / 0 有效")
            return None

        if self.mode == "confirm":
            if key == "ENTER":
                self.mode = "test"
                self.flow_t0 = time.monotonic()
                fail, detail = self.exec_steps(1)
                self._after_steps(fail, detail)
            else:
                self.s.note("确认跑流程? [Enter=是  0=取消]")
            return None

        # ---- 测试模式 ----
        if key == "*":
            i = (DEVICES.index(self.dev) + 1) % len(DEVICES)
            self.dev = DEVICES[i]
            self.s.note("设备 %s %s" % (self.dev, DEV_LABEL[self.dev]))
        elif key == "/":
            i = (DEVICES.index(self.dev) - 1) % len(DEVICES)
            self.dev = DEVICES[i]
            self.s.note("设备 %s %s" % (self.dev, DEV_LABEL[self.dev]))
        elif key in "123456":
            idx = int(key) - 1
            if idx < len(AXES[self.dev]):
                self.axis[self.dev] = idx
                self.s.note("轴 %s (%s)" % (AXES[self.dev][idx],
                                            self._axis_value_text()))
            else:
                self.s.note("%s 只有 %d 个轴，键 %s 无效" %
                            (DEV_LABEL[self.dev], len(AXES[self.dev]), key))
        elif key in ("+", "-"):
            delta = STEPS[self.step_idx[self.dev]] * (1 if key == "+" else -1)
            try:
                ok, text = self.b.jog(self.dev, self.axis[self.dev], delta)
            except Exception as exc:  # noqa: BLE001
                ok, text = False, "%s: %s" % (type(exc).__name__, exc)
            self.s.note(("%s %s" % (AXES[self.dev][self.axis[self.dev]], text))
                        if ok else ("✗ " + text))
        elif key == ".":
            i = self.step_idx[self.dev] = (self.step_idx[self.dev] + 1) % len(STEPS)
            unit = "mm" if self.dev == "g" else "°"
            self.s.note("步长 %.1f%s" % (STEPS[i], unit))
        elif key == "7":
            try:
                self.s.note(self.b.state(self.dev))
            except Exception as exc:  # noqa: BLE001
                self.s.note("✗ %s" % exc)
        elif key == "8":
            ok, msg = self.b.home(self.dev)
            self.s.note(("%s %s" % (DEV_LABEL[self.dev], msg)) if ok else ("✗ " + msg))
        elif key == "9":
            self.mode = "confirm"
            self.s.note("确认跑流程? [Enter=是  0=取消]")
        elif key == "ENTER":
            self.save_point()
        else:
            self.s.note("（未知键 %s，底部常驻提示可查）" % key)
        return None

    def _axis_value_text(self):
        try:
            v = self.b.values(self.dev)[self.axis[self.dev]]
            return "%.1f%s" % (v, "mm" if self.dev == "g" else "°")
        except Exception:  # noqa: BLE001
            return "--"

    def _after_steps(self, fail, detail):
        if fail:
            self.mode = "fault"
            self.fault_idx, self.fault_detail = fail, detail
            self.s.log("┌─ 故障模式 ───────────────────────┐")
            self.s.log("│ [+]清错重试  [-]跳过本步  [0]急停 │")
            self.s.log("└──────────────────────────────────┘")
        else:
            self.mode = "test"

    # -- 存点进 flow.json --
    def save_point(self):
        try:
            vals = self.b.values(self.dev)
        except Exception as exc:  # noqa: BLE001
            self.s.note("✗ 存点失败：%s" % exc)
            return
        if self.dev in ("a1", "a2"):
            key = "arm1" if self.dev == "a1" else "arm2"
            self.flow[key]["work"] = [round(float(x), 3) for x in vals]
            text = "%s.work = %s" % (key, " ".join("%g" % x for x in vals))
        elif self.dev == "g":
            self.flow["grip"]["pick"] = round(float(vals[0]), 2)
            text = "grip.pick = %g" % vals[0]
        else:
            act = {k: round(float(v), 2) for k, v in
                   zip(("f1", "f2", "f3", "r"), vals)}
            self.flow["hand"].setdefault("seq", []).append(act)
            text = "hand.seq += {f1:%g,f2:%g,f3:%g,r:%g}" % (
                act["f1"], act["f2"], act["f3"], act["r"])
        try:
            save_flow(self.flow, self.flow_file)
        except Exception as exc:  # noqa: BLE001
            self.s.note("✗ 写 flow.json 失败：%s" % exc)
            return
        self.s.note("✔ flow.json: " + text)

    # -- 主循环 --
    def run(self, reader: KeyReader):
        self.s.start()
        try:
            if hasattr(self.b, "install_log_sink"):
                self.b.install_log_sink()
            for line in self.b.setup():
                self.s.log(line)
        except Exception as exc:  # noqa: BLE001
            self.s.log("[FAIL] 启动失败：%s: %s" % (type(exc).__name__, exc))
            if hasattr(self.b, "restore_stdout"):
                self.b.restore_stdout()
            reader.stop()
            self.s.stop()
            return 1
        self.s.log("┌────────────────────────────────────────────────┐")
        self.s.log("│ 测试模式 · 数字键盘单键控制 · 底部常驻键位提示    │")
        self.s.log("└────────────────────────────────────────────────┘")
        self.render()
        rc = 0
        try:
            while self.running:
                key = reader.get()
                if self.handle(key) == "quit":
                    break
                self.render()
        except KeyboardInterrupt:
            self.s.note("Ctrl+C → " + self.b.estop(drop=self.args.estop_drop))
            rc = 130
        finally:
            try:
                self.s.log(self.b.shutdown(exit_no_home=self.args.exit_no_home))
            except Exception as exc:  # noqa: BLE001
                self.s.log("[WARN] 收尾异常：%s" % exc)
                self.s.log("bye")
            if hasattr(self.b, "restore_stdout"):
                self.b.restore_stdout()
            reader.stop()
            self.s.stop()
        return rc


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------
def parse_args():
    p = argparse.ArgumentParser(
        description="PiPER 极简数字键盘控制台（默认测试模式）",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    p.add_argument("--flow-file", default=str(FLOW_FILE), help="点位文件 flow.json")
    p.add_argument("--sim", action="store_true",
                   help="模拟后端：不连 CAN/SDK、不发任何硬件指令（本地演示/自测）")
    p.add_argument("--sim-fail", type=int, default=0, metavar="N",
                   help="--sim 时让流程第 N 步失败，用来验证故障模式")
    p.add_argument("--keys", default="",
                   help="按键回放串（自测用）：数字符号原样，| 或 E=Enter，~ 或 X=退出")
    p.add_argument("--plain", action="store_true", help="不用 ANSI 常驻面板，逐行极简输出")
    p.add_argument("--no-log", action="store_true",
                   help="不把底层 SDK/Console 流水账写入 log/piper_console_<时间戳>.log")
    p.add_argument("--no-init", action="store_true", help="启动不自动使能/回零/复位")
    p.add_argument("--evdev", action="store_true",
                   help="Linux 本地键盘：读 /dev/input 捕获真正的 NumLock（SSH 下无效）")
    p.add_argument("--estop-drop", action="store_true",
                   help="0 走硬急停（掉力，伸展位会下坠；默认软急停保位保使能）")
    p.add_argument("--exit-no-home", action="store_true",
                   help="安全退出时不先回零，保持当前位直接下使能（有下坠风险）")
    p.add_argument("--speed", type=int, default=AC.SPEED_DEFAULT, help="运动速度百分比")
    p.add_argument("--step", type=float, default=AC.STEP_DEFAULT, help="Console 默认步长")
    p.add_argument("--tol", type=float, default=AC.TOL_DEFAULT, help="到位容差（度）")
    p.add_argument("--grip-effort", type=int, default=1000, help="夹爪力矩 0.001N·m")
    p.add_argument("--sdk-dir", default="", help="piper_sdk 源码根目录")
    p.add_argument("--interface", default="", help="python-can 接口名")
    p.add_argument("--bitrate", type=int, default=1_000_000)
    p.add_argument("--toggle-path", default="", help="test_enable_toggle.py 路径")
    return p.parse_args()


def main():
    args = parse_args()
    flow_file = Path(args.flow_file).expanduser().resolve()
    try:
        flow = load_flow(flow_file)
    except RuntimeError as exc:
        print("[FAIL] %s" % exc)
        return 1

    screen = Screen(ansi=not args.plain)
    backend = (SimBackend(flow, fail_step=args.sim_fail) if args.sim
               else RealBackend(flow, args, log=print))
    print("[CFG] 后端=%s  点位=%s  %s" % (
        backend.name, flow_file,
        "（模拟模式：不发任何 CAN/运动指令）" if args.sim else
        "（真机：启动即自动使能+回零，请确认周围空旷、支架稳固）"), flush=True)

    app = ConsoleApp(backend, flow, flow_file, screen, args)
    reader = KeyReader(keys_text=args.keys, use_evdev=args.evdev)

    def on_key(k):
        # 0 立刻置 halt，让正在等到位/连发的步骤尽快停下
        if k == "0" and app.mode != "confirm" and app.mode != "fault":
            backend.halt.set()

    reader.on_key = on_key
    return app.run(reader)


if __name__ == "__main__":
    sys.exit(main())
