
#!/usr/bin/env python3
"""水果套袋 · 单手调试控制台（DexHand021S 三指手 + 掌心相机 联合调试）。

综合 dexhand_palm_cam_test 的 hand_web.py（灵巧手 CAN 控制）与
live_preview.py（掌心相机 UVC 预览），面向"水果套袋"动作调试
（相位设计参考《葡萄套袋视频_手部关节动作与臂手控制规律分析》P2~P6）：

  P1 张口准备 → P2 夹住袋口 → P3 收拢聚口 → P4 捻转封口 → P5 松开撤离

一个网页同时提供：
  - 掌心相机实时画面（MJPEG，独立 USB 摄像头链路）
  - 四自由度实时状态（角度/电流/速度/温度/故障码）
  - 套袋阶段参数表：可编辑、可保存、可单步执行、可勾选自动连跑
  - 手动滑条自由调试 + 动作序列设计器/重放
  - 截图联动：一键同时保存相机帧 + 当时的关节状态（调参留证）

安全与调试约定（继承 hand_web.py 实测经验）：
  - 关节位置模式 0x44，目标值 = 角度 × 10；手指 1~3 [0,75°]，旋转 [0,108°]
  - 手指1 机械零位约 2°，发 0° 会顶死堵转，下限 2,0,0,0
  - 任意两条指令最小间隔 80 ms；堵转后需清错并等 3 s
  - 阶段执行只下发与当前实际角度相差 >0.5° 的关节，减少无效指令
  - 手指电流读数不可靠（常恒 0），仅作参考，勿用于力闭环

用法（本目录执行）：
  python3 bagging_console.py                   # RDK X5：--host 0.0.0.0，浏览器开 http://<X5_IP>:5001
  python bagging_console.py --no-hand          # 手用模拟数据（前端/演示调试）
  python bagging_console.py --no-cam           # 不开相机
  python bagging_console.py --list-cam         # 只枚举相机索引，不启动服务
  python bagging_console.py --cam-index 1      # 指定相机索引（默认 0 = 掌心相机）
  python bagging_console.py --adapter mini     # CAN 盒型号 mini/200u/lys
"""

from __future__ import annotations

import argparse
import csv
import json
import os
import platform
import sys
import threading
import time
from datetime import datetime
from pathlib import Path

# --------------------------------------------------------------------------
# 路径：SDK 支持多候选位置（参考仓库 ddc2026-dual-arm-grape-packing/dexrobot/）
# --------------------------------------------------------------------------
HERE = Path(__file__).resolve().parent
SYSTEM = platform.system()
LIB_INFO: dict = {}


def sdk_candidates(explicit: str | None):
    out = []
    if explicit:
        out.append(Path(explicit))
    env = os.environ.get("DEXHAND_SDK")
    if env:
        out.append(Path(env))
    # 板端标准布局：~/piper_test/sdk/dexrobot/dexhand_sdk_python
    # HERE = ~/piper_test/rdk_x5/hand/bagging_console，上溯三级即 ~/piper_test
    base = HERE.parent.parent.parent
    out.append(base / "sdk" / "dexrobot" / "dexhand_sdk_python")
    out.append(base / "sdk" / "dexrobot" / "dexhand_sdk_python")
    # 开发机旧布局（保留兼容）
    out.append(HERE.parent / "ddc2026-dual-arm-grape-packing" / "dexrobot" / "dexhand_sdk_python")
    out.append(Path(r"D:\000-code-ws\D-robot\灵巧智能三指\ddc2026-dual-arm-grape-packing"
                    r"\dexrobot\dexhand_sdk_python"))
    return [p for p in out if str(p) and p.is_dir()]


SDK: Path | None = None          # dexhand_sdk_python 目录
CPP_LIB: Path | None = None      # 优先使用的 dexhand.dll / libdexhand.so


def locate_sdk(explicit: str | None) -> tuple[Path | None, Path | None]:
    for cand in sdk_candidates(explicit):
        parent = cand.parent
        arch = "x86_64" if platform.machine() in ("x86_64", "AMD64") else "aarch64"
        if SYSTEM == "Windows":
            dll_cpp = parent / "dexhand_sdk_cpp" / "lib" / "windows" / "dexhand.dll"
            dll_py = cand / "cpp" / "sdk" / "lib" / "windows" / "dexhand.dll"
            lib = dll_cpp if dll_cpp.exists() else (dll_py if dll_py.exists() else None)
        else:
            # Linux / RDK X5：SDK 包里同时带有随包分发的 windows/dexhand.dll，
            # 绝不能按「文件存在」优先选它，否则会把 x86 PE DLL 交给 CDLL。
            lib = parent / "dexhand_sdk_cpp" / "lib" / "linux" / arch / "libdexhand.so"
        return cand, (lib if lib is not None and lib.exists() else None)
    return None, None


def _prepare_windows(lib_path: Path):
    os.add_dll_directory(str(lib_path.parent))
    kd = lib_path.parent / "kerneldlls"
    if kd.is_dir():
        os.add_dll_directory(kd)


def _prepare_linux(lib_path: Path):
    # libdir 必须是 str：PosixPath + str 会 TypeError（Windows 不走此分支，故一直未暴露）
    libdir = str(lib_path.parent)
    os.environ["LD_LIBRARY_PATH"] = libdir + os.pathsep + os.environ.get("LD_LIBRARY_PATH", "")
    from ctypes import CDLL, RTLD_GLOBAL
    for dep in ("libusb-1.0.so", "libserial.so", "libusbcanfd.so"):
        p = os.path.join(libdir, dep)
        if os.path.exists(p):
            try:
                CDLL(p, mode=RTLD_GLOBAL)
            except OSError:
                pass


_hand_imported = False
_dh = None
DexHand021S = None
AdapterType = None


def load_sdk(explicit: str | None):
    global SDK, CPP_LIB, _hand_imported, _dh, DexHand021S, AdapterType
    SDK, CPP_LIB = locate_sdk(explicit)
    if SDK is None:
        LIB_INFO["import_error"] = "未找到 dexhand_sdk_python（--sdk 指定或放入参考仓库）"
        return
    try:
        sys.path.insert(0, str(SDK))
        import dexhand.dexhand as _dh_mod  # noqa: E402
        from dexhand import DexHand021S as _cls  # noqa: E402
        from dexhand.dexhand import AdapterType as _at  # noqa: E402
        _dh = _dh_mod
        DexHand021S, AdapterType = _cls, _at
        if SYSTEM == "Windows":
            if CPP_LIB is None or CPP_LIB.suffix != ".dll":
                raise FileNotFoundError("windows 下未找到 dexhand.dll")
            _prepare_windows(CPP_LIB)
            from ctypes import CDLL
            _dh.LibDexHand = CDLL(str(CPP_LIB))
            LIB_INFO["lib"] = str(CPP_LIB)
        else:
            if CPP_LIB is None:
                raise FileNotFoundError("linux 下未找到 libdexhand.so")
            _prepare_linux(CPP_LIB)
            # RDK X5 / aarch64：CPP_LIB 已是 dexhand_sdk_cpp 的完整版，
            # 但 Python SDK 在 import 时加载的是 cpp/sdk 的缺接口旧库，必须显式替换
            from ctypes import CDLL, RTLD_GLOBAL
            _dh.LibDexHand = CDLL(str(CPP_LIB), mode=RTLD_GLOBAL)
            LIB_INFO["lib"] = str(CPP_LIB)
        _hand_imported = True
    except Exception as exc:  # noqa: BLE001
        LIB_INFO["import_error"] = f"{type(exc).__name__}: {exc}"


# --------------------------------------------------------------------------
# 手控制器（连接 / 采样 / 控制 / 阶段与序列重放）
# --------------------------------------------------------------------------
FINGERS = (1, 2, 3, 4)
NAME = {1: "手指1", 2: "手指2", 3: "手指3", 4: "旋转关节"}
MAX_DEG = {1: 75.0, 2: 75.0, 3: 75.0, 4: 108.0}
MIN_DEG = {1: 2.0, 2: 0.0, 3: 0.0, 4: 0.0}
OFFICIAL_HOME = {1: 0.0, 2: 0.0, 3: 0.0, 4: 20.0}

MODE_JOINT_POS = 0x44
MODE_ZERO_TORQUE = 0x00

ERR_BITS = [(0x01, "电流异常"), (0x02, "电压异常"), (0x04, "温度异常"),
            (0x08, "堵转/过载"), (0x10, "舵机硬件错误")]
CMD_GAP = 0.08


def decode_error(code):
    if code is None:
        return "-"
    if code == 0:
        return "OK"
    return "|".join(n for b, n in ERR_BITS if code & b) or ("0x%02X" % code)


class HandController:
    def __init__(self, adapter: str, device_id=None):
        self.adapter = adapter
        self.device_id_arg = device_id
        self.h = None
        self.dev = None
        self.fw = None
        self.enabled = False
        self.limits = {f: (None, None) for f in FINGERS}
        self.sim = not _hand_imported

        self._lock = threading.RLock()
        self._snapshot = {"connected": False}
        self._last_cmd = 0.0

        # 阶段执行状态（单步 / 自动连跑共用）
        self.run_state = {"running": False, "mode": "", "index": 0, "total": 0,
                          "current": "", "message": "", "stop": False}
        # 序列重放状态
        self.play_state = {"playing": False, "name": "", "index": 0,
                           "total": 0, "message": "", "stop": False,
                           "recording": False, "record_path": ""}
        # 电流记录器（回放序列时 10Hz 记录，用于分析电流特征）
        self.rec_on = False
        self.rec_rows: list = []
        self.rec_label = ""
        self.rec_t0 = 0.0
        self.rec_stop = threading.Event()
        self.rec_thread = None

    # ---------- 连接 ----------
    def connect(self) -> str:
        if self.sim:
            self._snapshot = {"connected": True, "sim": True}
            return "SIM 模式（--no-hand 或 SDK 未加载）"
        atype = {"mini": AdapterType.ZLG_MINI,
                 "200u": AdapterType.ZLG_200U,
                 "lys": AdapterType.LYS_MINI}[self.adapter]
        self.h = DexHand021S(adapter_type=atype, adapter_index=0)
        if not self.h.instance:
            raise RuntimeError("create_021s 返回空实例：CAN 盒打开失败（驱动/被占用/权限）")
        self.h.listen(True)
        time.sleep(0.25)
        dev = self.device_id_arg if self.device_id_arg is not None else self.h.get_device_id(channel=0)
        if not dev or dev == 0xFF or dev > 127:
            raise RuntimeError("未收到应答：灵巧手未上电 / CAN 未接 / 上电未满 5s")
        self.dev = dev
        self.fw = self.h.get_firmware_version(dev)
        self.h.enable_realtime_response(dev, True)
        time.sleep(0.3)
        for fid in FINGERS:
            try:
                self.limits[fid] = (self.h.get_safe_current(dev, fid),
                                    self.h.get_safe_temperature(dev, fid))
            except Exception:  # noqa: BLE001
                pass
        self._snapshot = {"connected": True, "sim": False}
        return f"device_id={dev} firmware={self.fw} (0x{self.fw:04X})"

    # ---------- 只读采样 ----------
    def _snap(self, fid):
        if self.sim:
            return self._sim_snap(fid)
        g, d = self.h, self.dev
        def s(fn):
            try:
                return fn(d, fid)
            except Exception:  # noqa: BLE001
                return None
        return {"degree": s(g.get_joint_degree), "current": s(g.get_motor_current),
                "velocity": s(g.get_motor_velocity), "temperature": s(g.get_motor_temperature),
                "error": s(g.get_error_code)}

    _sim_phase = 0.0
    def _sim_snap(self, fid):
        HandController._sim_phase += 0.2
        t = HandController._sim_phase
        import math
        base = 20.0 if fid == 4 else 10.0
        deg = base + 8 * math.sin(t * 0.7 + fid)
        cur = abs(int(120 * math.sin(t * 0.7 + fid) + 30 * fid))
        return {"degree": round(deg, 2), "current": cur,
                "velocity": round(12 * math.cos(t * 0.7 + fid), 1),
                "temperature": 35 + fid, "error": 0}

    def sample_once(self):
        with self._lock:
            joints = {}
            for fid in FINGERS:
                s = self._snap(fid)
                joints[str(fid)] = {
                    "name": NAME[fid], "degree": s["degree"], "current": s["current"],
                    "velocity": s["velocity"], "temperature": s["temperature"],
                    "error": s["error"], "error_text": decode_error(s["error"]),
                    "min": MIN_DEG[fid], "max": MAX_DEG[fid],
                    "home": OFFICIAL_HOME[fid],
                    "limit_cur": self.limits[fid][0], "limit_tmp": self.limits[fid][1],
                }
            self._snapshot = {
                "connected": True, "sim": self.sim,
                "device_id": self.dev, "firmware": self.fw,
                "enabled": self.enabled, "lib": LIB_INFO.get("lib", ""),
                "joints": joints, "ts": time.time(),
            }
            return self._snapshot

    def status(self):
        with self._lock:
            return json.loads(json.dumps(self._snapshot, default=str))

    # ---------- 控制 ----------
    def _gap_wait(self):
        gap = time.time() - self._last_cmd
        if gap < CMD_GAP:
            time.sleep(CMD_GAP - gap)

    def _send(self, fid, deg, mode=MODE_JOINT_POS):
        if self.sim:
            return
        self._gap_wait()
        arg1 = int(round(deg * 10))
        self.h.move_finger(self.dev, fid, arg1, 0, mode, 10)
        self._last_cmd = time.time()

    def _clear_if_needed(self, fid):
        if self.sim:
            return False
        s = self._snap(fid)
        if s["error"]:
            self._gap_wait()
            self.h.clear_error(self.dev)
            self._last_cmd = time.time()
            if s["error"] & 0x08:
                time.sleep(3.0)  # 堵转后等 3 s
            return True
        return False

    def move_to(self, fid, deg, settle=1.2):
        """移动单个关节到目标角度（角度夹紧 + 到位等待；settle<=0 为实时模式，只发不等）。"""
        deg = max(MIN_DEG[fid], min(MAX_DEG[fid], float(deg)))
        with self._lock:
            if settle > 0:
                self._clear_if_needed(fid)
            self._send(fid, deg)
            if self.sim or settle <= 0:
                return {"ok": True, "finger": fid, "target": deg}
            t0 = time.time()
            actual = None
            while time.time() - t0 < settle:
                s = self._snap(fid)
                actual = s["degree"]
                if actual is not None and abs(actual - deg) < 1.0 and time.time() - t0 > 0.12:
                    break
                time.sleep(0.03)
            if actual is None:
                actual = self._snap(fid)["degree"]
            ok = actual is not None and abs(actual - deg) <= 2.0
            return {"ok": bool(ok), "finger": fid, "target": deg,
                    "actual": actual, "current": self._snap(fid)["current"],
                    "error": decode_error(self._snap(fid)["error"])}

    def move_all(self, target: dict, settle=1.4, only_changed=False):
        """移动若干关节到一组目标角度；only_changed=True 时跳过已到位(<0.5°)关节。"""
        results, skipped = [], []
        for fid in FINGERS:
            key = str(fid)
            if key not in target:
                continue
            deg = max(MIN_DEG[fid], min(MAX_DEG[fid], float(target[key])))
            if only_changed:
                cur = self._snap(fid)["degree"]
                if cur is not None and abs(cur - deg) < 0.5:
                    skipped.append(fid)
                    continue
            results.append(self.move_to(fid, deg, settle=settle))
        return results, skipped

    def home(self):
        with self._lock:
            if not self.sim:
                self.h.reset_joints(self.dev)
                time.sleep(2.5)
            self.enabled = True
            return {"ok": True, "message": "已回官方初始姿态（手指 0~1°、旋转关节 20°）"}

    def estop(self):
        with self._lock:
            for fid in FINGERS:
                if not self.sim:
                    try:
                        self._gap_wait()
                        self.h.move_finger(self.dev, fid, 0, 0, MODE_ZERO_TORQUE, 0)
                        self._last_cmd = time.time()
                    except Exception:  # noqa: BLE001
                        pass
                    time.sleep(0.01)
            self.enabled = False
            self.run_state["stop"] = True
            self.play_state["stop"] = True
            return {"ok": True, "message": "已急停：四关节零力矩，阶段/序列执行已中止"}

    def clear_error(self):
        with self._lock:
            if not self.sim:
                self._gap_wait()
                self.h.clear_error(self.dev)
                self._last_cmd = time.time()
                time.sleep(0.003)
            return {"ok": True, "message": "已清错"}

    def close(self):
        with self._lock:
            if self.h is not None:
                try:
                    for fid in FINGERS:
                        self.h.move_finger(self.dev, fid, 0, 0, MODE_ZERO_TORQUE, 0)
                        time.sleep(0.01)
                except Exception:  # noqa: BLE001
                    pass
                try:
                    self.h.enable_realtime_response(self.dev, False)
                except Exception:  # noqa: BLE001
                    pass
                try:
                    self.h.listen(False)
                except Exception:  # noqa: BLE001
                    pass

    # ---------- 套袋阶段执行（单步 / 自动连跑共用线程） ----------
    def start_run(self, phases: list[dict], mode: str):
        if self.run_state["running"]:
            return {"ok": False, "message": "阶段执行中，请先停止"}
        if not phases:
            return {"ok": False, "message": "没有可执行的阶段"}
        self.run_state = {"running": True, "mode": mode, "index": 0, "total": len(phases),
                          "current": "", "message": "开始", "stop": False}
        threading.Thread(target=self._run_worker, args=(phases,), daemon=True).start()
        return {"ok": True, "message": f"开始{mode}（共 {len(phases)} 个阶段）"}

    def _run_worker(self, phases: list[dict]):
        st = self.run_state
        try:
            for i, ph in enumerate(phases):
                if st["stop"]:
                    st["message"] = "已停止"
                    return
                st["index"] = i + 1
                st["current"] = ph.get("name", "")
                st["message"] = f"执行 {ph.get('name', '?')}（{i + 1}/{len(phases)}）"
                results, skipped = self.move_all(ph["target"], settle=1.2, only_changed=True)
                bad = [r for r in results if not r.get("ok")]
                if bad:
                    st["message"] += f" ⚠ {len(bad)} 个关节未到位"
                dwell = max(0.0, float(ph.get("dwell", 1.0)))
                t0 = time.time()
                while time.time() - t0 < dwell:
                    if st["stop"]:
                        st["message"] = "已停止"
                        return
                    time.sleep(0.05)
            if not st["stop"]:
                st["message"] = "执行完成"
        except Exception as exc:  # noqa: BLE001
            st["message"] = f"执行异常：{exc}"
        finally:
            st["running"] = False

    def stop_run(self):
        self.run_state["stop"] = True
        self.run_state["message"] = "停止请求已发送"
        return {"ok": True}

    # ---------- 序列重放 ----------
    def start_play(self, name: str, interval: float, record: bool = False):
        if self.play_state["playing"] or self.run_state["running"]:
            return {"ok": False, "message": "有动作正在执行"}
        seq = load_sequence(name)
        if seq is None:
            return {"ok": False, "message": f"序列不存在：{name}"}
        rec_ok = False
        if record:
            rec_ok = self.rec_start(name)
        self.play_state = {"playing": True, "name": name, "index": 0,
                           "total": len(seq["actions"]), "message": "开始",
                           "stop": False,
                           "recording": rec_ok, "record_path": ""}
        threading.Thread(target=self._play_worker, args=(name, interval), daemon=True).start()
        msg = f"开始重放 {name}（{len(seq['actions'])} 步）"
        if rec_ok:
            msg += "，记录电流CSV中"
        return {"ok": True, "message": msg}

    def _play_worker(self, name: str, interval: float):
        seq = load_sequence(name)
        actions = seq["actions"] if seq else []
        st = self.play_state
        try:
            for i, action in enumerate(actions):
                if st["stop"]:
                    st["message"] = "已停止"
                    break
                st["index"] = i + 1
                st["message"] = f"第 {i + 1}/{len(actions)} 步"
                self.move_all(action, settle=1.2, only_changed=True)
                if i < len(actions) - 1:
                    t0 = time.time()
                    while time.time() - t0 < max(0.1, interval):
                        if st["stop"]:
                            break
                        time.sleep(0.05)
            if not st["stop"]:
                st["message"] = "重放完成"
        except Exception as exc:  # noqa: BLE001
            st["message"] = f"重放异常：{exc}"
        finally:
            st["playing"] = False
            if st.get("recording"):
                p = self.rec_stop_save()
                st["recording"] = False
                st["record_path"] = p or ""
                if p:
                    st["message"] += "；CSV 已保存"
                else:
                    st["message"] += "；无记录数据"

    def stop_play(self):
        self.play_state["stop"] = True
        self.rec_stop.set()
        self.play_state["message"] = "停止请求已发送"
        return {"ok": True}

    # ---------- 电流记录器（10Hz，分析电流特征用） ----------
    def rec_start(self, label: str) -> bool:
        if self.rec_on:
            return False
        with self._lock:
            self.rec_on = True
            self.rec_rows = []
            self.rec_label = label or "seq"
            self.rec_t0 = time.time()
            self.rec_stop.clear()
            self.rec_thread = threading.Thread(target=self._rec_loop, daemon=True)
            self.rec_thread.start()
            return True

    def _rec_loop(self):
        while not self.rec_stop.is_set():
            with self._lock:
                row = [round(time.time() - self.rec_t0, 3),
                       self.play_state.get("index", 0) if self.play_state.get("playing") else ""]
                for f in FINGERS:
                    s = self._snap(f)
                    row += [s["degree"], s["current"], s["velocity"]]
                self.rec_rows.append(row)
            self.rec_stop.wait(0.1)

    def rec_stop_save(self):
        """停止记录并把数据写成 CSV（utf-8-sig，Excel 可直接打开）。"""
        if not self.rec_on:
            return None
        self.rec_stop.set()
        if self.rec_thread is not None:
            self.rec_thread.join(timeout=1.5)
        self.rec_on = False
        if not self.rec_rows:
            return None
        rec_dir = HERE / "records"
        rec_dir.mkdir(parents=True, exist_ok=True)
        safe = "".join(c for c in self.rec_label if c.isalnum() or c in "-_") or "seq"
        p = rec_dir / f"cur_{safe}_{datetime.now():%Y%m%d_%H%M%S}.csv"
        joint_names = [NAME[f] for f in FINGERS]
        header = ["t_s", "seq_step"]
        for n in joint_names:
            header += [f"{n}角度", f"{n}电流mA", f"{n}速度"]
        with open(p, "w", newline="", encoding="utf-8-sig") as f:
            w = csv.writer(f)
            w.writerow(header)
            w.writerows(self.rec_rows)
        return str(p)


# --------------------------------------------------------------------------
# 套袋阶段参数（phases.json，可编辑持久化）
# --------------------------------------------------------------------------
SEQ_DIR = HERE / "sequences"
CAP_DIR = HERE / "captures"
PHASES_FILE = HERE / "phases.json"

DEFAULT_PHASES = [
    {"id": "p1_open", "name": "P1 张口准备",
     "desc": "手指张开、旋转回位，等待袋口/模拟套入",
     "target": {"1": 2, "2": 0, "3": 0, "4": 20}, "dwell": 1.0, "enabled": True},
    {"id": "p2_clamp", "name": "P2 夹住袋口",
     "desc": "三指轻屈夹住袋口边缘（轻夹防破袋）",
     "target": {"1": 18, "2": 24, "3": 24, "4": 20}, "dwell": 1.2, "enabled": True},
    {"id": "p3_gather", "name": "P3 收拢聚口",
     "desc": "继续屈指把袋口聚拢收紧（模拟束口）",
     "target": {"1": 50, "2": 58, "3": 58, "4": 20}, "dwell": 1.5, "enabled": True},
    {"id": "p4_twist", "name": "P4 捻转封口",
     "desc": "保持收拢，旋转关节拧袋口（模拟拧扎丝）",
     "target": {"1": 50, "2": 58, "3": 58, "4": 85}, "dwell": 2.0, "enabled": True},
    {"id": "p5_release", "name": "P5 松开撤离",
     "desc": "手指张开、旋转回位，模拟撤离",
     "target": {"1": 2, "2": 0, "3": 0, "4": 20}, "dwell": 1.0, "enabled": True},
]


def load_phases() -> list[dict]:
    if PHASES_FILE.is_file():
        try:
            d = json.loads(PHASES_FILE.read_text(encoding="utf-8"))
            phs = d.get("phases")
            if isinstance(phs, list) and phs:
                return phs
        except Exception:  # noqa: BLE001
            pass
    return json.loads(json.dumps(DEFAULT_PHASES))


def save_phases(phases: list[dict]):
    PHASES_FILE.write_text(
        json.dumps({"saved": datetime.now().strftime("%Y-%m-%d %H:%M:%S"), "phases": phases},
                   ensure_ascii=False, indent=2), encoding="utf-8")


# --------------------------------------------------------------------------
# 序列存储（sequences/ 目录，JSON 文件）
# --------------------------------------------------------------------------
def _seq_path(name: str) -> Path:
    safe = "".join(c for c in name if c.isalnum() or c in "-_")
    return SEQ_DIR / f"{safe}.json"


def list_sequences():
    if not SEQ_DIR.is_dir():
        return []
    out = []
    for p in sorted(SEQ_DIR.glob("*.json")):
        try:
            d = json.loads(p.read_text(encoding="utf-8"))
            out.append({"name": d.get("name", p.stem), "steps": len(d.get("actions", [])),
                        "saved": d.get("saved", "")})
        except Exception:  # noqa: BLE001
            out.append({"name": p.stem, "steps": 0, "saved": ""})
    return out


def load_sequence(name: str):
    p = _seq_path(name)
    if not p.is_file():
        return None
    try:
        return json.loads(p.read_text(encoding="utf-8"))
    except Exception:  # noqa: BLE001
        return None


def save_sequence(name: str, actions):
    SEQ_DIR.mkdir(parents=True, exist_ok=True)
    d = {"name": name, "actions": actions,
         "saved": datetime.now().strftime("%Y-%m-%d %H:%M:%S")}
    _seq_path(name).write_text(json.dumps(d, ensure_ascii=False, indent=2), encoding="utf-8")
    return d


def delete_sequence(name: str):
    p = _seq_path(name)
    if p.is_file():
        p.unlink()
        return True
    return False


# --------------------------------------------------------------------------
# 掌心相机（UVC，独立 USB 链路；线程抓帧 + MJPEG + 截图联动）
# --------------------------------------------------------------------------
try:
    import cv2
    import numpy as np
    HAS_CV = True
except Exception as _exc:  # noqa: BLE001
    HAS_CV = False
    LIB_INFO.setdefault("cv_error", f"{type(_exc).__name__}: {_exc}")

# RDK X5 走 V4L2；DShow/MSMF 是 Windows 专用，保留仅为兼容旧参数
BACKENDS = {"any": 0 if not HAS_CV else cv2.CAP_ANY,
            "v4l2": 0 if not HAS_CV else getattr(cv2, "CAP_V4L2", cv2.CAP_ANY),
            "dshow": 0 if not HAS_CV else getattr(cv2, "CAP_DSHOW", cv2.CAP_ANY),
            "msmf": 0 if not HAS_CV else getattr(cv2, "CAP_MSMF", cv2.CAP_ANY)}

WARMUP_FRAMES = 15
RETRY_PER_FRAME = 3
FAIL_BEFORE_RECONNECT = 20
RECONNECT_COOLDOWN = 3.0     # 重连失败后的冷却（服务常驻，允许随后插拔相机）


class CameraStream:
    """常驻抓帧线程：预热/重试/断线重连；对外提供 jpeg 与截图。"""

    def __init__(self, index=0, backend_key="any", width=0, height=0):
        self.index = index
        self.backend_key = backend_key
        self.width, self.height = width, height
        self.lock = threading.Lock()
        self.stop_evt = threading.Event()
        self.reopen_evt = threading.Event()  # 请求重开设备（切换索引）
        self.frame = None                    # 最新 BGR 帧
        self.jpeg = None                     # 缓存的 JPEG 字节
        self.jpeg_id = 0
        self.stats = {"open": False, "sim": False, "fps": 0.0, "w": 0, "h": 0,
                      "fails": 0, "reconnects": 0, "backend": backend_key,
                      "index": index, "message": "未启动"}

    # -- 打开/预热/重试（移植 live_preview.py） --
    def _open(self):
        cap = cv2.VideoCapture(self.index, BACKENDS[self.backend_key])
        if cap.isOpened() and (self.width > 0 or self.height > 0):
            if self.width > 0:
                cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
            if self.height > 0:
                cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
        return cap

    @staticmethod
    def _read_stable(cap):
        for _ in range(RETRY_PER_FRAME):
            try:
                ok, frame = cap.read()
            except Exception:  # noqa: BLE001
                ok, frame = False, None
            if ok and frame is not None:
                return True, frame
        return False, None

    def _placeholder(self, text):
        f = np.full((480, 640, 3), 40, dtype=np.uint8)
        cv2.putText(f, text, (150, 245), cv2.FONT_HERSHEY_SIMPLEX, 0.9,
                    (120, 120, 120), 2, cv2.LINE_AA)
        return f

    def _grab_loop(self):
        cap = None
        frames, last_report = 0, time.time()
        fails = 0
        last_retry = 0.0
        while not self.stop_evt.is_set():
            if self.reopen_evt.is_set():      # 页面上切换了相机索引
                self.reopen_evt.clear()
                if cap is not None:
                    try:
                        cap.release()
                    except Exception:  # noqa: BLE001
                        pass
                    cap = None
                with self.lock:
                    self.stats.update(open=False, message=f"切换到相机 {self.index}…")
                self.frame = self._placeholder("SWITCHING CAM")
                last_retry = 0.0
                continue
            if cap is None:
                if time.time() - last_retry < RECONNECT_COOLDOWN:
                    self.stop_evt.wait(0.3)
                    continue
                last_retry = time.time()
                cap = self._open()
                if not cap.isOpened():
                    cap = None
                    with self.lock:
                        self.stats.update(open=False, message=f"无法打开 {self.backend_key}:{self.index}，3s 后重试")
                    self.frame = self._placeholder("NO CAMERA")
                    continue
                for _ in range(WARMUP_FRAMES):
                    try:
                        cap.read()
                    except Exception:  # noqa: BLE001
                        pass
                fails = 0
                with self.lock:
                    self.stats.update(open=True, index=self.index,
                                      reconnects=self.stats["reconnects"],
                                      message="已打开")
            ok, frame = self._read_stable(cap)
            if not ok:
                fails += 1
                with self.lock:
                    self.stats["fails"] = fails
                if fails >= FAIL_BEFORE_RECONNECT:
                    with self.lock:
                        self.stats["reconnects"] += 1
                        self.stats["open"] = False
                        self.stats["message"] = f"连续 {fails} 帧失败，重连…"
                    try:
                        cap.release()
                    except Exception:  # noqa: BLE001
                        pass
                    cap = None
                    self.frame = self._placeholder("RECONNECTING")
                    continue
                continue
            fails = 0
            frames += 1
            now = time.time()
            if now - last_report >= 1.0:
                with self.lock:
                    self.stats["fps"] = frames / (now - last_report)
                    self.stats["w"] = frame.shape[1]
                    self.stats["h"] = frame.shape[0]
                frames, last_report = 0, now
            ok_j, buf = cv2.imencode(".jpg", frame,
                                     [cv2.IMWRITE_JPEG_QUALITY, 80])
            if ok_j:
                with self.lock:
                    self.frame = frame
                    self.jpeg = buf.tobytes()
                    self.jpeg_id += 1
        if cap is not None:
            try:
                cap.release()
            except Exception:  # noqa: BLE001
                pass

    def start(self):
        if not HAS_CV:
            with self.lock:
                self.stats["message"] = "OpenCV 未安装，相机不可用"
            return False
        threading.Thread(target=self._grab_loop, daemon=True).start()
        return True

    def get_jpeg(self) -> bytes | None:
        with self.lock:
            return self.jpeg

    def get_frame(self):
        with self.lock:
            return None if self.frame is None else self.frame.copy()

    def get_stats(self):
        with self.lock:
            return dict(self.stats)

    def set_index(self, index: int):
        self.index = int(index)
        self.reopen_evt.set()
        return True

    def snapshot(self) -> str | None:
        frame = self.get_frame()
        if frame is None:
            return None
        CAP_DIR.mkdir(parents=True, exist_ok=True)
        p = CAP_DIR / f"snap_{datetime.now():%Y%m%d_%H%M%S}.png"
        cv2.imwrite(str(p), frame)
        return str(p)


# --------------------------------------------------------------------------
# Flask 应用
# --------------------------------------------------------------------------
from flask import Flask, Response, jsonify, request, send_from_directory  # noqa: E402

app = Flask(__name__, static_folder="static", static_url_path="/static")
CTRL: HandController | None = None
CAM: CameraStream | None = None


@app.route("/")
def index():
    return send_from_directory("static", "index.html")


# ---------- 手状态与控制 ----------
@app.route("/api/status")
def api_status():
    return jsonify(CTRL.status())


@app.route("/api/move", methods=["POST"])
def api_move():
    d = request.get_json(force=True)
    fid = int(d.get("finger"))
    deg = float(d.get("degree"))
    if fid not in FINGERS:
        return jsonify({"ok": False, "message": "非法关节 ID"}), 400
    return jsonify(CTRL.move_to(fid, deg))


@app.route("/api/move_all", methods=["POST"])
def api_move_all():
    d = request.get_json(force=True)
    target = {str(f): float(v) for f, v in (d.get("target") or {}).items()}
    live = bool(d.get("live"))
    results, skipped = CTRL.move_all(target, settle=0.0 if live else 1.4)
    return jsonify({"ok": True, "results": results, "skipped": skipped})


@app.route("/api/home", methods=["POST"])
def api_home():
    return jsonify(CTRL.home())


@app.route("/api/estop", methods=["POST"])
def api_estop():
    return jsonify(CTRL.estop())


@app.route("/api/clear_error", methods=["POST"])
def api_clear_error():
    return jsonify(CTRL.clear_error())


# ---------- 套袋阶段 ----------
@app.route("/api/phases")
def api_phases():
    return jsonify({"ok": True, "phases": load_phases()})


@app.route("/api/phases", methods=["POST"])
def api_phases_save():
    d = request.get_json(force=True)
    phs = d.get("phases") or []
    if not phs:
        return jsonify({"ok": False, "message": "阶段列表为空"}), 400
    for ph in phs:
        for f in ("1", "2", "3", "4"):
            ph["target"][f] = float(ph["target"][f])
        ph["dwell"] = max(0.0, float(ph.get("dwell", 1.0)))
    save_phases(phs)
    return jsonify({"ok": True, "message": f"已保存 {len(phs)} 个阶段参数"})


@app.route("/api/phases/reset", methods=["POST"])
def api_phases_reset():
    save_phases(json.loads(json.dumps(DEFAULT_PHASES)))
    return jsonify({"ok": True, "message": "已恢复默认阶段参数", "phases": DEFAULT_PHASES})


@app.route("/api/phase/run", methods=["POST"])
def api_phase_run():
    d = request.get_json(force=True)
    phs = load_phases()
    idx = int(d.get("index", 0))
    if idx < 0 or idx >= len(phs):
        return jsonify({"ok": False, "message": "阶段序号非法"}), 400
    return jsonify(CTRL.start_run([phs[idx]], mode="单步"))


@app.route("/api/phase/auto", methods=["POST"])
def api_phase_auto():
    d = request.get_json(force=True)
    phs = load_phases()
    indices = d.get("indices")
    if indices is None:  # 未指定 → 用启用的阶段
        sel = [ph for ph in phs if ph.get("enabled")]
    else:
        sel = [phs[i] for i in map(int, indices) if 0 <= i < len(phs)]
    if not sel:
        return jsonify({"ok": False, "message": "没有勾选的阶段"}), 400
    return jsonify(CTRL.start_run(sel, mode="自动连跑"))


@app.route("/api/phase/status")
def api_phase_status():
    return jsonify(CTRL.run_state)


@app.route("/api/phase/stop", methods=["POST"])
def api_phase_stop():
    return jsonify(CTRL.stop_run())


# ---------- 序列 ----------
@app.route("/api/sequences", methods=["GET", "POST"])
def api_sequences():
    if request.method == "GET":
        return jsonify({"ok": True, "sequences": list_sequences()})
    d = request.get_json(force=True)
    name = (d.get("name") or "").strip()
    actions = d.get("actions") or []
    if not name:
        return jsonify({"ok": False, "message": "序列名不能为空"}), 400
    if not actions:
        return jsonify({"ok": False, "message": "动作列表不能为空"}), 400
    save_sequence(name, actions)
    return jsonify({"ok": True, "message": f"已保存 {name}（{len(actions)} 步）"})


@app.route("/api/sequences/<name>", methods=["GET", "DELETE"])
def api_sequence_item(name):
    if request.method == "GET":
        seq = load_sequence(name)
        return jsonify(seq if seq else {"ok": False, "message": "不存在"})
    delete_sequence(name)
    return jsonify({"ok": True, "message": f"已删除 {name}"})


@app.route("/api/play", methods=["POST"])
def api_play():
    d = request.get_json(force=True)
    return jsonify(CTRL.start_play(d.get("name", ""),
                                   float(d.get("interval", 1.0)),
                                   record=bool(d.get("record"))))


@app.route("/api/play/status")
def api_play_status():
    return jsonify(CTRL.play_state)


@app.route("/api/play/stop", methods=["POST"])
def api_play_stop():
    return jsonify(CTRL.stop_play())


# ---------- 相机 ----------
@app.route("/cam/stream")
def cam_stream():
    if CAM is None:
        return ("camera disabled", 404)
    def gen():
        boundary = "frame"
        last_id = -1
        while True:
            jpg = CAM.get_jpeg()
            if jpg is not None and CAM.get_stats().get("open"):
                with CAM.lock:
                    cur_id = CAM.jpeg_id
                if cur_id != last_id:
                    last_id = cur_id
                    yield (f"--{boundary}\r\nContent-Type: image/jpeg\r\n"
                           f"Content-Length: {len(jpg)}\r\n\r\n").encode() + jpg + b"\r\n"
            time.sleep(0.06)
    return Response(gen(), mimetype="multipart/x-mixed-replace; boundary=frame")


@app.route("/cam/status")
def cam_status():
    if CAM is None:
        return jsonify({"enabled": False})
    st = CAM.get_stats()
    st["enabled"] = True
    return jsonify(st)


@app.route("/cam/set_index", methods=["POST"])
def cam_set_index():
    """页面上直接切换相机索引（免重启，便于多摄像头时挑出掌心相机）。"""
    if CAM is None:
        return jsonify({"ok": False, "message": "相机未启用"}), 404
    d = request.get_json(force=True)
    idx = int(d.get("index", 0))
    if idx < 0 or idx > 7:
        return jsonify({"ok": False, "message": "索引范围 0~7"}), 400
    CAM.set_index(idx)
    return jsonify({"ok": True, "message": f"正在切换到相机 {idx}"})


@app.route("/cam/snapshot", methods=["POST"])
def cam_snapshot():
    """截图联动：保存相机帧 + 当时的关节状态（调参留证）。"""
    if CAM is None:
        return jsonify({"ok": False, "message": "相机未启用"}), 404
    p = CAM.snapshot()
    if p is None:
        return jsonify({"ok": False, "message": "暂无可用帧"}), 503
    snap = CTRL.status()
    j = p[:-4] + ".json"
    Path(j).write_text(json.dumps({"image": p, "joints": snap.get("joints", {}),
                                   "ts": time.time()}, ensure_ascii=False, indent=2),
                       encoding="utf-8")
    return jsonify({"ok": True, "image": p, "joints_file": j,
                    "message": "已保存相机帧 + 关节状态"})


# --------------------------------------------------------------------------
# 主入口
# --------------------------------------------------------------------------
def list_cams(max_index: int):
    caps, info = [], []
    for i in range(max_index):
        cap = cv2.VideoCapture(i, cv2.CAP_ANY)
        if not cap.isOpened():
            continue
        w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        ok, frame = False, None
        for _ in range(RETRY_PER_FRAME):
            try:
                ok, frame = cap.read()
            except Exception:  # noqa: BLE001
                ok, frame = False, None
            if ok and frame is not None:
                break
        info.append((i, w, h, ok))
        if ok:
            caps.append(cap)
        else:
            cap.release()
    print("=== 视频设备枚举（V4L2 / /dev/video*）===")
    for i, w, h, ok in info:
        print(f"  CAM {i}  {w}x{h}  可读帧={'是' if ok else '否'}")
    if not info:
        print("  没有枚举到任何视频设备（检查接线 / 驱动）")
    for c in caps:
        c.release()
    return 0 if info else 1


def main():
    global CTRL, CAM
    ap = argparse.ArgumentParser(description="水果套袋 · 单手调试控制台")
    ap.add_argument("--port", type=int, default=5001)
    ap.add_argument("--host", default="0.0.0.0", help="板端需 0.0.0.0 才能从开发机访问")
    ap.add_argument("--adapter", choices=["mini", "200u", "lys"], default="mini")
    ap.add_argument("--device-id", type=int, default=None)
    ap.add_argument("--sdk", default=None, help="dexhand_sdk_python 目录（默认自动搜索）")
    ap.add_argument("--no-hand", action="store_true", help="不连手，用模拟数据")
    ap.add_argument("--no-cam", action="store_true", help="不开相机")
    ap.add_argument("--cam-index", type=int, default=0, help="相机索引（默认 0 = 掌心相机）")
    ap.add_argument("--cam-backend", default="any", choices=list(BACKENDS))
    ap.add_argument("--list-cam", action="store_true", help="只枚举相机，不启动服务")
    args = ap.parse_args()

    if args.list_cam:
        if not HAS_CV:
            print("OpenCV 未安装，无法枚举相机")
            return 1
        return list_cams(8)

    load_sdk(args.sdk)
    CTRL = HandController(args.adapter, args.device_id)
    if args.no_hand:
        CTRL.sim = True

    if not args.no_cam and HAS_CV:
        CAM = CameraStream(args.cam_index, args.cam_backend)
        CAM.start()

    print("=" * 64)
    print("水果套袋 · 单手调试控制台（DexHand021S + 掌心相机）")
    print("  动态库:", LIB_INFO.get("lib", LIB_INFO.get("import_error", "未加载")))
    print("[连接]", CTRL.connect())
    if not CTRL.sim:
        print("  限流/保护温度:",
              ", ".join(f"{NAME[f]} {CTRL.limits[f][0]}mA/{CTRL.limits[f][1]}℃" for f in FINGERS))
    if CAM is not None:
        print(f"[相机] {args.cam_backend}:{args.cam_index}（MJEPG 见页面）")
    else:
        print("[相机] 未启用（--no-cam / OpenCV 缺失）")
    print(f"\n  打开浏览器访问  http://{args.host}:{args.port}")
    print("  按 Ctrl+C 退出（退出前自动零力矩兜底）")
    print("=" * 64, flush=True)

    stop_evt = threading.Event()

    def sampler():
        while not stop_evt.is_set():
            try:
                CTRL.sample_once()
            except Exception:  # noqa: BLE001
                pass
            stop_evt.wait(0.2)

    threading.Thread(target=sampler, daemon=True).start()

    try:
        app.run(host=args.host, port=args.port, threaded=True, debug=False, use_reloader=False)
    finally:
        stop_evt.set()
        CTRL.close()
        print("\n[退出] 已关闭状态上报与监听，四关节已零力矩兜底。", flush=True)
    return 0


if __name__ == "__main__":
    try:
        code = main()
    except KeyboardInterrupt:
        print("\n[退出] Ctrl+C")
        if CTRL is not None:
            CTRL.close()
        code = 0
    except Exception as exc:  # noqa: BLE001
        print("FATAL %s: %s" % (type(exc).__name__, exc))
        code = 1
    sys.stdout.flush()
    os._exit(code)
