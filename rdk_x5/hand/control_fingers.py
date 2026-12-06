"""DexHand021 S 三指灵巧手 —— 键盘监听单指点动控制（带上下使能 / 零位恢复）。

按键（单键即生效，无需回车）：
  1 / 2 / 3      手指1 / 手指2 / 手指3 弯曲 +STEP°（默认 5°）
  4              旋转关节 +STEP°
  ! / @ / #      手指1 / 2 / 3 -STEP°（即 Shift+1/2/3）
  $              旋转关节 -STEP°（Shift+4）
  0              **回到官方初始姿态**（reset_joints：手指 0~1°、旋转关节 20°）—— 真正的零位
  z              全部关节发 0°（角度传感器零点；注意旋转关节 0° 会让手指贴近相邻手指）
  R              同 0，官方 reset_joints
  e              上使能：微动 ±1° 真正进入保持 + 允许点动
  d              下使能：禁止点动 + 零力矩，手指可徒手掰动
  空格 / x       **急停**：四关节立即零力矩 + 锁定，点动被拒绝，直到按 e 解除
  f              **强制释放**（兜底）：连发 3 轮零力矩 + 清错
  s              打印四关节状态（角度/电流/速度/温度/故障码）
  c              清错
  h              显示帮助
  q              回官方初始姿态 → 下使能 → 退出（安全退出）
  ESC            零力矩兜底后退出（--keep-hold 时保持不动）
  Ctrl+C         急停后退出

自动急停（默认开启，--no-auto-estop 可关）：
  任一关节出现故障码（尤其堵转 0x08）、温度达到保护温度、电流超过限流值时，
  脚本立即对四关节发零力矩并锁定，同时打印恢复步骤。

协议依据（说明书 V1.7 + dexhand_sdk_cpp/include/DexHand.h）：
  - 控制模式：SDK 的模式字节 = 手册模式值 | 0x40
      0x44 CASCADED_PID  ↔ 手册 0x04 关节位置模式
      0x55 HALL_POSLIMIT ↔ 手册 0x05 带限制霍尔位置模式
      0x00 ZERO_TORQUE   ↔ 零力矩（失能 / 自由）
  - 关节位置模式（0x44）目标值 = 目标角度 × 10：
      手指 1~3 范围 [0, 750]  → 0~75°（P2 主动，0~75°）
      旋转关节 ID4：SDK 注释写 [0, 1600]，手册 4.6.1/5.9.1 写 [0, 1080]（0~108°）。
      本脚本按手册取 108° 为上限（更保守），需要放宽用 --rot-max。
  - 0x44 模式下第二个参数（速度/力矩）被固件忽略。
  - 状态读取依赖实时上报缓存：必须先 enable_realtime_response()，否则全为 0。
  - 建议控制指令前先发清错指令，清错与控制命令间隔约 3 ms；
    堵转后需等待 3 s 再发控制命令（说明书 4.7）。
  - 上电后需等待约 5 s 设备启动完成才能通信（说明书 3.6）。

实测结论（2026-12-06，固件 27143，ZLG 100U-mini）：
  1. 0x44 关节位置模式工作正常：三指与旋转关节都能按目标角度到位，
     20° 约 0.45 s、60° 约 0.6 s 到位，状态回读约 25 Hz（每 ~40 ms 刷新一次）。
  2. **保持力矩要靠「真实运动」才进入**（用户实测修正）：
     说明书 5.1.2 流程图写「指令执行结束 → 返回待机模式」，SDK 也没有 enable 接口；
     但把「目标 = 当前角度」发给驱动时它不出力（手指仍可徒手掰动），
     而**点动过一小角度后手指就掰不动了** —— 说明驱动确实会保持位置。
     因此 `e`（上使能）不再只发「目标=当前角度」，而是对每个关节做 ±1° 微动再回位，
     确保驱动真正进入保持。是否保持请用手掰判断，不要看电流（见第 10 条）。
  3. **旋转关节的「阻塞感」是齿轮机械自锁**：它静止时电流同样读 0，
     但齿轮 + 高减速比不可反驱，所以手感有阻力。
     ⚠ 2026-12-06 遗留：旋转关节（Motor 4）在 reset_joints 到 20° 后彻底无响应
     （0x44/0x55 双向都不动、无电流、无故障码、clear_error 无效），需断电重启。
  4. **不要用 0x55 霍尔模式做点动**：实测 0x55 目标 1000 会触发堵转故障
     （error_code=0x08），之后该手指拒绝一切指令，必须清错并等 3 s。本脚本只用 0x44。
  5. **0x66 力矩模式的参数语义以手册为准**：手册 4.6.3 写「目标位置 = Hall 位置 ×10、
     力矩 [50,800]」，SDK 的 021S 注释写「degree×10」是错的。实测 0x66 arg1=300 与
     0x55 hall=300 结果一致（都是 28°），而 0x44 arg1=300 是 30°。
  6. **手指电流读数不可靠**：手指2 在 0x44/0x55/0x66 下连运动过程中都恒读 0；
     只有手指1（0x55）与旋转关节（0x44）出现过真实电流（旋转关节峰值约 400 mA）。
     → 不要用 get_motor_current 做夹持力闭环，请用指尖触觉或外部力传感器。
  7. 状态回读有缓存滞后：偶发「首次读数未变、0.6 s 后复查已到位」，脚本已加复查。
  8. **零位 ≠ 各关节 0°**：实测官方 `reset_joints`（固件初始位置）= 手指 0~1°、
     **旋转关节 20°**。把旋转关节发到 0° 会把手指转过去贴近相邻手指
     （图 4：P3 旋转关节在手指根部）—— 这就是「指2/指3 靠得很近」的原因。
     所以本脚本 `0` = 官方初始姿态（reset_joints），`z` 才是「全部发 0°」。
  9. **上使能必须真实微动才会进入保持**：把「目标=当前角度」发给驱动不会让它出力
     （实测手指仍可徒手掰动）；而点动过一小角度后手指就掰不动了。
     因此 `e` 会对每个关节做一次 ±1° 微动再回位，确保驱动真正进入保持状态。
  10. 手指电流读数不可靠（常恒 0，即使在保持/运动中），不要用它判断是否保持，
      用手掰或用指尖触觉判断。
  11. 兜底：任何退出路径（q / ESC / Ctrl+C / 异常）默认都会对四关节发零力矩，
      避免「脚本关了手还锁着」；需要保留保持力用 --keep-hold。
      另有 `f` 键强制释放（连发 3 轮零力矩 + 清错）。最终兜底是断电重启（等 5 s）。
  12. **「没碰到东西也堵转」的三个成因**（2026-12-06 排查）：
      a) 寄存器表 6.3.3：堵转保护电流默认 **200 mA**，而最大输出电流默认 **250 mA**，
         裕量只有 50 mA；腱绳+齿轮摩擦就能顶到 200 mA 触发堵转（需持续 500 ms）。
         → 可用 `--max-current` 调高最大输出电流（全局设置 0x65，范围 200~500）做对比。
      b) 手指1 机械零位约 **2°**（发 0° 会被顶在 2°，回零也停在 2°），
         继续往下发就顶死堵转。→ 已加每指角度下限，默认 "2,0,0,0"，`--min-deg` 可改。
      c) 指令连发堆积：原实现每条运动前都发清错、上使能连发 8 条指令。
         → 已加全局最小指令间隔 `--cmd-gap`（默认 80 ms），并改为**只在有故障时清错**
         （`--clear-before-move` 可恢复旧行为）。
      另：手指之间互相顶住也会堵转（照片里两指几乎并拢）。
  13. Windows 下 `msvcrt.getwch()` 把 Ctrl+C 当普通字符 `\\x03` 返回，不会抛
      KeyboardInterrupt —— 已单独处理为「急停后退出」。

安全边界：
  - **每次启动默认强制「清故障 + 回官方初始姿态」**（会真实动作，约 3 s）；
    用 --no-startup-home 可跳过（例外：旋转关节卡死、只想读状态时）。
  - 启动复位之后的点动仍必须先按 e 上使能，1/2/3/4 才会动。
  - 目标角度在软件侧夹紧到 [0, 上限]，到限位时拒绝并提示。
  - 每次点动后回读实际角度，偏差过大给出告警。
  - 退出（q）先回官方初始姿态再下使能；ESC/Ctrl+C 走零力矩兜底。

用法（仓库根目录执行）：
  python cli/hand/control_fingers.py
  python cli/hand/control_fingers.py --step 2            # 每次 2°
  python cli/hand/control_fingers.py --no-startup-home    # 例外：跳过启动强制复位
  python cli/hand/control_fingers.py --keys "e,1,1,s,0,d,q"   # 非交互回放，便于复现测试
  python cli/hand/control_fingers.py --csv log/ctrl.csv  # 记录每条指令与电流峰值
"""
import argparse
import csv
import json
import os
import platform
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))  # rdk_x5/hand -> ~/piper_test
# SDK 目录：仓库 sdk/dexrobot/（内含 dexhand_sdk_python、dexhand_sdk_cpp）
SDK_BASE = os.path.join(ROOT, "sdk", "dexrobot")
if not os.path.isdir(os.path.join(SDK_BASE, "dexhand_sdk_python")):
    SDK_BASE = os.path.join(ROOT, "sdk", "dexrobot")  # 兼容仓库内 vendor 旧布局
SDK = os.path.join(SDK_BASE, "dexhand_sdk_python")
sys.path.insert(0, SDK)

SYSTEM = platform.system()
LIB_INFO = {}


def _prepare_windows():
    win = os.path.join(SDK, "cpp", "sdk", "lib", "windows")
    os.add_dll_directory(win)
    if os.path.isdir(os.path.join(win, "kerneldlls")):
        os.add_dll_directory(os.path.join(win, "kerneldlls"))
    latest = os.path.join(SDK_BASE, "dexhand_sdk_cpp", "lib", "windows", "dexhand.dll")
    if os.path.exists(latest):
        os.add_dll_directory(os.path.dirname(latest))
        kd = os.path.join(os.path.dirname(latest), "kerneldlls")
        if os.path.isdir(kd):
            os.add_dll_directory(kd)
    return latest


def _prepare_linux():
    arch = "x86_64" if platform.machine() in ("x86_64", "AMD64") else "aarch64"
    libdir = os.path.join(SDK, "cpp", "sdk", "lib", "linux", arch)
    os.environ["LD_LIBRARY_PATH"] = libdir + os.pathsep + os.environ.get("LD_LIBRARY_PATH", "")
    from ctypes import CDLL, RTLD_GLOBAL
    for dep in ("libusb-1.0.so", "libserial.so", "libusbcanfd.so"):
        p = os.path.join(libdir, dep)
        if os.path.exists(p):
            try:
                CDLL(p, mode=RTLD_GLOBAL)
            except OSError:
                pass
    return os.path.join(libdir, "libdexhand.so")


import dexhand.dexhand as _dh  # noqa: E402
from dexhand import DexHand021S  # noqa: E402
from dexhand.dexhand import AdapterType  # noqa: E402

if SYSTEM == "Windows":
    _latest = _prepare_windows()
    if os.path.exists(_latest):
        from ctypes import CDLL
        _dh.LibDexHand = CDLL(_latest)
        LIB_INFO["lib"] = os.path.relpath(_latest, ROOT)
    else:
        LIB_INFO["lib"] = "dexhand_sdk_python/cpp/sdk/lib/windows/dexhand.dll (旧版)"
else:
    # RDK X5 / aarch64：官方 Python SDK 子模块 cpp/sdk 的 libdexhand.so 缺 3 个
    # 触觉增量导出（与 Windows 上踩过的坑相同）。deploy.sh hand-setup 会把完整版
    # 覆盖到 cpp/sdk 目录；这里再用绝对路径加载一次完整库，作为双保险。
    _full = os.path.join(SDK_BASE, "dexhand_sdk_cpp", "lib", "linux",
                         "aarch64" if platform.machine() not in ("x86_64", "AMD64") else "x86_64",
                         "libdexhand.so")
    if os.path.exists(_full):
        from ctypes import CDLL, RTLD_GLOBAL
        for dep in ("libusb-1.0.so", "libserial.so", "libusbcanfd.so"):
            _p = os.path.join(os.path.dirname(_full), dep)
            if os.path.exists(_p):
                try:
                    CDLL(_p, mode=RTLD_GLOBAL)
                except OSError:
                    pass
        _dh.LibDexHand = CDLL(_full, mode=RTLD_GLOBAL)
        LIB_INFO["lib"] = os.path.relpath(_full, ROOT)
    else:
        LIB_INFO["lib"] = os.path.relpath(_prepare_linux(), ROOT)
        LIB_INFO["warning"] = "未找到完整版 libdexhand.so，触觉增量接口可能缺失"

# ---------------- 控制模式（SDK 值 = 手册值 | 0x40）----------------
MODE_JOINT_POS = 0x44   # 关节位置模式：目标 = 角度 × 10
MODE_HALL_LIMIT = 0x55  # 带限制霍尔位置模式：目标 = 霍尔位置，速度 = °/s×100
MODE_ZERO_TORQUE = 0x00  # 零力矩（失能）

FINGERS = (1, 2, 3, 4)
NAME = {1: "手指1", 2: "手指2", 3: "手指3", 4: "旋转关节"}
DEFAULT_MAX = {1: 75.0, 2: 75.0, 3: 75.0, 4: 108.0}  # 手册 3.2 / 4.6.1
# 实测机械零位下限：手指1 发 0° 会被顶在约 2°（回零也停在 2°），再往下就堵转
DEFAULT_MIN = {1: 2.0, 2: 0.0, 3: 0.0, 4: 0.0}
# 实测官方 reset_joints 的初始位置（2026-12-06，固件 27143）
OFFICIAL_HOME = {1: 0.0, 2: 0.0, 3: 0.0, 4: 20.0}
ERR_BITS = [(0x01, "电流异常"), (0x02, "电压异常"), (0x04, "温度异常"),
            (0x08, "堵转/过载"), (0x10, "舵机硬件错误")]

HELP = """
按键：
  1 / 2 / 3      手指1/2/3  +{step}°        ! / @ / #   手指1/2/3  -{step}°（Shift+数字）
  4              旋转关节    +{step}°        $           旋转关节    -{step}°
  0 / R          **官方初始姿态**（reset_joints：手指 0~1°、旋转关节 20°）← 真正的零位
  z              全部关节发 0°（旋转关节 0° 会让手指贴近相邻手指，慎用）
  e              上使能（±1° 微动真正进入保持）   d   下使能（禁运动 + 零力矩）
  空格 / x       **急停**（零力矩 + 锁定）         f   **强制释放**（连发 3 轮零力矩 + 清错）
  s              打印状态                          c   清错
  h              帮助                              q   回官方初始 → 失能 → 退出
  ESC            零力矩兜底后退出                  Ctrl+C  急停后退出

重要：
  * 每次启动已自动强制清错 3 轮 + reset_joints 回官方初始姿态（手指会动），
    之后才能按 e 点动；要跳过加 --no-startup-home。
  * 零位不是「各关节 0°」：官方初始位置是手指 0~1° + **旋转关节 20°**。
    旋转关节发 0° 会把手指转过去贴在一起（你照片里指2/指3 并拢就是这个原因）。
  * 上使能必须真实微动才进入保持：只发「目标=当前角度」驱动不出力（手指仍可掰动）；
    点动过一小角度后手指就掰不动了。脚本的 e 会做 ±1° 微动再回位。
  * 手指电流读数不可靠（常恒 0，即使在保持中），判断是否保持请用手掰或用指尖触觉。
  * 退出默认会零力矩兜底（--keep-hold 可保留保持力）；卡死时用 f，仍不行就断电重启（等 5 s）。
  * 只用 0x44 点动。0x55 霍尔目标过大易触发堵转(0x08)，之后该手指拒绝指令，需清错+等 3 s。
""".strip()


# ---------------- 单键读取 ----------------
def read_key():
    if SYSTEM == "Windows":
        import msvcrt
        ch = msvcrt.getwch()
        if ch in ("\x00", "\xe0"):      # 功能键/方向键：吃掉第二个字节
            msvcrt.getwch()
            return None
        return ch
    import termios
    import tty
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    try:
        tty.setcbreak(fd)
        ch = sys.stdin.read(1)
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)
    return ch


def decode_err(code):
    if code is None:
        return "-"
    if code == 0:
        return "OK"
    return "|".join(n for b, n in ERR_BITS if code & b) or ("0x%02X" % code)


class Hand:
    def __init__(self, args):
        self.args = args
        atype = {"mini": AdapterType.ZLG_MINI,
                 "200u": AdapterType.ZLG_200U,
                 "lys": AdapterType.LYS_MINI}[args.adapter]
        print("[0] 动态库:", LIB_INFO.get("lib"), flush=True)
        print("[1] 打开 CANFD 盒 (adapter=%s, index=0) ..." % args.adapter, flush=True)
        self.h = DexHand021S(adapter_type=atype, adapter_index=0)
        if not self.h.instance:
            raise RuntimeError("create_021s 返回空实例：CAN 盒打开失败（驱动/被占用/权限）")
        self.h.listen(True)
        time.sleep(0.25)
        dev = args.device_id if args.device_id is not None else self.h.get_device_id(channel=0)
        if not dev or dev == 0xFF or dev > 127:
            raise RuntimeError("未收到应答 (device_id=%r)：未上电 / CAN 未接 / 启动未完成(需等5s)" % (dev,))
        self.dev = dev
        self.fw = self.h.get_firmware_version(dev)
        print("    ✓ device_id = %d, firmware = %d (0x%04X)" % (dev, self.fw, self.fw), flush=True)
        # 状态读取依赖上报缓存，必须开启
        self.h.enable_realtime_response(dev, True)
        time.sleep(0.3)
        self.enabled = False
        self.estopped = False
        self._last_cmd = 0.0
        self._cmd_count = 0
        self.limits = {}
        for fid in FINGERS:
            try:
                self.limits[fid] = (self.h.get_safe_current(dev, fid),
                                    self.h.get_safe_temperature(dev, fid))
            except Exception:  # noqa: BLE001
                self.limits[fid] = (None, None)
        self.target = {}
        self.maxdeg = dict(DEFAULT_MAX)
        self.mindeg = dict(DEFAULT_MIN)
        if args.rot_max:
            self.maxdeg[4] = args.rot_max
        if args.min_deg:
            vals = [float(x) for x in args.min_deg.split(",")]
            for i, fid in enumerate(FINGERS):
                if i < len(vals):
                    self.mindeg[fid] = vals[i]
        # 可选：调高最大输出电流（全局设置 0x65，范围 [200,500] mA，默认 250）
        if args.max_current:
            for fid in FINGERS:
                try:
                    self.h.set_safe_current(dev, fid, args.max_current)
                except Exception as exc:  # noqa: BLE001
                    print("    ! %s 设置最大电流失败: %s" % (NAME[fid], exc))
            time.sleep(0.1)
            got = [self.h.get_safe_current(dev, f) for f in FINGERS]
            print("    ✓ 最大输出电流已设为 %s mA（读回 %s）" % (args.max_current, got))
        print("    角度下限（机械零位）: %s" % ", ".join(
            "%s %.1f°" % (NAME[f], self.mindeg[f]) for f in FINGERS))
        self.csv = None
        self.writer = None
        if args.csv:
            os.makedirs(os.path.dirname(os.path.abspath(args.csv)), exist_ok=True)
            self.csv = open(args.csv, "a", newline="", encoding="utf-8")
            self.writer = csv.writer(self.csv)
            if not os.path.getsize(args.csv):
                self.writer.writerow(["t_unix", "event", "finger", "mode", "target_deg",
                                      "actual_deg", "cur_peak_mA", "cur_end_mA",
                                      "vel", "temp", "err"])
        self.resync()

    # ---------- 读状态 ----------
    def deg(self, fid):
        try:
            return float(self.h.get_joint_degree(self.dev, fid))
        except Exception:  # noqa: BLE001
            return None

    def snap(self, fid):
        g = self.h
        d = self.dev
        def s(fn):
            try:
                return fn(d, fid)
            except Exception:  # noqa: BLE001
                return None
        return {"deg": s(g.get_joint_degree), "cur": s(g.get_motor_current),
                "vel": s(g.get_motor_velocity), "temp": s(g.get_motor_temperature),
                "err": s(g.get_error_code)}

    def resync(self):
        """把内部目标角度对齐到实际读数。"""
        for fid in FINGERS:
            d = self.deg(fid)
            self.target[fid] = 0.0 if d is None else max(0.0, min(self.maxdeg[fid], d))

    def status(self, title="状态"):
        print("\n--- %s ---" % title)
        print("    %-6s %8s %8s %8s %8s %8s  %s" %
              ("关节", "角度°", "电流mA", "速度°/s", "温度℃", "故障", "目标° / 官方初始°"))
        for fid in FINGERS:
            s = self.snap(fid)
            print("    %-6s %8s %8s %8s %8s %8s  %6.1f / %5.1f  %s" % (
                NAME[fid],
                "%.2f" % s["deg"] if s["deg"] is not None else "--",
                s["cur"] if s["cur"] is not None else "--",
                s["vel"] if s["vel"] is not None else "--",
                s["temp"] if s["temp"] is not None else "--",
                s["err"] if s["err"] is not None else "--",
                self.target[fid], OFFICIAL_HOME[fid], decode_err(s["err"])))
        d4 = self.snap(4)["deg"]
        if d4 is not None and d4 < 15.0:
            print("    ⚠ 旋转关节 %.1f° 明显小于官方初始 20°：手指可能贴近相邻手指，"
                  "按 0 回到官方初始姿态" % d4)
        print("    使能: %s" % ("已上使能（可点动；驱动保持位置）" if self.enabled
                              else "未使能（零力矩/待机，点动被禁止）"))
        if self.estopped:
            print("    !! 急停锁定中：按 c 清错 → 按 s 复查 → 按 e 解除")
        self.auto_estop_check()

    # ---------- 急停 ----------
    def estop(self, reason="手动急停"):
        """四关节立即零力矩 + 锁定。零力矩是本手最安全的状态。"""
        for fid in FINGERS:
            try:
                self.h.move_finger(self.dev, fid, 0, 0, MODE_ZERO_TORQUE, 0)
            except Exception as exc:  # noqa: BLE001
                print("    ! %s 急停指令失败: %s" % (NAME[fid], exc))
            time.sleep(0.01)
        self.enabled = False
        self.estopped = True
        print("\n" + "!" * 68)
        print("!! 急停已触发：%s" % reason)
        print("!! 四关节已发零力矩(0x00)，点动已锁定。")
        print("!! 可用按键：")
        print("!!   空格 / x  再次急停          f  强制释放（连发 3 轮零力矩+清错）")
        print("!!   d         手动下使能（零力矩）  c  清错        s  复查状态")
        print("!!   0         回官方初始姿态（需先按 e 解除锁定）")
        print("!!   e         解除锁定并重新允许点动")
        print("!! 恢复步骤：")
        print("!!   1) 确认手指周围无异物、无夹持风险（手指之间互相顶住也会堵转）；")
        print("!!   2) 现在是零力矩，手指/旋转关节可徒手掰动，先手动掰回大致姿态；")
        print("!!   3) 按 c 清错；按 s 复查状态；")
        print("!!   4) 确认正常后按 e 解除锁定；需要标准姿态按 0；")
        print("!!   5) 若仍无响应：按 f 强制释放；再不行断电重启（上电后等 5 s）。")
        print("!" * 68 + "\n")
        if self.writer:
            self.writer.writerow([round(time.time(), 3), "急停", 0, "0x00", None, None,
                                  None, None, None, None, reason])
            self.csv.flush()

    def auto_estop_check(self):
        """超温 / 超流 / 硬件故障 → 急停锁定；堵转(0x08) 默认只告警+清错+等 3 s。"""
        if self.estopped or not self.args.auto_estop:
            return False
        for fid in FINGERS:
            s = self.snap(fid)
            lim_cur, lim_tmp = self.limits.get(fid, (None, None))
            err = s["err"] or 0
            if err & 0x08:
                msg = "%s 堵转/过载（实测 %.1f°）" % (NAME[fid], s["deg"] if s["deg"] is not None else -1)
                if self.args.estop_on_stall:
                    self.estop(msg)
                    return True
                print("    ⚠ %s：已自动清错并等 3 s；未锁定（--estop-on-stall 可改为急停锁定）" % msg)
                self.clear_error(quiet=True)
                time.sleep(3.0)
                continue
            if err:
                self.estop("%s 故障码 %s" % (NAME[fid], decode_err(err)))
                return True
            if lim_tmp and s["temp"] is not None and s["temp"] >= lim_tmp:
                self.estop("%s 温度 %s℃ 达到保护温度 %s℃" % (NAME[fid], s["temp"], lim_tmp))
                return True
            if lim_cur and s["cur"] is not None and abs(s["cur"]) > lim_cur:
                self.estop("%s 电流 %s mA 超过限流 %s mA" % (NAME[fid], s["cur"], lim_cur))
                return True
        return False

    def _guard(self):
        if self.estopped:
            print("    ✗ 急停锁定中：c 清错 → s 复查 → e 解除；"
                  "d 手动下使能 / f 强制释放 / 空格 急停 / 0 回官方初始姿态（需先 e 解除）")
            return True
        return False

    # ---------- 发指令 ----------
    def _clear_if_needed(self, fid):
        s = self.snap(fid)
        if s["err"]:
            print("    ! %s 故障 %s，先清错" % (NAME[fid], decode_err(s["err"])))
            self.clear_error(quiet=True)
            if s["err"] & 0x08:     # 堵转需等 3 s
                print("    ! 检测到堵转/过载，等待 3 s 后再发指令（说明书 4.7）")
                time.sleep(3.0)
            return True
        if self.args.clear_before_move:
            self.clear_error(quiet=True)
        return False

    def _send(self, fid, deg, mode=MODE_JOINT_POS, arg2=0):
        # 指令节流：避免连发堆积（说明书 5.8.1 也要求控制帧之间留间隔）
        gap = time.time() - self._last_cmd
        if gap < self.args.cmd_gap:
            time.sleep(self.args.cmd_gap - gap)
        arg1 = int(round(deg * 10))
        self.h.move_finger(self.dev, fid, arg1, arg2, mode, self.args.delay)
        self._last_cmd = time.time()
        self._cmd_count += 1
        return arg1

    def move_to(self, fid, deg, tag="点动"):
        lo, hi = self.mindeg[fid], self.maxdeg[fid]
        deg = max(lo, min(hi, deg))
        before = self.deg(fid)
        self._clear_if_needed(fid)
        arg1 = self._send(fid, deg)
        self.target[fid] = deg
        # 运动过程中采样电流峰值
        t0 = time.time()
        peak, last = 0, None
        while time.time() - t0 < self.args.settle:
            s = self.snap(fid)
            if s["cur"] is not None:
                peak = max(peak, abs(s["cur"]))
            last = s
            if s["deg"] is not None and abs(s["deg"] - deg) < 1.0 and time.time() - t0 > 0.12:
                break
            time.sleep(0.03)
        if last is None:
            last = self.snap(fid)
        ok = last["deg"] is not None and abs(last["deg"] - deg) <= 2.0
        # 状态缓存有滞后：未到位时再等 0.6 s 复查一次，避免误报
        if not ok and last["err"] is None:
            time.sleep(0.6)
            re = self.snap(fid)
            if re["deg"] is not None and abs(re["deg"] - deg) <= 2.0:
                last, ok = re, True
                print("    (复查：%s 实际已到位 %.2f°，首次读数为缓存滞后)" % (NAME[fid], re["deg"]))
        # 指令无响应：目标与实际差 >2°，但读数完全没变（且无故障码）
        no_resp = (last["deg"] is not None and not ok and not last["err"]
                   and abs(last["deg"] - before) < 0.5 and abs(deg - before) > 2.0)
        print("    %s %s → 目标 %.1f° (arg1=%d, mode=0x%02X) | 实测 %s° | 电流峰值 %s mA / 末值 %s mA | 温度 %s℃ | %s %s" % (
            tag, NAME[fid], deg, arg1, MODE_JOINT_POS,
            "%.2f" % last["deg"] if last["deg"] is not None else "--",
            peak, last["cur"], last["temp"],
            "✓" if ok else "⚠ 未到位", decode_err(last["err"])))
        if no_resp:
            print("    ! %s 读数停在 %.1f° 未变化且无故障码。可能是状态缓存滞后——先按 s 复查；"
                  "若仍不动，再考虑机械卡滞/驱动保护，断电重启（等 5 s）后重试" % (NAME[fid], last["deg"]))
        # 到位后复查故障：堵转会让固件拒绝后续指令
        if last["err"]:
            print("    ! %s 运动后出现故障 %s：已自动清错" % (NAME[fid], decode_err(last["err"])))
            self.clear_error(quiet=True)
            if last["err"] & 0x08:
                print("    ! 堵转/过载：等 3 s 才接受下一条指令。常见原因：手指之间互相顶住、"
                      "目标低于机械零位（手指1 约 2°）、或连发指令堆积")
                time.sleep(3.0)
        if self.writer:
            self.writer.writerow([round(time.time(), 3), tag, fid, "0x%02X" % MODE_JOINT_POS,
                                  deg, last["deg"], peak, last["cur"], last["vel"],
                                  last["temp"], last["err"]])
            self.csv.flush()
        self.auto_estop_check()
        return ok

    def jog(self, fid, delta):
        if self._guard():
            return
        if not self.enabled:
            print("    ✗ 未使能：请先按 e 上使能（当前为待机/零力矩）")
            return
        cur = self.deg(fid)
        base = self.target[fid]
        if cur is not None and abs(cur - base) > 3.0:
            print("    ! %s 实际 %.1f° 与记录目标 %.1f° 偏差 >3°，以实际为准重新对齐" %
                  (NAME[fid], cur, base))
            base = cur
            self.target[fid] = cur
        want = base + delta
        lim = self.maxdeg[fid]
        lo = self.mindeg[fid]
        if want > lim + 1e-6:
            print("    ✗ %s 已在上限 %.1f°，无法再 +%g°" % (NAME[fid], lim, delta))
            return
        if want < lo - 1e-6:
            print("    ✗ %s 已在机械零位下限 %.1f°（再往下会顶死堵转），无法再 %g°" %
                  (NAME[fid], lo, delta))
            return
        self.move_to(fid, want)

    def enable(self):
        if self.estopped:
            print("    → 解除急停锁定（请先确认手指周围安全）")
            self.estopped = False
        # 上使能前先把各关节故障清掉，否则固件会忽略指令
        for fid in FINGERS:
            self._clear_if_needed(fid)
        self.resync()
        # 关键：目标=当前角度不会让驱动出力，必须做一次真实微动才进入保持。
        # 但微动方向要避开机械零位：手指在 0~3° 时正向微动，顶到限位会立刻堵转。
        step = self.args.engage_step
        if step <= 0:
            print("    （--engage-step 0：跳过微动，仅允许点动，不保证进入保持）")
        for fid in FINGERS:
            base = self.target[fid]
            if step <= 0:
                self._send(fid, base)
                continue
            # 手指 1~3 机械零位实测约 0~6°，微动一律往正向；旋转关节同理
            up = base + step
            if up > self.maxdeg[fid]:
                up = base - step
            self._send(fid, up)
            time.sleep(self.args.cmd_gap + 0.06)
            self._send(fid, base)
            time.sleep(self.args.cmd_gap + 0.06)
        time.sleep(0.3)
        self.enabled = True
        print("    ✓ 已上使能：四关节已做 ±%g° 微动并回位（指令间隔 %.0f ms），驱动应进入保持" %
              (step, self.args.cmd_gap * 1000))
        print("      请用手掰一下确认：点动过的关节应当掰不动。若仍可掰动，说明该关节未真正进入保持。")
        print("      提示：手指之间互相顶住、或目标低于机械零位（手指1 约 2°）都会触发堵转。")

    def disable(self):
        for fid in FINGERS:
            try:
                self.h.move_finger(self.dev, fid, 0, 0, MODE_ZERO_TORQUE, self.args.delay)
            except Exception as exc:  # noqa: BLE001
                print("    ! %s 下使能失败: %s" % (NAME[fid], exc))
            time.sleep(0.03)
        time.sleep(0.25)
        self.enabled = False
        print("    ✓ 已下使能：零力矩模式(0x00)，点动被软件禁止，手指应可徒手掰动")

    def force_release(self):
        """兜底：连发 3 轮零力矩 + 清错，用于卡死/锁死时强行释放。"""
        print("    → 强制释放：连发 3 轮零力矩 + 清错 ...")
        for rnd in range(3):
            for fid in FINGERS:
                try:
                    self.h.move_finger(self.dev, fid, 0, 0, MODE_ZERO_TORQUE, 0)
                except Exception as exc:  # noqa: BLE001
                    print("    ! %s 第%d轮失败: %s" % (NAME[fid], rnd + 1, exc))
                time.sleep(0.01)
            try:
                self.h.clear_error(self.dev)
            except Exception:  # noqa: BLE001
                pass
            time.sleep(0.2)
        self.enabled = False
        self.estopped = True
        print("    ✓ 已强制释放并锁定。若手指仍锁死：只能断电重启（上电后等 5 s）。")

    def home(self):
        """官方初始姿态：reset_joints（手指 0~1°、旋转关节 20°）。"""
        if self._guard():
            return
        if not self.enabled:
            print("    ✗ 未使能：请先按 e 上使能")
            return
        print("    → 官方 reset_joints（固件初始位置：手指 0~1°、旋转关节 20°）...")
        self.h.reset_joints(self.dev)
        time.sleep(2.5)
        self.resync()
        print("    ✓ 已回到官方初始姿态，请人工复核手指间距（应呈张开/舒展，不应并拢）")

    def zero_all(self):
        """全部关节发 0°（角度传感器零点）。注意：旋转关节 0° 会让手指贴近相邻手指。"""
        if self._guard():
            return
        if not self.enabled:
            print("    ✗ 未使能：请先按 e 上使能")
            return
        print("    ! 注意：旋转关节发 0° 会把手指转过去贴近相邻手指，这不是舒展姿态；"
              "要标准零位请按 0")
        print("    ! 各关节已按机械零位下限夹紧：%s" % ", ".join(
            "%s %.1f°" % (NAME[f], self.mindeg[f]) for f in FINGERS))
        for fid in FINGERS:
            self.move_to(fid, self.mindeg[fid], tag="置零")
            time.sleep(0.05)

    def clear_error(self, quiet=False):
        gap = time.time() - self._last_cmd
        if gap < self.args.cmd_gap:
            time.sleep(self.args.cmd_gap - gap)
        self.h.clear_error(self.dev)
        self._last_cmd = time.time()
        time.sleep(0.003)          # 说明书 4.7：清错与控制命令间隔约 3 ms
        if not quiet:
            print("    ✓ 已发送清错指令")

    def startup_reset(self):
        """每次启动强制：清故障 -> 回官方初始姿态（零位）-> 复查。

        与 home() 的区别：不受 enabled 门禁限制、不需要先按 e，且清错是
        「强制多轮」（不检查当前是否有故障），确保上一次运行残留的故障
        （尤其堵转 0x08）不会让固件忽略后续控制指令。
        回零位按项目定义采用官方 reset_joints（手指 0~1°、旋转关节 20°），
        不是 z 的「全发 0°」——后者会让手指贴在一起互顶堵转。
        """
        print("\n" + "=" * 64)
        print("[启动强制复位] 即将自动清故障 + 回官方初始姿态，手指会动作")
        print("=" * 64, flush=True)
        # 1) 强制多轮清错：故障状态下固件会忽略控制指令（见 enable() 注释）
        for rnd in range(3):
            try:
                self.clear_error(quiet=True)
            except Exception as exc:  # noqa: BLE001
                print("    ! 第 %d 轮清错失败: %s" % (rnd + 1, exc))
            time.sleep(0.2)
        print("    ✓ 已强制清错 3 轮（不检查原故障状态）")
        # 2) 回官方初始姿态（真正的零位）
        try:
            print("    -> 官方 reset_joints（固件初始位置：手指 0~1°、旋转关节 20°）...")
            self.h.reset_joints(self.dev)
            time.sleep(2.5)
            print("    ✓ 已回到官方初始姿态")
        except Exception as exc:  # noqa: BLE001
            print("    !! reset_joints 失败: %s" % exc)
            print("       后续点动可能基于错误目标角度，建议 24V 断电等 5 s 重启后再试")
        # 3) 回零过程可能触发新故障，再清一轮并同步内部目标角度
        try:
            self.clear_error(quiet=True)
        except Exception:  # noqa: BLE001
            pass
        time.sleep(0.1)
        self.resync()
        # 4) 复查四关节故障码
        bad = {}
        for fid in FINGERS:
            err = self.snap(fid)["err"]
            if err not in (None, 0):
                bad[fid] = err
        if bad:
            print("    !! 复位后仍有故障：%s" % ", ".join(
                "%s=%s(%s)" % (NAME[f], e, decode_err(e)) for f, e in bad.items()))
            print("       按 c 再清错 / f 强制释放；仍不行则 24V 断电等 5 s 重启")
        else:
            print("    ✓ 四关节故障码全 0，可开始点动（先按 e 上使能）")
        self._last_cmd = time.time()

    def close(self):
        # 兜底：退出时默认把四关节打到零力矩，避免「脚本关了手还锁着」
        if not getattr(self.args, "keep_hold", False):
            for fid in FINGERS:
                try:
                    self.h.move_finger(self.dev, fid, 0, 0, MODE_ZERO_TORQUE, 0)
                except Exception:  # noqa: BLE001
                    pass
                time.sleep(0.01)
            print("    [兜底] 退出前已对四关节发零力矩（如需保留保持力请用 --keep-hold）")
        try:
            self.h.enable_realtime_response(self.dev, False)
        except Exception:  # noqa: BLE001
            pass
        try:
            self.h.listen(False)
        except Exception:  # noqa: BLE001
            pass
        if self.csv:
            self.csv.close()


KEYMAP = {
    "1": (1, +1), "2": (2, +1), "3": (3, +1), "4": (4, +1),
    "!": (1, -1), "@": (2, -1), "#": (3, -1), "$": (4, -1),
}


def main():
    ap = argparse.ArgumentParser(description="DexHand021 S 键盘监听单指点动控制")
    ap.add_argument("--step", type=float, default=5.0, help="每次点动角度（默认 5°）")
    ap.add_argument("--rot-max", type=float, default=None,
                    help="旋转关节角度上限（默认按手册 108°；SDK 注释允许到 160）")
    ap.add_argument("--settle", type=float, default=1.2, help="单次点动到位等待上限秒（默认 1.2）")
    ap.add_argument("--delay", type=int, default=10, help="指令延迟执行毫秒（SDK exec_delay，默认 10）")
    ap.add_argument("--adapter", choices=["mini", "200u", "lys"], default="mini")
    ap.add_argument("--device-id", type=int, default=None)
    ap.add_argument("--no-clear", action="store_true", help="（已废弃，保留兼容）")
    ap.add_argument("--clear-before-move", action="store_true",
                    help="每条运动指令前都发清错（手册建议，但会显著增加指令量，默认只在有故障时清错）")
    ap.add_argument("--cmd-gap", type=float, default=0.08,
                    help="任意两条指令之间的最小间隔秒（默认 0.08，防止连发堆积）")
    ap.add_argument("--engage-step", type=float, default=1.0,
                    help="上使能微动幅度（默认 1°；0 = 不微动，不保证进入保持）")
    ap.add_argument("--estop-on-stall", action="store_true",
                    help="堵转(0x08)时也急停锁定（默认只告警+清错+等 3 s，避免误锁）")
    ap.add_argument("--min-deg", default=None,
                    help='各关节角度下限（机械零位），逗号分隔"手指1,手指2,手指3,旋转关节"，'
                         '默认 "2,0,0,0"（手指1 发 0° 会顶在约 2°）')
    ap.add_argument("--max-current", type=int, default=None,
                    help="启动时把最大输出电流设为该值 mA（全局设置 0x65，范围 200~500，默认 250）。"
                         "堵转保护电流默认 200 mA，比最大输出电流还低，裕量小易误报堵转")
    ap.add_argument("--no-home-on-exit", action="store_true",
                    help="按 q 退出时不回零，只下使能（手指有卡滞风险时用）")
    ap.add_argument("--no-auto-estop", dest="auto_estop", action="store_false",
                    help="关闭自动急停（故障/超温/超流时不再自动零力矩）")
    ap.add_argument("--keep-hold", action="store_true",
                    help="退出时不发零力矩，保留驱动保持状态（默认退出会零力矩兜底）")
    ap.add_argument("--no-startup-home", dest="startup_home", action="store_false",
                    help="跳过启动时的强制清错+回官方初始姿态（默认每次启动都执行）")
    ap.set_defaults(auto_estop=True, startup_home=True)
    ap.add_argument("--keys", default=None,
                    help='非交互回放，如 "e,1,1,s,0,d,q"（逗号分隔，q 结束）')
    ap.add_argument("--gap", type=float, default=0.6, help="--keys 回放时按键间隔秒")
    ap.add_argument("--csv", default=None, help="把每条指令与电流峰值写入 CSV")
    ap.add_argument("--json", default=None, help="退出时把最终状态写入 JSON")
    args = ap.parse_args()

    hand = Hand(args)
    print(HELP.format(step="%g" % args.step))
    print("\n常用操作速查：")
    print("  e 上使能   d 手动下使能   空格/x 急停   f 强制释放")
    print("  0 回官方初始姿态（手指 0~1°、旋转关节 20°）   z 全部发 0°（慎用）")
    print("  1/2/3/4 点动 +%g°   Shift+1/2/3/4 点动 -%g°   s 状态   c 清错   q 安全退出" %
          (args.step, args.step))
    print("  指令最小间隔 %.0f ms；上使能微动 %g°；堵转默认只告警不锁定（--estop-on-stall 可锁定）\n" %
          (args.cmd_gap * 1000, args.engage_step))

    scripted = [k.strip() for k in args.keys.split(",")] if args.keys else None
    last_cmd = 0.0
    try:
        # 放在 try 内：若复位过程抛异常，finally 仍会对四关节发零力矩兜底
        if args.startup_home:
            hand.startup_reset()
            hand.status("启动强制复位后的状态")
        else:
            print("\n[启动] --no-startup-home：跳过强制清错/回零（本次启动不发任何运动指令）")
            hand.status("启动状态（未发任何运动指令）")
        while True:
            if scripted is not None:
                if not scripted:
                    break
                ch = scripted.pop(0)
                if ch == "":
                    continue
                time.sleep(args.gap)
            else:
                try:
                    ch = read_key()
                except KeyboardInterrupt:
                    hand.estop("Ctrl+C")
                    break
                if ch is None:
                    continue

            # 限速：避免长按连发
            if time.time() - last_cmd < 0.12 and ch in KEYMAP:
                continue
            last_cmd = time.time()

            if ch in KEYMAP:
                fid, sign = KEYMAP[ch]
                hand.jog(fid, sign * args.step)
            elif ch in (" ", "x", "X"):
                hand.estop("手动急停（按键）")
            elif ch in ("f", "F"):
                hand.force_release()
            elif ch == "0":
                hand.home()
            elif ch in ("z", "Z"):
                hand.zero_all()
            elif ch in ("R",):
                hand.home()
            elif ch in ("e", "E"):
                hand.enable()
            elif ch in ("d", "D"):
                hand.disable()
            elif ch in ("s", "S"):
                hand.status()
            elif ch in ("c", "C"):
                hand.clear_error()
            elif ch in ("h", "H", "?"):
                print(HELP.format(step="%g" % args.step))
            elif ch in ("q", "Q"):
                if args.no_home_on_exit:
                    print("\n[退出] --no-home-on-exit：只下使能，不回零 ...")
                    if hand.enabled:
                        hand.disable()
                else:
                    print("\n[退出] 先回零位再下使能 ...")
                    if hand.enabled:
                        hand.home()
                        hand.disable()
                break
            elif ch == "\x1b":
                if args.keep_hold:
                    print("\n[退出] ESC：--keep-hold，保持当前驱动状态不动")
                else:
                    print("\n[退出] ESC：发零力矩兜底后退出")
                break
            elif ch == "\x03":
                # Windows 下 msvcrt.getwch() 把 Ctrl+C 当普通字符返回，不会抛 KeyboardInterrupt
                hand.estop("Ctrl+C")
                break
            elif ch in ("\r", "\n"):
                continue
            else:
                print("    ? 未知按键 %r，按 h 看帮助" % ch)

        hand.status("退出前状态")
    except KeyboardInterrupt:
        # 点动过程中按 Ctrl+C：同样先急停
        try:
            hand.estop("Ctrl+C（运动中）")
            hand.status("急停后状态")
        except Exception:  # noqa: BLE001
            pass
    finally:
        if args.json:
            out = {"device_id": hand.dev, "firmware": hand.fw, "enabled": hand.enabled,
                   "target": hand.target, "snap": {str(f): hand.snap(f) for f in FINGERS}}
            os.makedirs(os.path.dirname(os.path.abspath(args.json)), exist_ok=True)
            with open(args.json, "w", encoding="utf-8") as f:
                json.dump(out, f, ensure_ascii=False, indent=2)
            print("    JSON ->", args.json)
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
