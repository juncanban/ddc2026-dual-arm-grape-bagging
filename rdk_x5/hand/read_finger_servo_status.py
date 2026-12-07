"""读取 DexHand021 S 三指灵巧手「舵机关节信息」（只读）。

读取内容（每根手指 / 每个舵机）：
  - 关节角度 joint_degree        °      （角度传感器，解算 = 原始值 / 100）
  - 电机电流 motor_current       mA     （Int16，说明书 6.3.3 标称范围 [0, 500]）
  - 电机速度 motor_velocity      °/s    （Int16，说明书标称范围 [0, 400]）
  - 电机温度 motor_temperature   ℃      （说明书标称范围 [30, 85]）
  - 故障码   error_code          位掩码 （0x01 电流 / 0x02 电压 / 0x04 温度 / 0x08 堵转 / 0x10 舵机硬件）
  - 可选触觉：法向力 / 切向力 / 切向力方向 / 接近觉（选配传感器，无则恒为 0）

手指 ID（说明书 4.6）：0x01 手指1、0x02 手指2、0x03 手指3、0x04 旋转关节（Motor 4）。
默认只读三根手指；加 --with-rotation 把旋转关节一起读出来。

实测要点（2026-12-06，固件 27143 / 0x6A07）：
  1. get_* 系列读的是「实时上报缓存」，不是主动查询。**必须先
     enable_realtime_response(dev, True)**，否则全部字段恒返回 0（电流/速度/角度都是 0），
     会被误判成「电机没电流」。本脚本已固定先开上报。
  2. 待机（未发运动指令）时电流、速度本来就接近 0；要看真实负载电流，
     需要在手指运动/夹持时采样。
  3. 关节角度来自角度传感器（原始值 = 度 × 100），SDK 返回 float 度。
     静止时若角度跳变而电流/速度仍为 0，脚本会给出「读数可疑」告警。

安全边界：
  - 只调用只读 getter + enable_realtime_response（仅开启状态自动上报，不产生运动）。
  - 绝不调用 move_finger / reset_joints / clear_error / set_*，手不会动作。
  - 退出前把状态上报恢复为默认（关闭），并关闭监听。

用法（仓库根目录执行）：
  python cli/hand/read_finger_servo_status.py                    # 三指，10 轮
  python cli/hand/read_finger_servo_status.py --rounds 0         # 一直读，Ctrl+C 退出
  python cli/hand/read_finger_servo_status.py --with-rotation    # 加上旋转关节
  python cli/hand/read_finger_servo_status.py --tactile          # 附带触觉读数
  python cli/hand/read_finger_servo_status.py --csv log/finger.csv
"""
import argparse
import csv
import json
import os
import platform
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))  # rdk_x5/hand -> ~/piper_test
SDK = os.path.join(ROOT, "sdk", "dexrobot", "dexhand_sdk_python")
sys.path.insert(0, SDK)

# --------------------------------------------------------------------------
# 动态库加载
#   Windows: python SDK 锁定的 cpp/sdk 子模块(1153094) 的 dexhand.dll 比 Python
#            wrapper 旧，缺 3 个触觉增量导出，直接实例化会 AttributeError。
#            优先改用 dexhand_sdk_cpp main 分支的完整 DLL（接口签名一致）。
#   Linux  : 用 cpp/sdk/lib/linux/{x86_64,aarch64}/libdexhand.so，并预加载其
#            依赖（libusbcanfd / libserial / libusb-1.0）到全局符号表。
# --------------------------------------------------------------------------
SYSTEM = platform.system()
LIB_INFO = {}


def _prepare_windows():
    win = os.path.join(SDK, "cpp", "sdk", "lib", "windows")
    os.add_dll_directory(win)
    if os.path.isdir(os.path.join(win, "kerneldlls")):
        os.add_dll_directory(os.path.join(win, "kerneldlls"))
    latest = os.path.join(ROOT, "sdk", "dexrobot", "dexhand_sdk_cpp",
                          "lib", "windows", "dexhand.dll")
    if os.path.exists(latest):
        os.add_dll_directory(os.path.dirname(latest))
        kd = os.path.join(os.path.dirname(latest), "kerneldlls")
        if os.path.isdir(kd):
            os.add_dll_directory(kd)
    return win, latest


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
    return libdir, os.path.join(libdir, "libdexhand.so")


import dexhand.dexhand as _dh  # noqa: E402
from dexhand import DexHand021S  # noqa: E402
from dexhand.dexhand import AdapterType  # noqa: E402

if SYSTEM == "Windows":
    _win, _latest = _prepare_windows()
    if os.path.exists(_latest):
        from ctypes import CDLL
        _dh.LibDexHand = CDLL(_latest)
        LIB_INFO["lib"] = os.path.relpath(_latest, ROOT)
    else:
        LIB_INFO["lib"] = "dexhand_sdk_python/cpp/sdk/lib/windows/dexhand.dll (旧版)"
else:
    _libdir, _so = _prepare_linux()
    # RDK X5 / aarch64：cpp/sdk 的库缺 3 个触觉增量导出，改用完整版
    _full = os.path.join(ROOT, "sdk", "dexrobot", "dexhand_sdk_cpp", "lib", "linux",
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
        LIB_INFO["lib"] = os.path.relpath(_so, ROOT)
        LIB_INFO["warning"] = "未找到完整版 libdexhand.so，触觉增量接口可能缺失" 

# --------------------------------------------------------------------------
# 字段定义：(SDK getter 名, 中文名, 单位, 标称范围)
# --------------------------------------------------------------------------
SERVO_FIELDS = [
    ("joint_degree", "关节角度", "°", (-10.0, 108.0)),
    ("motor_current", "电流", "mA", (0, 500)),
    ("motor_velocity", "速度", "°/s", (-400, 400)),  # 说明书写 [0,400]，但字段是 Int16，反向为负
    ("motor_temperature", "电机温度", "℃", (30, 85)),
    ("error_code", "故障码", "", (0, 0)),
]
TACTILE_FIELDS = [
    ("normal_pressure", "法向力", "N", (0.0, 20.0)),
    ("tangent_pressure", "切向力", "N", (0.0, 20.0)),
    ("tangent_pressure_angle", "切向力方向", "°", (0, 359)),
    ("approaching_value", "接近觉", "", (0, 2 ** 31 - 1)),
]
ERROR_BITS = [
    (0x01, "电流异常"),
    (0x02, "电压异常"),
    (0x04, "温度异常"),
    (0x08, "堵转/过载"),
    (0x10, "舵机硬件错误"),
]
FINGER_NAME = {1: "手指1", 2: "手指2", 3: "手指3", 4: "旋转关节"}


def decode_error(code):
    if code is None:
        return "-"
    if code == 0:
        return "OK"
    return "|".join(name for bit, name in ERROR_BITS if code & bit) or ("0x%02X" % code)


def read_one(hand, dev, fid, fields):
    """读一根手指/一个舵机的全部字段；异常转成 None + 记录。"""
    row, errs = {}, []
    for key, _cn, _unit, _rng in fields:
        fn = getattr(hand, "get_" + key, None)
        if fn is None:
            row[key] = None
            errs.append("%s: SDK 无此接口" % key)
            continue
        try:
            row[key] = fn(dev, fid)
        except Exception as exc:  # noqa: BLE001
            row[key] = None
            errs.append("%s: %s: %s" % (key, type(exc).__name__, exc))
    return row, errs


def fmt(v, unit):
    if v is None:
        return "  --"
    if isinstance(v, float):
        return "%.2f%s" % (v, unit)
    return "%d%s" % (v, unit)


def main():
    ap = argparse.ArgumentParser(description="读取 DexHand021 S 三指舵机关节信息（只读）")
    ap.add_argument("--rounds", type=int, default=10, help="采样轮数，0 = 一直读（默认 10）")
    ap.add_argument("--interval", type=float, default=0.2, help="轮间隔秒（默认 0.2）")
    ap.add_argument("--with-rotation", action="store_true", help="同时读取 0x04 旋转关节")
    ap.add_argument("--tactile", action="store_true", help="附带读取指尖触觉（选配件）")
    ap.add_argument("--adapter", choices=["mini", "200u", "lys"], default="mini",
                    help="CANFD 盒型号：mini=ZLG 100U-mini（默认），200u=ZLG 200U，lys=LYS mini")
    ap.add_argument("--csv", default=None, help="把逐轮数据追加写入该 CSV 文件")
    ap.add_argument("--json", default=None, help="把汇总结果写入该 JSON 文件")
    ap.add_argument("--device-id", type=int, default=None, help="已知设备 ID 时跳过自动查询")
    args = ap.parse_args()

    atype = {"mini": AdapterType.ZLG_MINI,
             "200u": AdapterType.ZLG_200U,
             "lys": AdapterType.LYS_MINI}[args.adapter]

    fingers = [1, 2, 3] + ([4] if args.with_rotation else [])
    fields = SERVO_FIELDS + (TACTILE_FIELDS if args.tactile else [])

    print("[0] 动态库:", LIB_INFO.get("lib"), flush=True)
    print("[1] 打开 CANFD 盒 (adapter=%s, index=0) ..." % args.adapter, flush=True)
    hand = DexHand021S(adapter_type=atype, adapter_index=0)
    if not hand.instance:
        print("    ✗ create_021s 返回空实例：CAN 盒打开失败（驱动/占用/权限）")
        return 2

    hand.listen(True)
    time.sleep(0.25)

    dev = args.device_id if args.device_id is not None else hand.get_device_id(channel=0)
    if not dev or dev == 0xFF or dev > 127:
        print("    ✗ 未收到应答 (device_id=%r)：灵巧手未上电 / CAN 线未接 / ID 异常" % (dev,))
        return 3
    fw = hand.get_firmware_version(dev)
    print("    ✓ device_id = %d, firmware = %d (0x%04X)" % (dev, fw, fw), flush=True)

    # 仅开启状态自动上报（全局设置 0x23），不产生任何运动
    # 必须开启：get_* 读的是上报缓存，不开则全部字段恒为 0（实测）
    hand.enable_realtime_response(dev, True)
    time.sleep(0.3)

    # 保护阈值（只读）：用于判断电流是否顶到限流
    limits = {}
    for fid in fingers:
        try:
            limits[fid] = (hand.get_safe_current(dev, fid),
                           hand.get_safe_temperature(dev, fid))
        except Exception:  # noqa: BLE001
            limits[fid] = (None, None)
    print("[2] 限流/保护温度:", ", ".join(
        "%s %s mA / %s ℃" % (FINGER_NAME[f], limits[f][0], limits[f][1]) for f in fingers),
        flush=True)

    csv_file = None
    writer = None
    if args.csv:
        os.makedirs(os.path.dirname(os.path.abspath(args.csv)), exist_ok=True)
        new = not os.path.exists(args.csv)
        csv_file = open(args.csv, "a", newline="", encoding="utf-8")
        head = ["t_unix", "round"]
        for fid in fingers:
            head += ["f%d_%s" % (fid, k) for k, _c, _u, _r in fields]
        writer = csv.writer(csv_file)
        if new:
            writer.writerow(head)

    # 表头
    print("\n[3] 逐轮采样（只读，不发任何运动指令）")
    print("    " + " | ".join(
        "%-6s %s" % (FINGER_NAME[f], " ".join("%-9s" % cn for _k, cn, _u, _r in fields))
        for f in fingers))
    print("    " + "-" * (18 * len(fingers) * len(fields)))

    all_rows, errors, t0 = [], [], time.time()
    rnd = 0
    try:
        while args.rounds == 0 or rnd < args.rounds:
            line = []
            row = {"t_unix": round(time.time(), 3), "round": rnd}
            for fid in fingers:
                vals, errs = read_one(hand, dev, fid, fields)
                for k, v in vals.items():
                    row["f%d_%s" % (fid, k)] = v
                for e in errs:
                    errors.append("r%d f%d %s" % (rnd, fid, e))
                for k, _cn, unit, _rng in fields:
                    line.append("%-9s" % fmt(vals.get(k), unit))
                ec = vals.get("error_code")
                if ec:
                    errors.append("r%d f%d 故障: %s" % (rnd, fid, decode_error(ec)))
            print("    " + " | ".join(
                "%-6s %s" % (FINGER_NAME[f], " ".join(line[i * len(fields):(i + 1) * len(fields)]))
                for i, f in enumerate(fingers)), flush=True)
            all_rows.append(row)
            if writer:
                writer.writerow([row.get(h) for h in head])
            rnd += 1
            if args.rounds == 0 or rnd < args.rounds:
                time.sleep(args.interval)
    except KeyboardInterrupt:
        print("\n    (Ctrl+C，停止采样)")

    # ---- 汇总 ----
    print("\n[4] 汇总（%d 轮）" % len(all_rows))
    summary = {}
    for fid in fingers:
        for k, cn, unit, (lo, hi) in fields:
            vs = [r.get("f%d_%s" % (fid, k)) for r in all_rows]
            vs = [v for v in vs if v is not None]
            if not vs:
                summary["f%d_%s" % (fid, k)] = None
                continue
            stat = {"min": min(vs), "max": max(vs), "mean": round(sum(vs) / len(vs), 3)}
            summary["f%d_%s" % (fid, k)] = stat
            if k == "error_code":
                continue
            if stat["min"] < lo or stat["max"] > hi:
                errors.append("f%d %s 超出标称范围 %s~%s%s (实测 %s~%s)" %
                              (fid, cn, lo, hi, unit, stat["min"], stat["max"]))
        lim = limits.get(fid, (None, None))
        cur = summary.get("f%d_motor_current" % fid)
        if lim[0] and cur and cur["max"] >= lim[0]:
            errors.append("f%d 电流达到限流阈值 %s mA（疑似堵转/过载）" % (fid, lim[0]))

        # 读数可疑检测：角度在相邻两轮间跳变，但电流与速度都为 0
        for a, b in zip(all_rows, all_rows[1:]):
            da = a.get("f%d_joint_degree" % fid)
            db = b.get("f%d_joint_degree" % fid)
            if da is None or db is None or abs(db - da) < 2.0:
                continue
            still = all((r.get("f%d_motor_current" % fid) or 0) == 0 and
                        (r.get("f%d_motor_velocity" % fid) or 0) == 0
                        for r in (a, b))
            if still:
                errors.append(
                    "f%d 角度 %.1f° -> %.1f° 跳变，但电流/速度均为 0：读数可疑"
                    "（角度传感器或上报缓存问题，建议手动掰动手指复核）" % (fid, da, db))
                break

    for fid in fingers:
        s = summary.get("f%d_joint_degree" % fid)
        c = summary.get("f%d_motor_current" % fid)
        t = summary.get("f%d_motor_temperature" % fid)
        if s and c and t:
            print("    %-6s 角度 %.2f~%.2f°  电流 %s~%s mA  温度 %s~%s ℃" %
                  (FINGER_NAME[fid], s["min"], s["max"], c["min"], c["max"], t["min"], t["max"]))

    print("    异常/告警:", "无" if not errors else "")
    for e in errors[:30]:
        print("      -", e)

    if args.json:
        os.makedirs(os.path.dirname(os.path.abspath(args.json)), exist_ok=True)
        with open(args.json, "w", encoding="utf-8") as f:
            json.dump({"device_id": dev, "firmware": fw, "lib": LIB_INFO.get("lib"),
                       "fingers": fingers, "fields": [k for k, _c, _u, _r in fields],
                       "limits": {str(k): v for k, v in limits.items()},
                       "summary": summary, "warnings": errors, "samples": all_rows},
                      f, ensure_ascii=False, indent=2)
        print("    JSON ->", args.json)
    if csv_file:
        csv_file.close()
        print("    CSV  ->", args.csv)

    # ---- 恢复默认：关闭状态上报 + 关闭监听 ----
    try:
        hand.enable_realtime_response(dev, False)
    except Exception:  # noqa: BLE001
        pass
    try:
        hand.listen(False)
    except Exception:  # noqa: BLE001
        pass
    print("[5] 已关闭状态上报与监听，设备恢复默认。耗时 %.2fs" % (time.time() - t0))
    return 0


if __name__ == "__main__":
    try:
        code = main()
    except Exception as exc:  # noqa: BLE001
        print("FATAL %s: %s" % (type(exc).__name__, exc))
        code = 1
    sys.stdout.flush()
    os._exit(code)
