"""DexHand021 S 三指灵巧手 CAN 链路端到端只读诊断。

原则：
  - 只做只读查询 + 打开/关闭状态上报，绝不调用 move_finger / reset_joints / clear_error。
  - 不修改设备 ID、不写任何参数，退出前恢复默认状态上报设置。
输出：JSON 结果写入 cli/hand/dexhand021s_can_report.json，同时打印到 stdout。
"""
import json
import math
import os
import sys
import time
from ctypes import c_bool

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))  # cli/hand -> 仓库根
SDK = os.path.join(ROOT, "sdk", "dexrobot", "dexhand_sdk_python")
WIN = os.path.join(SDK, "cpp", "sdk", "lib", "windows")
os.add_dll_directory(WIN)
os.add_dll_directory(os.path.join(WIN, "kerneldlls"))
sys.path.insert(0, SDK)
result = {}

import dexhand.dexhand as _dh  # noqa: E402
from dexhand import DexHand021S  # noqa: E402
from dexhand.dexhand import AdapterType  # noqa: E402

# 注意：Python SDK 锁定的 cpp/sdk 子模块(1153094) DLL 比 Python wrapper 旧，
# 缺少 3 个触觉增量接口，直接实例化会 AttributeError。
# 改用同期 C++ SDK main 分支的完整 DLL（接口签名一致），不改动供应商仓库。
from ctypes import CDLL  # noqa: E402
LATEST_DLL = os.path.join(ROOT, "sdk", "dexrobot", "dexhand_sdk_cpp",
                          "lib", "windows", "dexhand.dll")
if os.path.exists(LATEST_DLL):
    os.add_dll_directory(os.path.dirname(LATEST_DLL))
    os.add_dll_directory(os.path.join(os.path.dirname(LATEST_DLL), "kerneldlls"))
    _dh.LibDexHand = CDLL(LATEST_DLL)
    result["dll_used"] = os.path.relpath(LATEST_DLL, ROOT)
else:
    class _Stub:
        def __init__(self):
            self.argtypes = None
            self.restype = None
    for _n in ("get_normal_pressure_delta_021s",
               "get_tangent_pressure_angle_021s",
               "get_tangent_pressure_delta_021s"):
        if not hasattr(_dh.LibDexHand, _n):
            setattr(_dh.LibDexHand, _n, _Stub())
    result["dll_used"] = "cpp/sdk (旧 DLL, 3 个增量接口已打桩)"

FINGERS = (1, 2, 3)
ROUNDS = 12
INTERVAL = 0.12
REPORT_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                           "dexhand021s_can_report.json")

result.update({
    "adapter": "ZLG USBCANFD-100U-mini (device_type=42, channel=0)",
    "sdk": "dexhand_sdk_python / dexhand.dll",
    "read_only": True,
    "motion_commands_sent": 0,
})


def call(fn, *args):
    """调用只读 getter，异常转成明确标记。"""
    try:
        v = fn(*args)
        if isinstance(v, float) and (math.isnan(v) or math.isinf(v)):
            return None, "NaN/Inf"
        return v, None
    except Exception as exc:  # noqa: BLE001
        return None, "EXC:" + type(exc).__name__ + ":" + str(exc)


def main():
    print("[1] 创建 DexHand021S 实例（打开 CAN 盒 + 初始化通道）...", flush=True)
    hand = DexHand021S(adapter_type=AdapterType.ZLG_MINI, adapter_index=0)
    print("    instance =", hex(hand.instance or 0), flush=True)
    if not hand.instance:
        result["fatal"] = "create_021s 返回空实例：CAN 盒打开失败"
        return

    hand.listen(True)
    time.sleep(0.25)
    result["listen_started"] = True

    print("[2] get_device_id(channel=0) —— 一次完整的 CAN 查询/应答往返 ...", flush=True)
    dev, err = call(hand.get_device_id, 0)
    result["device_id_raw"] = dev
    result["device_id_err"] = err
    print("    device_id =", dev, "err =", err, flush=True)
    if err or not dev or dev == 0xFF or dev > 127:
        result["fatal"] = "未收到设备应答：灵巧手未上电 / CAN 线未接通 / 设备 ID 异常"
        return

    result["link_ok"] = True
    result["device_id"] = dev

    fw, fw_err = call(hand.get_firmware_version, dev)
    result["firmware_version"] = fw
    result["firmware_version_err"] = fw_err
    print("    firmware_version =", fw, flush=True)

    # get_device_id / get_firmware_version 是"主动查询"型接口：
    # 每次调用都会发一帧查询并等待灵巧手应答，可用来证明总线上持续有双向帧流动。
    print("[2b] 连续 20 次 CAN 查询/应答往返 ...", flush=True)
    rt = []
    for i in range(20):
        t0 = time.perf_counter()
        d, e1 = call(hand.get_device_id, 0)
        v, e2 = call(hand.get_firmware_version, d if d else dev)
        rt.append({"i": i,
                   "ms": round((time.perf_counter() - t0) * 1000, 2),
                   "id": d, "fw": v, "err": e1 or e2})
    ok = [x for x in rt if not x["err"] and x["id"] == dev and x["fw"] == fw]
    result["round_trips"] = rt
    result["round_trip_total"] = len(rt)
    result["round_trip_ok"] = len(ok)
    result["round_trip_success_rate"] = round(len(ok) / len(rt), 4)
    result["round_trip_avg_ms"] = round(sum(x["ms"] for x in rt) / len(rt), 2)
    print("    success = %d/%d, avg = %.2f ms" %
          (len(ok), len(rt), result["round_trip_avg_ms"]), flush=True)

    safe_cur, _ = call(hand.get_safe_current, dev, 1)
    safe_tmp, _ = call(hand.get_safe_temperature, dev, 1)
    result["safe_current_finger1"] = safe_cur
    result["safe_temperature_finger1"] = safe_tmp

    print("[3] enable_realtime_response(ON) —— 仅开启状态上报，不产生任何运动 ...", flush=True)
    try:
        hand.enable_realtime_response(dev, True)
        result["realtime_response_enabled"] = True
    except Exception as exc:  # noqa: BLE001
        result["realtime_response_err"] = str(exc)
    time.sleep(0.4)

    getters = {
        "error_code": hand.get_error_code,
        "motor_current": hand.get_motor_current,
        "motor_velocity": hand.get_motor_velocity,
        "motor_temperature": hand.get_motor_temperature,
        "joint_degree": hand.get_joint_degree,
        "normal_pressure": hand.get_normal_pressure,
        "tangent_pressure": hand.get_tangent_pressure,
        "approaching_value": hand.get_approaching_value,
    }

    samples = []
    errors = []
    print("[4] 连续采样 %d 轮 x %d 指 x %d 字段 ..." % (ROUNDS, len(FINGERS), len(getters)), flush=True)
    for r in range(ROUNDS):
        row = {"round": r, "t": round(time.time() - start, 3)}
        for fid in FINGERS:
            for name, fn in getters.items():
                key = "f%d_%s" % (fid, name)
                v, e = call(fn, dev, fid)
                row[key] = v
                if e:
                    errors.append((r, key, e))
        samples.append(row)
        time.sleep(INTERVAL)

    result["sample_rounds"] = ROUNDS
    result["total_getter_calls"] = ROUNDS * len(FINGERS) * len(getters)
    result["failed_getter_calls"] = len(errors)
    result["getter_errors"] = errors[:20]
    result["samples"] = samples

    # ---- 数据正确性校验 ----
    anomalies = []
    checks = []
    unique = {}
    for fid in FINGERS:
        for name in getters:
            key = "f%d_%s" % (fid, name)
            vals = [s[key] for s in samples if s[key] is not None]
            unique[key] = len(set(vals))
            if not vals:
                anomalies.append("%s: 全部采样无有效值" % key)

    def chk(cond, msg):
        checks.append({"pass": bool(cond), "desc": msg})
        if not cond:
            anomalies.append(msg)

    chk(result["failed_getter_calls"] == 0, "所有只读 getter 均成功返回")
    chk(result.get("round_trip_ok") == result.get("round_trip_total"),
        "20 次 CAN 查询/应答往返全部成功（总线持续双向通信）")
    chk(all(x["id"] == dev for x in rt), "每次往返设备 ID 一致 = %d" % dev)
    chk(all(x["fw"] == fw for x in rt), "每次往返固件版本一致 = %d" % fw)
    chk(isinstance(fw, int) and 0 < fw < 0xFFFF, "固件版本号有效 (0x%04X)" % (fw or 0))
    chk(1 <= dev <= 127, "设备 ID 在合法范围 1..127")

    for fid in FINGERS:
        codes = [s["f%d_error_code" % fid] for s in samples if s["f%d_error_code" % fid] is not None]
        tmp = [s["f%d_motor_temperature" % fid] for s in samples if s["f%d_motor_temperature" % fid] is not None]
        cur = [s["f%d_motor_current" % fid] for s in samples if s["f%d_motor_current" % fid] is not None]
        deg = [s["f%d_joint_degree" % fid] for s in samples if s["f%d_joint_degree" % fid] is not None]
        npr = [s["f%d_normal_pressure" % fid] for s in samples if s["f%d_normal_pressure" % fid] is not None]

        chk(bool(codes) and max(codes) == 0,
            "手指 %d 无故障码 (CRT/VTG/OVER_HEAT/MOT_BLOCK/MOT_ERROR)" % fid)
        chk(bool(tmp) and all(0 <= v <= 85 for v in tmp),
            "手指 %d 电机温度在 0..85C (实测 %s)" % (fid, sorted(set(tmp))[:6]))
        chk(bool(cur) and all(abs(v) <= 3000 for v in cur),
            "手指 %d 电流在合理范围 (实测 %s)" % (fid, sorted(set(cur))[:6]))
        chk(bool(deg) and all(-20 <= v <= 180 for v in deg),
            "手指 %d 关节角度在 -20..180 deg (实测 %s)" % (fid, sorted(set(deg))[:6]))
        chk(bool(npr) and all(v >= 0 for v in npr),
            "手指 %d 法向压力非负 (实测 %s)" % (fid, sorted(set(npr))[:6]))

    changing = {k: v for k, v in unique.items() if v > 1}
    result["unique_values"] = unique
    result["changing_fields"] = changing
    result["checks"] = checks
    result["anomalies"] = anomalies
    result["verdict"] = "PASS" if not anomalies else ("WARN" if result["link_ok"] else "FAIL")

    print("[5] 关闭实时上报，恢复默认状态 ...", flush=True)
    try:
        hand.enable_realtime_response(dev, False)
    except Exception:  # noqa: BLE001
        pass
    try:
        hand.listen(False)
    except Exception:  # noqa: BLE001
        pass


if __name__ == "__main__":
    start = time.time()
    try:
        main()
    except Exception as exc:  # noqa: BLE001
        result["fatal"] = "%s: %s" % (type(exc).__name__, exc)
    result["elapsed_s"] = round(time.time() - start, 2)
    with open(REPORT_PATH, "w", encoding="utf-8") as f:
        json.dump(result, f, ensure_ascii=False, indent=2)
    print("\n===== RESULT =====", flush=True)
    print(json.dumps({k: v for k, v in result.items() if k != "samples"},
                     ensure_ascii=False, indent=2), flush=True)
    print("report:", REPORT_PATH, flush=True)
    sys.stdout.flush()
    os._exit(0)
