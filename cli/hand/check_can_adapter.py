"""ZLG USBCANFD-100U-mini 驱动层只读探测。

只打开/关闭设备并查询在线状态，不初始化 CAN 通道、不发送任何帧。
"""
import os
import sys
from ctypes import CDLL, c_uint32, c_void_p

SDK_WIN = os.path.join(
    os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))),
    "dexrobot", "dexhand_sdk_python", "cpp", "sdk", "lib", "windows",
)
os.add_dll_directory(SDK_WIN)
os.add_dll_directory(os.path.join(SDK_WIN, "kerneldlls"))

lib = CDLL(os.path.join(SDK_WIN, "zlgcan.dll"))

lib.ZCAN_OpenDevice.argtypes = [c_uint32, c_uint32, c_uint32]
lib.ZCAN_OpenDevice.restype = c_void_p
lib.ZCAN_IsDeviceOnLine.argtypes = [c_void_p]
lib.ZCAN_IsDeviceOnLine.restype = c_uint32
lib.ZCAN_CloseDevice.argtypes = [c_void_p]
lib.ZCAN_CloseDevice.restype = c_uint32

DEVICE_TYPE = 42  # ZCAN_USBCANFD_100U / USBCANFD-100U-mini
# ZCANStatus: ERROR=0, OK=1, ONLINE=2, OFFLINE=3, UNSUPPORTED=4
STATUS_ONLINE = 2

print("[1] ZCAN_OpenDevice(type=42, index=0) ...", flush=True)
handle = lib.ZCAN_OpenDevice(DEVICE_TYPE, 0, 0)
print("    handle =", handle, flush=True)
if not handle:
    print("    RESULT: FAIL - 设备无法打开（驱动未装 / 被上位机占用 / USB 线异常）", flush=True)
    sys.stdout.flush()
    os._exit(2)

try:
    online = lib.ZCAN_IsDeviceOnLine(handle)
    print("[2] ZCAN_IsDeviceOnLine =", online, flush=True)
    print("    RESULT:", "ONLINE" if online == STATUS_ONLINE else "OFFLINE / UNKNOWN", flush=True)
    result_code = 0 if online == STATUS_ONLINE else 3
finally:
    ret = lib.ZCAN_CloseDevice(handle)
    print("[3] ZCAN_CloseDevice =", ret, flush=True)

sys.stdout.flush()
os._exit(result_code)
