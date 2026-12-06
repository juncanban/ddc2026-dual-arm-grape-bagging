# DexHand021 S 三指灵巧手 · SDK 与环境配置说明

> 交接文档 · 最后更新 2026-12-06 · 基于说明书 V1.7 + 官方 SDK 实测（固件 27143，ZLG USBCANFD-100U-mini）
> 阅读对象：需要在本机接上这只手、跑通官方示例、并继续做二次开发的人。
> 文中命令默认在仓库根目录执行。

---

## 〇、先看这一段（30 秒版）

这只手是 **CANFD 设备**，不是串口设备。要在电脑上控制它，需要三样东西：

1. **一只手的本体**（12~27 V 供电，6 芯航空插头）
2. **一个 USB 转 CANFD 盒子**：我们用 **ZLG USBCANFD-100U-mini**（SDK 里叫 `AdapterType.ZLG_MINI`）
3. **官方 Python SDK** + **Python ≥ 3.10**

最短路径：

```bash
# 1) 拿代码（两个核心仓库）
git clone --depth 1 https://github.com/DexRobot/dexhand_sdk_python.git
git clone --depth 1 https://github.com/DexRobot/dexhand_sdk_cpp.git

# 2) 装 SDK（进 python 仓库根目录）
#    注意必须是 -e（可编辑安装），原因见 2.4
cd dexhand_sdk_python && python -m pip install -e .

# 3) 跑官方示例（手会上电、三指依次弯曲再张开）
python examples/DX021S_example.py
```

跑不通就往下看「六、踩坑清单」，那里是实测踩出来的 12 条，几乎覆盖所有"看起来坏了"的情况。

---

## 一、硬件

### 1.1 本体参数（说明书 2.2 / 3.2）

| 项目 | 参数 |
|---|---|
| 结构 | 三指，8 DOF（P1、P2 耦合弯曲，P2 主动；P3 旋转） |
| 运动范围 | 手指 P1/P2：**0°~75°**；P3 旋转：**0°~108°** |
| 工作电压 | DC **12 V ~ 27 V**（产品册另写 24 V，以实际批次供电设计为准） |
| 电流 | 静态 0.1 A，最大 2 A |
| 自重 | 0.6 kg |
| 负载 | 额定 2.5 kg / 最大 5 kg（常温、掌面朝下、三指合作抓握提起壶铃） |
| 通讯 | **CANFD** 或 RS485（Modbus RTU） |
| 传感器 | 角度 + 视觉标配；**触觉选配**（法向 20 N 量程、分辨力 0.1 N、采样 ≥50 Hz） |
| 寿命 | 20 万次（实验室工况） |

### 1.2 电气接口（说明书 3.3）

直径 **9 mm** 的 **6 芯航空插头**：

| 引脚 | 定义 |
|---|---|
| 1 | VCC |
| 2 | GND |
| 3 | **CANH** |
| 4 | **CANL** |
| 5 | 485-A |
| 6 | 485-B |

> 走 CAN 时只用 1/2/3/4 四根。线束颜色不可靠，**以尾套号码管为准**。

### 1.3 CANFD 通讯参数（说明书 4.1）

| 项目 | 值 |
|---|---|
| 仲裁域波特率 | **1 Mbps**，采样点 80% |
| 数据域波特率 | **5 Mbps**，采样点 75% |
| 终端电阻 | 总线两端 120 Ω（短线单设备一般靠盒子内部终端即可，链路偶发错误时优先查这里） |

### 1.4 USB-CANFD 盒子

| 盒子 | SDK 枚举 | 备注 |
|---|---|---|
| **ZLG USBCANFD-100U-mini** | `AdapterType.ZLG_MINI`（=42） | 我们实测用的就是这只，最省事 |
| ZLG USBCANFD-200U | `AdapterType.ZLG_200U` | Windows=41 / Linux=33，注意数值不同 |
| LYS 系迷你盒子 | `AdapterType.LYS_MINI`（=43） | 未验证 |

> ⚠️ **Windows 上要先装 ZLG 官方 USB-CANFD 驱动**。SDK 只自带 `zlgcan.dll` 与 `kerneldlls/`，不含 USB 设备驱动。
> ⚠️ 同一个盒子**不能被 ZLG 上位机 / CANTest 同时占用**，会打不开。测试前先关掉。

---

## 二、软件环境

### 2.1 版本要求

| 项目 | 要求 | 依据 |
|---|---|---|
| Python | **≥ 3.10**（硬性，低于此版本装不上） | `dexhand_sdk_python/setup.py` → `python_requires='>=3.10'` |
| 操作系统 | Windows 10/11 或 Ubuntu 20.04+/RDK 等 ARM Linux 均可 | SDK 同时提供 windows / linux(x86_64、aarch64) 动态库 |
| 官方上位机 GUI | **仅支持 Ubuntu 22.04，明确不支持 Windows** | 说明书 7.1 |

> 也就是说：**Windows 上只能写代码控制，没有官方图形上位机**。要在 Windows 上看波形/调参，用我们自研的状态读取脚本（见第四节）。

### 2.2 Windows

```powershell
# 1) Python 3.10+ ，然后装 SDK（会自动带上 cpp/sdk 里的 dexhand.dll / zlgcan.dll）
cd dexhand_sdk_python
python -m pip install -e .

# 2) 自检：能否加载动态库
python -c "import dexhand; print(dexhand.__file__)"
```

需要额外注意的：
- 装 **ZLG USB-CANFD 驱动**（随盒子或官网提供）
- 若报 `OSError: [WinError 126] 找不到指定的模块`，是 `dexhand.dll` 依赖的 `kerneldlls/` 不在搜索路径。我们脚本里用
  `os.add_dll_directory()` 显式加了这两级目录，可直接参照（见 `self_written/check_can_adapter.py` 开头）。

### 2.3 Linux / RDK X5

```bash
sudo apt install -y libusb-1.0-0 can-utils
cd dexhand_sdk_python && python3 -m pip install -e . --break-system-packages
```

- SDK 已内置 `libdexhand.so`、`libusbcanfd.so`、`libusb-1.0.so`、`libControlCAN.so`（x86_64 与 aarch64 两套）
- 普通用户访问 USB 设备需权限：临时用 `sudo`，长期加 udev 规则或把用户加入相应组
- 用 RS485 路线时才需要 `libserial.so`，CANFD 不需要

### 2.4 依赖关系说明

SDK 是 **纯 ctypes 包装**，**没有第三方 Python 依赖**（不需要 `python-can`）。
我们仓库里的 `requirements.txt` 里那条 `python-can` 是给 **PiPER 机械臂**用的，跟这只手无关，别混。

> ⚠️ **安装必须是 `pip install -e .`，不能 `pip install .`。**
> SDK 用相对路径从源码树里找动态库：
> ```python
> package_dir = Path(__file__).parent.absolute()
> cpplib_path = package_dir / '../cpp/sdk/lib/windows/dexhand.dll'   # 或 linux/x86_64/libdexhand.so
> ```
> 普通安装会把 `dexhand/` 复制进 site-packages，`../cpp/sdk` 就不存在了，import 时直接找不到库。
> 另外 `setup.py` 的 `package_data` 键写的是 `dexhand_sdk_python`，与实际包名 `dexhand` 对不上，也就是**不会**把 dll 打进 wheel。
>
> 还有一个更轻的做法（我们的自研脚本就是这么干的）：**不安装，直接把 SDK 目录塞进 `sys.path`**，再 `os.add_dll_directory()` 加 dll 目录。这样完全不污染环境。

> ⚠️ `AdapterType` **不在** `dexhand/__init__.py` 的 `__all__` 里，所以 `from dexhand import *` 拿不到它，要写
> `from dexhand.dexhand import AdapterType`。官方示例和我们的脚本都是这么导入的。

---

## 三、代码从哪来

官方入口：
- GitHub 组织：<https://github.com/DexRobot>
- 官网下载中心：<http://www.dex-robot.com>（URDF、SolidWorks、MuJoCo、带触觉/不带触觉的 3D 模型 .stp，都在这里，需选**三指**版本）

### 3.1 021S 必须的两个仓库

| 仓库 | 作用 | 关键入口 |
|---|---|---|
| **dexhand_sdk_python** | Python 控制接口（我们要用的） | `dexhand/dexhand.py`、`examples/DX021S_example.py` |
| **dexhand_sdk_cpp** | C++ SDK，同时是 Python 版底层 DLL 的来源 | `include/DexHand.h`、`examples/dexhand021s.cpp`、`lib/windows/`、`lib/linux/` |

### 3.2 按需取用（非必需）

| 仓库 | 用途 | 对 021S 的可用性 |
|---|---|---|
| `tridexhand_vision` | 手部摄像头视觉识别（YOLO，含 `best.pt`） | 可用，选配摄像头时再拉 |
| `pyzlg_dexhand` | ZLG USBCANFD-200U 的 Python 库 + ROS 接口 | Linux 向，仅 200U 盒子 |
| `dexrobot_urdf` | URDF 模型库 | ⚠️ 当前只有**五指 021**，三指 S 的 URDF 得从官网附件拿 |
| `dexrobot_kinematics` | 正/逆运动学（Pinocchio） | ⚠️ 关节命名按五指，三指需改配置 |
| `dexrobot_mujoco` | MuJoCo 场景与示例 | ⚠️ 同上，模型是五指 |
| `dexrobot_isaac` | Isaac Gym 强化学习环境 | 需 Isaac Gym Preview 4 |
| `gcm4dexrobot` | 通用 EtherCAT 主站 | ❌ 面向 021Pro，021S 不需要 |
| `ros_compat` | ROS1/ROS2 兼容层 | 按需 |

> **一句话：三指 S 的开源生态只到"控制 + 示例"这一层；仿真模型（URDF/URDF-S/STP）是五指 021 的，要用三指的得去官网下载中心取，或者自己按 8 DOF 改写。**

---

## 四、上手五步（含验证点）

### 步骤 1 · 硬件链路自检（不发帧，手完全不动）

```bash
python self_written/check_can_adapter.py
```

只看驱动层：能不能打开盒子、盒子在不在线。**通过标准**：打印 `RESULT: ONLINE`。

失败三种原因（脚本会直接告诉你）：驱动未装 / 被上位机占用 / USB 线或供电异常。

### 步骤 2 · CAN 端到端只读诊断

```bash
python self_written/check_dexhand021s_link.py
```

做的是：CAN 往返 → 状态采样 → 数据合理性校验。**只发只读查询帧**，不调用 `move_finger` / `reset_joints` / `clear_error`，**手不会动**，可以放心在夹着东西的状态下跑。

结果同时打印到终端并写入 `self_written/dexhand021s_can_report.json`。

我们这台的实测基准（2026-12-06，固件 `27143`）：设备 ID=1、往返 20/20 成功（均值 13.6 ms）、状态读取 288/288、数据校验 21/21。**对不上就说明链路有问题，别急着往下写业务代码。**

### 步骤 3 · 官方示例（第一次让手动起来）

```bash
cd vendor/dexrobot/dexhand_sdk_python
python examples/DX021S_example.py
```

预期：三指依次弯曲到 1000（满量程）再张开，循环 10 次。**手指动作时周围不要放东西，也不要用手去捏** —— 说明书明确这只手没有任何避障与力矩感知保护。

### 步骤 4 · 单指点动（安全的工作模式）

```bash
python self_written/control_fingers.py
```

键盘单键即生效，先按 `e` 上使能，再 `1/2/3` 点动，`空格` 急停，`q` 安全退出（先回初始姿态再下使能）。参数全表见下一节。

### 步骤 5 · 状态与触觉读取

```bash
python self_written/read_finger_servo_status.py --with-rotation --tactile --csv log/finger.csv
```

只读脚本，绝不发运动指令。有触觉选配时 `--tactile` 会带出法向/切向/接近觉。

---

## 五、API 速查

### 5.1 基本骨架

```python
from dexhand import DexHand021S
from dexhand.dexhand import AdapterType, ControlMode

hand = DexHand021S(adapter_type=AdapterType.ZLG_MINI, adapter_index=0)
hand.listen(enable=True)                      # 必须先开监听
dev = hand.get_device_id(channel=0)           # 一般为 1
hand.enable_realtime_response(dev, True)      # ★ 不开这个，所有 get_* 恒返回 0
hand.clear_error(dev)
hand.reset_joints(dev)                        # 官方初始姿态（手指 0~1°、旋转关节 20°）

hand.move_finger(dev, 0x01, 1000, 600, ControlMode.CASCADED_PID, 10)
#                 指 目标值 速度  模式                       执行延迟ms
```

### 5.2 参数

| 名称 | 取值 | 说明 |
|---|---|---|
| `finger_id` | `0x01`/`0x02`/`0x03` | 三根手指 |
| | `0x04` | 旋转关节（Motor 4），**没有位置传感器** |
| `target_motion_value` | 关节位置模式（0x44）：**角度 × 10**，手指 `[0, 750]` = 0~75° | 旋转关节手册写 `[0,1080]`（0~108°），SDK 注释写 1600，**按手册取 1080** |
| `control_mode` | `ZERO_TORQUE`=0x00 / `CASCADED_PID`=0x44 / `PROTECT_HALL_POSITION`=0x55 / `CASCADED_MIT`=0x66 | **点动只用 0x44**，0x55 会堵转（见踩坑 4） |
| `exec_delay` | 毫秒，默认 10 | 指令延迟执行 |

### 5.3 可调用接口全表

| 分类 | 方法 | 说明 |
|---|---|---|
| 连接 | `listen(enable)` | 开/关 SDK 监听 |
| | `get_device_id(channel)` / `set_device_id(id)` | 读/写设备 ID |
| | `get_firmware_version(dev)` | 固件版本（我们是 `27143`，即 `0x6A07`） |
| 上报 | `enable_realtime_response(dev, enable)` | **所有 `get_*` 的前提**，读的是上报缓存 |
| 动作 | `move_finger(dev, finger, target, velocity, mode, delay)` | 单指运动 |
| | `reset_joints(dev)` | 官方初始姿态 |
| 保护 | `set_safe_current` / `get_safe_current` | 单指最大输出电流（默认 250 mA，范围 200~500） |
| | `set_safe_pressure` | 触觉压力上限 |
| | `set_safe_temperature` / `get_safe_temperature` | 温度上限 |
| 状态 | `get_joint_degree` | 关节角度（°），来自角度传感器 / 100 |
| | `get_motor_current` | 电流 mA —— **实测不可靠，见踩坑 6** |
| | `get_motor_velocity` | 速度 °/s |
| | `get_motor_temperature` | 温度 ℃（标称 30~85） |
| | `get_error_code` | 故障位掩码：0x01 电流 / 0x02 电压 / 0x04 温度 / **0x08 堵转** / 0x10 舵机硬件 |
| | `clear_error(dev)` | 清错（堵转后要**等 3 s** 再发控制命令） |
| 触觉（选配） | `get_normal_pressure` | 指尖法向力，0 表示无触觉版 |
| | `get_normal_pressure_delta` / `get_tangent_pressure` / `get_tangent_pressure_delta` / `get_tangent_pressure_angle` / `get_approaching_value` | 切向力 / 方向 / 接近觉 |

---

## 六、踩坑清单（实测，按遇到概率排序）

这份名单每一条都是现场撞出来的，能省你一整天。

1. **`get_*` 全部返回 0，不是电机坏了。**
   这些接口读的是**实时上报缓存**，必须先 `enable_realtime_response(dev, True)`。不开就永远是 0，极易误判成"没电流/没角度"。

2. **上电后要等约 5 s** 设备才启动完成，提前发指令会失败（说明书 3.6）。

3. **零位 ≠ 各关节 0°。**
   官方 `reset_joints` 的实际结果是：手指 **0~1°**、**旋转关节 20°**。把旋转关节发 0° 会让手指转到贴近邻指的位置（P3 在手指根部），这也是"为什么两指几乎并拢"的原因。

4. **不要用 0x55 霍尔模式做点动。**
   实测 0x55 目标 1000 直接触发堵转（`error_code=0x08`），之后该手指拒绝一切指令，必须清错并等 3 s。**点动统一用 0x44（CASCADED_PID）**。

5. **"没碰到东西也堵转"的三个真实成因**：
   a. 堵转保护电流默认 **200 mA**，最大输出电流默认 **250 mA**，裕量只有 50 mA —— 腱绳+齿轮的摩擦就能顶到，且需持续 500 ms 才报。
   b. 手指 1 的机械零位在 **约 2°**，发 0° 会被顶死。所以每指角度下限取 `2,0,0,0` 这类值。
   c. 指令连发堆积。建议加最小指令间隔（我们用 80 ms），并且**只在有故障时才清错**，不要每条运动前都发清错。

6. **手指电流读数不可靠，不要用它做力闭环。**
   手指 2 在 0x44/0x55/0x66 三种模式下，**连运动过程都恒读 0**；只有手指 1（0x55）和旋转关节（0x44）出现过真实电流（峰值约 400 mA）。做夹持力闭环请用**指尖触觉**或外部力传感器。

7. **"保持力矩"要靠真实运动才进入。**
   把"目标 = 当前角度"发给驱动，它不出力（手指仍可徒手掰动）；**点动过一小角度后就掰不动了**。我们的"上使能"实现是每个关节做 ±1° 微动再回位。**是否保持请用手掰判断，别信电流读数。**

8. **旋转关节的"阻塞感"是齿轮机械自锁**，不是故障（高减速比不可反驱）。它静止时电流同样是 0。
   ⚠️ 已知未解：旋转关节在 `reset_joints` 到 20° 后出现过**彻底无响应**（0x44/0x55 双向都不动、无电流、无故障码、清错无效），**只能断电重启**。复现条件还没查清，接手后请留意。

9. **`0x66` 力矩模式的参数语义以手册为准。** 手册写"目标位置 = Hall 位置 ×10、力矩 [50,800]"；SDK 里 021S 的注释写"角度×10"是错的。实测 0x66 arg1=300 与 0x55 hall=300 结果一致（都到 28°），而 0x44 arg1=300 是 30°。

10. **Python SDK 的 Windows DLL 版本坑（会直接抛 `AttributeError`）**。
    `dexhand_sdk_python/cpp/sdk` 子模块锁在提交 `1153094`，其 `dexhand.dll` 比 Python 包装器旧，缺 3 个导出：
    `get_normal_pressure_delta_021s`、`get_tangent_pressure_delta_021s`、`get_tangent_pressure_angle_021s`。
    而同期的 `dexhand_sdk_cpp/lib/windows/dexhand.dll`（main 分支）25 个接口齐全。
    - 临时解法（我们现在的做法，见 `self_written/check_dexhand021s_link.py`）：导入后把 `dexhand.dexhand.LibDexHand` 指到新版 DLL。
    - 彻底解法：把新版 Windows DLL 覆盖进 `dexhand_sdk_python/cpp/sdk/lib/windows/`。

11. **状态回读有缓存滞后**：偶发"首次读数未变、0.6 s 后复查已到位"，写逻辑时加一次复查。

12. **Windows 上 `msvcrt.getwch()` 把 Ctrl+C 当普通字符 `\x03` 返回**，不抛 `KeyboardInterrupt`。要单独处理，否则急停会失效。

补充两条环境层的：
- 官方 GUI 上位机**只支持 Ubuntu 22.04**（说明书 7.1 明确"暂不支持 Windows"）。
- 我们仓库里的 RViz/仿真/机械臂依赖（`python-can`、`piper_sdk`、`piper_ros`）**与这只手无关**，别把两套依赖混在一起排错。

---

## 七、协议速查（CANFD，说明书第四章）

### 7.1 COBID 分配

| 功能 | TX | RX |
|---|---|---|
| FLASH 读写 / 全局设置 | `ID + 0x00` | `ID + 0x80` |
| 自动反馈（状态） | `ID + 0x00` | `ID + 0x280` |
| 自动反馈（触觉） | `ID + 0x00` | `ID + 0x380` |
| 运动控制 | `ID + 0x100` | `ID + 0x180` |
| 错误反馈 | — | `ID + 0x600` |

### 7.2 模式字节（手册值 → SDK 字节）

| 手册 | 含义 | SDK 值 |
|---|---|---|
| 0x00 | 零力矩 / 自由 | `ZERO_TORQUE` = 0x00 |
| 0x04 | 关节位置模式 | `CASCADED_PID` = **0x44** |
| 0x05 | 带限制霍尔位置模式 | `PROTECT_HALL_POSITION` = **0x55** |
| 0x06 | 力矩控制模式 | `CASCADED_MIT` = **0x66** |

> 规律：**SDK 的模式字节 = 手册模式值 | 0x40**。

---

## 八、这份代码放在哪 / 什么不入库

仓库结构（只列与本手相关的）：

```
dpg-hackson/
├── self_written/                     # ★ 自研脚本（入库）
│   ├── check_can_adapter.py          #   驱动层只读探测
│   ├── check_dexhand021s_link.py     #   CAN 端到端只读诊断
│   ├── control_fingers.py            #   键盘单指点动（含急停）
│   ├── read_finger_servo_status.py   #   关节/触觉状态读取
│   └── dexhand021s_can_report.json   #   最近一次实测报告
├── DexHand021S_CAN链路检测报告.html  # 可视化报告（入库）
├── DexHand021S_SDK_代码索引.md       # 官方仓库索引（入库）
├── hand/                             # 厂商手册与固件（不入库）
└── vendor/dexrobot/                  # 第三方 SDK 源码（不入库，约 1.1 GB）
```

**不入库的东西**（`.gitignore` 已配好，别去 `git add -f`）：

| 路径 | 原因 |
|---|---|
| `vendor/` | 第三方 SDK，约 1.1 GB，自行 clone |
| `hand/` | 厂商 PDF 手册、固件 `.bin` |
| `log/` `tmp/` | 运行日志与本地产物 |
| `__pycache__/` | 字节码 |
| `.workbuddy/` | 工作区会话/记忆数据 |

---

## 九、自研脚本参数速查

### `control_fingers.py`（点动控制）

按键：`1/2/3` 手指弯曲 +STEP，`4` 旋转 +STEP，`Shift+1/2/3/4`（`!/@/#/$`）反向；`0`/`R` 官方初始姿态；`z` 全部发 0°；`e` 上使能（±1° 微动进入保持）；`d` 下使能；`空格`/`x` 急停；`f` 强制释放；`s` 打印四关节状态；`c` 清错；`h` 帮助；`q` 回初始姿态→下使能→退出；`ESC` 零力矩兜底退出。

| 参数 | 默认 | 用途 |
|---|---|---|
| `--step` | 5.0 | 每次点动角度 |
| `--settle` | 1.2 | 单次点动到位等待上限（s） |
| `--cmd-gap` | 0.08 | 全局最小指令间隔（s） |
| `--min-deg` | `2,0,0,0` | 各关节软件下限，防顶死堵转 |
| `--max-current` | 无 | 调高最大输出电流（200~500）做对比 |
| `--keep-hold` | 关 | 退出时保留保持力 |
| `--no-auto-estop` | 关 | 关闭故障自动急停（不建议） |
| `--csv` / `--json` | 无 | 记录每条指令与最终状态 |

### `read_finger_servo_status.py`（只读）

| 参数 | 默认 | 用途 |
|---|---|---|
| `--rounds` | 10 | 采样轮数，`0` 为一直读 |
| `--interval` | 0.2 | 轮间隔（s） |
| `--with-rotation` | 关 | 一并读 0x04 旋转关节 |
| `--tactile` | 关 | 附带指尖触觉 |
| `--csv` / `--json` | 无 | 逐轮数据 / 汇总结果落盘 |

---

## 十、交接验收清单

接手的人按顺序打勾即可，全绿说明环境干净：

- [ ] `python -c "import dexhand"` 不报错，且 Python ≥ 3.10
- [ ] ZLG USB-CANFD 驱动已装，ZLG 上位机/CANTest **已关闭**
- [ ] `check_can_adapter.py` → `RESULT: ONLINE`
- [ ] `check_dexhand021s_link.py` → 往返全通、能读到设备 ID 与固件版本 `27143`
- [ ] `DX021S_example.py` → 三指能动
- [ ] `control_fingers.py` → 按 `e` 后手指掰不动（说明保持已进入），`空格` 能急停
- [ ] `read_finger_servo_status.py --tactile` → 角度读数正常；无触觉版触觉字段恒 0 属正常
- [ ] 断电重启后仍能复现以上全部（排除"偶发一次成功"）

---

## 附：安全红线（说明书 1.4 / 附录）

- 这只手**没有任何自动避障和力矩感知保护**，测试时保证手部区域空旷、在视距内操作。
- 上电等待 5 s；断电前建议先回到舒展状态。
- 出现异常立即断电，**不要**在堵转状态下反复发指令试图"顶过去"。
- 最大载重按 2.5 kg 额定使用；过载会直接表现为堵转故障。
