# DexHand021 S 三指灵巧手 — 官方 SDK / 代码索引

> 拉取日期：2026-12-06　来源：<https://github.com/DexRobot>　总大小约 1.2 GB（已在 `.gitignore` 中排除 `vendor/dexrobot/`，避免误提交）
> 产品依据：`DexHand021 S三指灵巧手产品介绍.pdf`（第 1、4 页明确写明开源 Python/C++ SDK、URDF、正逆运动学库、MuJoCo/ISAAC 强化学习示例）

## 一、代码放在哪里

全部位于：`C:/Users/17306/Desktop/OPC大赛/dpg-hackson/vendor/dexrobot/`（约 1.1 GB）

| 仓库 | 本地目录 | 与 021 S 的关系 | 关键入口 | 形式 |
|---|---|---|---|---|
| **dexhand_sdk_cpp** | `dexhand_sdk_cpp/` | **核心**。README 明确支持三指 DexHand-021S（`ProductType::DX021_S`），同时支持 CANFD 与 RS485 | `examples/dexhand021s.cpp`、`examples/CMakeLists.txt`、`include/DexHand.h`、`lib/windows/`、`lib/linux/` | git（浅克隆） |
| **dexhand_sdk_python** | `dexhand_sdk_python/` | **核心**。README 明确支持 021S；示例读取三指关节角度、指尖法向压力、电机电流 | `examples/DX021S_example.py`、`dexhand/dexhand.py`、`cpp/sdk/`（已初始化到固定提交 `1153094`） | git（浅克隆 + 子模块） |
| **dexhand_sdk_cpp_win** | `dexhand_sdk_cpp_win/` | Windows 版 C++ SDK 压缩包归档（仓库内仅 `libdexhand_sdk_cpp.zip`） | `libdexhand_sdk_cpp.zip` | git |
| **tridexhand_vision** | `tridexhand_vision/` | 三指手摄像头视觉识别 SDK（YOLO 系列，含 `best.pt` 权重） | `detect.py`、`config/config.yaml`、`subscription.py` | git |
| **gcm4dexrobot** | `gcm4dexrobot/` | 通用 EtherCAT 主站；README 示例面向 DexHand021Pro，**021S 通常不需要** | `CMakeLists.txt`、`docs/README-Windows.md` | git |
| **dexrobot_urdf** | `dexrobot_urdf/` | URDF 模型库；当前只有 `dexhand021_left/right.urdf`（**五指 021**，非三指 S），S 的 URDF 见产品手册附件 | `urdf/`、`meshes/`、`README_zh.md` | zip 解压（无 .git） |
| **dexrobot_kinematics** | `dexrobot_kinematics/` | 正/逆运动学库（Pinocchio）；同样按五指 021 的关节命名，三指需适配 | `dexrobot_kinematics/`、`examples/`、`README_zh.md` | git |
| **dexrobot_mujoco** | `dexrobot_mujoco/` | MuJoCo 场景、XML 模型与示例；当前模型为五指 021 | `examples/`、`config/`、`dexrobot_mujoco/` | zip 解压（无 .git） |
| **dexrobot_isaac** | `dexrobot_isaac/` | Isaac Gym 强化学习环境（需 NVIDIA Isaac Gym Preview 4）；模型资产子模块已检出 | `train.py`、`dexhand_env/`、`docs/GETTING_STARTED.md` | git + 子模块（已初始化） |
| **dexrobot_ecosystem** | `dexrobot_ecosystem/` | 元仓库/汇总说明，子模块指向上面各库（已单独拉取，不再重复初始化） | `README.md` | git |
| **pyzlg_dexhand** | `pyzlg_dexhand/` | ZLG USBCANFD-200U 的 Python 控制库 + ROS 接口；Linux 向，含数据记录与可视化 | `pyzlg_dexhand/`、`tools/hardware_test/`、`config/config.yaml` | git |
| **ros_compat** | `ros_compat/` | ROS1/ROS2 兼容层，供上面各库复用 | `ros_compat/`、`README.md` | git |

未拉取（与 021S 无直接关系）：`dexhandpro_ec_sdk_cpp/python`（Pro EC 版）、`dexcap-sdk-*`（外骨骼遥操作）、`dexrobot-hoi-capture`、`dexcanvas`、`mano_assets`、`linuxdeployqt`。

## 二、最快上手路径

### 1) C++ 官方示例（Windows 也在内）

```bash
cd vendor/dexrobot/dexhand_sdk_cpp/examples
cmake -S . -B build
cmake --build build --config Release
```

- 三指示例：`dexhand021s.cpp`；CMake 已自动链接 Windows 的 `dexhand.lib` / `zlgcan.lib` 或 Linux 的 `libdexhand.so` 等。
- 设备类型：CANFD 用 `ProductType::DX021`，RS485 用 `ProductType::DX021_S`（见 README 与示例）。
- RS485 为半双工、最高 115200bps：**不能**用状态回调，须主动调用 `HandStatus485()`；且必须先 `setHandId()` 写入正确设备 ID。

### 2) Python 控制示例

```bash
cd vendor/dexrobot/dexhand_sdk_python
python -m pip install -e .        # 需 Python >= 3.10
python examples/DX021S_example.py
```

示例关键调用（已可直接改成你的套袋动作序列）：

```python
hand = DexHand021S(adapter_type=AdapterType.ZLG_MINI, adapter_index=0)
hand.listen(enable=True)
device_id = hand.get_device_id(channel=0)
hand.enable_realtime_response(device_id, enable=True)
hand.move_finger(device_id, 0x01, 1000, 600, 0x55, 10)  # 手指/目标/速度/模式/保持帧
pressure = hand.get_normal_pressure(device_id, 0x01)     # 指尖法向力
```

- `AdapterType.ZLG_MINI` 对应产品手册选配件 **ZLG 100U-mini CAN 盒**；若用 200U 等型号需调整适配器类型。
- Python SDK 依赖 `cpp/sdk` 子模块（已拉取到 `1153094`），内含 Windows/Linux 动态库。
- **已知版本坑（实测 2026-12-06）**：`cpp/sdk` 锁定的 `1153094` 版 `dexhand.dll` 比 Python wrapper 旧，缺少 `get_normal_pressure_delta_021s`、`get_tangent_pressure_delta_021s`、`get_tangent_pressure_angle_021s` 三个导出，直接 `DexHand021S(...)` 会抛 `AttributeError`。同期 `dexhand_sdk_cpp/lib/windows/dexhand.dll`（main 分支）25 个接口齐全。临时解法见 `self_written/check_dexhand021s_link.py`（导入后把 `dexhand.dexhand.LibDexHand` 指向新版 DLL）；彻底解法是把新版 Windows DLL 覆盖到 `dexhand_sdk_python/cpp/sdk/lib/windows/`。

## 二·补、硬件链路只读诊断脚本

```bash
python self_written/check_can_adapter.py       # 驱动层：打开/在线/关闭 CAN 盒，不发帧
python self_written/check_dexhand021s_link.py  # 端到端：CAN 往返 + 状态采样 + 数据校验
```

结果输出到 `self_written/dexhand021s_can_report.json`。脚本**只发只读查询帧**，不调用 `move_finger` / `reset_joints` / `clear_error`，手不会动作。2026-12-06 实测：设备 ID=1、固件 27143、20/20 往返成功（均值 13.6 ms）、288/288 状态读取成功、21/21 校验通过。

### 3) 仿真与运动学（注意：官方开源模型目前是五指 021）

- URDF：`simulate urdf/dexhand021_left.urdf`（MuJoCo 自带查看器）。
- 运动学：`pip install -e .` 后参考 `dexrobot_kinematics/examples/`，依赖 NumPy + Pinocchio + PyYAML。
- MuJoCo / Isaac：按各仓库 README 安装；Isaac 需 Isaac Gym Preview 4。
- **三指 S 的 URDF/STP 在产品介绍 PDF 的附件链接中**（`DexHand021 S_URDF.zip`、带/不带触觉的三指指尖 `.stp`），不在上述开源仓库里。

## 三、拉取方式与完整性

- 大部分仓库：`git clone --depth 1`（保留 .git，可继续 `git pull`）。
- `dexrobot_urdf` / `dexrobot_mujoco`：GitHub 直连克隆中途断流（`invalid index-pack output`），改用 codeload ZIP 解压，**没有 .git 历史**；如需历史可自行重新克隆。
- `dexhand_sdk_python/cpp/sdk`（`1153094`）与 `dexrobot_isaac/assets/dexrobot_mujoco`（`d0f332e`）为子模块，已按固定提交检出；Isaac 子模块地址已改指向 GitHub，后续可直接 `git submodule update`。

## 四、与你套袋项目的衔接建议

1. 先用 Python SDK 的 `get_normal_pressure()` 读取三指指尖力，与 PX-6AX GEN3 的合力数据做**量纲/采样率对齐**（注意 PX-6AX 合力应取厂商 1×1 合力寄存器，勿用 taxel 求和）。
2. 纸袋/铁丝夹持实验可复用 `move_finger` + `get_joint_degree` 做位置-力闭环，记录成 CSV 与既有触觉工况对比。
3. 若先把套袋动作在仿真里跑通，需要按三指 S 的关节数改写 URDF/kinematics 配置（官方开源模型是五指），或直接从 PDF 附件取 S 版 URDF。
