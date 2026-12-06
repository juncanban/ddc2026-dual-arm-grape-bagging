# 机械臂 / Robot Arm

本目录收录 AgileX PiPER-X 机械臂与 DexHand021 S 灵巧手相关项目。

## 目录结构（2026-12-06 整理）

按「SDK / 文档 / 自研按功能」四类归置；`rdk_x5/` 作为板端部署包单独保留在根，保证生成器与部署脚本的路径锚点不变。

| 目录 | 类别 | 说明 |
| --- | --- | --- |
| `cli/` | 自研 · 命令行 | **唯一真源**。内部 `arm/`（机械臂脚本 + `workspace.json`）、`hand/`（灵巧手脚本 + `bagging_console/` 套袋控制台）、`switch_arm_mode.py`。从仓库根执行 `python cli/...` |
| `web/` | 自研 · Web | 双机械臂 Web 控制桥接（`server.py` + `index.html`）：HTTP API → `piper_sdk` → `can_arm1` / `can_arm2` |
| `rdk_x5/` | 自研 · 板端部署包 | 由 `migrate.py` 从 `cli/` 生成的 Linux 迁移版（arm 4 脚本 + `hand/` + `bagging_console/`），另含 `deploy.sh`、`99-piper-can.rules` / `99-dexrobot-libusb.rules`、`USB-CAN绑定说明.md`、`README.md`。**不要手改这里的文件**：改 `cli/` 后重跑生成器 |
| `sdk/` | 第三方 SDK | `piper_sdk/`、`piper_ros/`、`python-can-agx-cando/`、`agx_arm_sim/`、`dexrobot/`（灵巧手官方 SDK）、`wheels/`（离线 whl）、`dexhand_gui/`、`arm_robot_ua/`、`hand/`（厂商资料）、`_packages/`（原始压缩包）。大体积目录已 gitignore |
| `docs/` | 文档 | `PiPER-X产品手册.md` + `images/`（70 张配图，已本地化）、`dexhand/`（SDK 代码索引、CAN 链路检测报告、产品介绍 PDF）、`archive/`（一次性交接文档）、`机械臂对外通信协议2025010.xlsx` |
| `dexrobot` | 兼容入口 | 指向 `sdk/dexrobot` 的 Windows 目录联接（junction），供本地 `cli/hand/*.py` 以 `ROOT/dexrobot` 定位 SDK |

根目录另有 `README.en.md`、`requirements.txt`、`.gitignore`、`.gitattributes`；`log/`、`tmp/`、`__pycache__/`、`vendor/`（空）为运行产物或历史残留，均已忽略。

## 常用命令（从仓库根目录执行）

```bash
python rdk_x5/migrate.py --check    # 校验生成规则仍匹配（8 生成任务 + 2 静态文件）
python rdk_x5/migrate.py            # 从 cli/ 重新生成 rdk_x5/ 迁移版（改功能请先改 cli/）
python -m py_compile cli/*.py cli/arm/*.py cli/hand/*.py web/*.py rdk_x5/*.py
```

> 板端部署根为 `~/piper_test/`（本次实机 `root@10.10.2.14` 即 `/root/piper_test/`）；`rdk_x5/` 内嵌 `.venv`，**位置不可移动**。

## 产品手册

[`docs/PiPER-X产品手册.md`](docs/PiPER-X产品手册.md) 为 PiPER-X 产品手册全文（V1.1.0，2026-01-25 定稿），
共 8 章：重要安全信息 / 产品简介 / 电气接口与坐标系 / 负载曲线与安装 / CAN 连接准备 /
上位机 ArmRobotUA 使用 / 二次开发 / CAN 协议与尺寸图纸。

手册内全部配图已下载至 `docs/images/`，Markdown 中引用已改写为本地相对路径。

原文：<https://agilexsupport.yuque.com/staff-hso6mo/alxgtf/zf0ded864bbne2h1>

### 手册引用的外部资料（需登录语雀访问，未收录）

| 资料 | 链接 |
| --- | --- |
| 机械臂上位机 ArmRobotUA | <https://agilexsupport.yuque.com/staff-hso6mo/alxgtf/zqqdzeszald0i0dz> |
| CAN 对外通信协议手册 | <https://agilexsupport.yuque.com/staff-hso6mo/alxgtf/qii9wce225nvworv> |
| PIPER-X 3D STEP 模型 | <https://agilexsupport.yuque.com/staff-hso6mo/alxgtf/nv0dsc0nnfgy8272> |

### 安全提示（摘自手册第 1、7 章）

- 机械臂**不带任何自动避障及感应传感器**，操作时须保证周围区域空旷、在视距内操作
- 最大载重 **1.5 KG**，工作温度 **-20℃~50℃**，默认防护等级 **IP22**
- 使用前须阅读《PiPER-X 用户手册》；异常时立即急停并联系技术支持，勿擅自处理
- 急停后机械臂会失能直接掉落，注意避免损坏周边环境或人员

## sdk/piper_sdk

pip 包名 `piper_sdk`（当前 0.7.0a1），依赖 `python-can > 3.3.4`。
同时支持 **V2 / V3** 两代固件协议，V3 新增逆运动学、夹爪角度控制与双臂主从。

```bash
pip3 install python-can
pip3 install piper_sdk
```

接口文档：`sdk/piper_sdk/assets/INTERFACE_V2.MD`、`INTERFACE_V3.MD`；
V2→V3 协议变更说明见 `sdk/piper_sdk/assets/CHANGELOG-V3.MD`。

## sdk/piper_ros

目标环境 Ubuntu 22.04 + ROS 2 Humble，Python ≥ 3.10。

子包：`piper`（主节点）、`piper_msgs`（消息/服务）、`piper_description`（URDF/模型）、
`piper_moveit`（MoveIt 2）、`piper_sim`（Gazebo + MuJoCo）、`piper_humble`。

```bash
sudo apt install ros-$ROS_DISTRO-ros2-control ros-$ROS_DISTRO-ros2-controllers ros-$ROS_DISTRO-controller-manager
sudo apt install can-utils ethtool iproute2
```

> ⚠️ **URDF 版本与固件必须匹配**
>
> | 固件版本 | URDF |
> | --- | --- |
> | < S-V1.6-3 | `piper_description_old.urdf` |
> | ≥ S-V1.6-3 | `piper_description.urdf`（默认） |
>
> S-V1.6-3 起官方将 j2/j3 坐标系偏移 2°，用错 URDF 会导致正逆解偏差。
>
> ⚠️ CAN 模块仅支持机械臂自带型号，官方不保证兼容第三方 CAN 卡。
> 本项目双 USB-CAN 已按序列号固定为 `can_arm1` / `can_arm2`，**不要**跑官方 `can_activate.sh` / `can_config.sh`（会按端口改名成 `can_piper` 冲突）。

## 更新第三方 SDK

```powershell
git -C sdk/piper_sdk pull
git -C sdk/piper_ros pull
```

若直连 GitHub 不畅，可加本机代理：`-c http.proxy=http://127.0.0.1:7897`
