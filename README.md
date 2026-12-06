# 机械臂 / Robot Arm

本目录收录 AgileX PiPER-X 机械臂相关资料。

## 目录

| 目录 | 说明 |
| --- | --- |
| `self_written/` | **自研程序**：机械臂通信/使能/回零/单轴点动测试与状态读取脚本（4 个 `.py`，从仓库根目录执行 `python self_written/xxx.py`） |
| `rdk_x5/` | **RDK X5 迁移版**：4 个 Linux 版程序 + `migrate.py`（生成）+ `deploy.sh`（板端一键部署）+ `README.md`（迁移原理与详细步骤） |
| `rdk_x5/USB-CAN绑定说明.md` | **双 USB-CAN 端口与接口绑定说明**：USB 端口 / 序列号 ↔ 机械臂 ↔ `can_arm1`·`can_arm2` 映射、udev 规则全文、验证与每次动手前的预检命令 |
| `docs/` | **产品手册**（`PiPER-X产品手册.md`）及 70 张配图，已完全本地化，可离线阅读 |
| `piper_sdk/` | PiPER 机械臂 Python SDK（GitHub `agilexrobotics/piper_sdk`，分支 `master`） |
| `piper_ros/` | PiPER ROS 2 Humble 接口（GitHub `agilexrobotics/piper_ros`，分支 `humble`） |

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

## piper_sdk

pip 包名 `piper_sdk`（当前 0.7.0a1），依赖 `python-can > 3.3.4`。

同时支持 **V2 / V3** 两代固件协议，V3 新增逆运动学、夹爪角度控制与双臂主从。

```bash
pip3 install python-can
pip3 install piper_sdk
```

接口文档：`piper_sdk/assets/INTERFACE_V2.MD`、`INTERFACE_V3.MD`；
V2→V3 协议变更说明见 `assets/CHANGELOG-V3.MD`。

## piper_ros

目标环境 Ubuntu 22.04 + ROS 2 Humble，Python ≥ 3.10。

子包：`piper`（主节点）、`piper_msgs`（消息/服务）、`piper_description`（URDF/模型）、
`piper_moveit`（MoveIt 2）、`piper_sim`（Gazebo + MuJoCo）、`piper_humble`。

```bash
sudo apt install ros-$ROS_DISTRO-ros2-control ros-$ROS_DISTRO-ros2-controllers ros-$ROS_DISTRO-controller-manager
sudo apt install can-utils ethtool iproute2
```

CAN 激活：

```bash
bash find_all_can_port.sh            # 扫描 USB 转 CAN 口
bash can_activate.sh can0 1000000   # 1Mbps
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

## 更新

```powershell
git -C piper_sdk pull
git -C piper_ros pull
```

若直连 GitHub 不畅，可加本机代理：`-c http.proxy=http://127.0.0.1:7897`
