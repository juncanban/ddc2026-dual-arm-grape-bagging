# RDK X5 USB 端口与接口绑定说明

> 适用：两台 AgileX PiPER-X 机械臂各接一路 candleLight USB-CAN，另接一台 DexHand021 S 三指灵巧手（ZLG USBCANFD-100U-mini）与一颗掌心 UVC 相机，运行于 RDK X5（RDK OS 3.5.0 / 内核 6.1.83）。
> 结论先行：**接口名 `can0/can1/can2`、`can_piper` 一律弃用，机械臂统一使用按序列号绑定的 `can_arm1` / `can_arm2`；灵巧手与相机不走 SocketCAN，见第 6.1 节。**
> 记录时间：2026-12-06；本次按 `jim-hand` 分支迁移版补充灵巧手链路。

---

## 1. USB 硬件拓扑

RDK X5 的 USB2.0 总线（`usb1`，xHCI）下挂一颗板载 **Genesys Logic USB2.1 Hub**（`1-1`，VID:PID `05e3:0610`），机械臂与外设都接在它的下游口上。`usb2` 是 USB3.0 总线（Genesys `05e3:0626` Hub），本次未使用。

| USB 端口 | VID:PID | 序列号 | 厂商 / 产品 | 用途 |
| --- | --- | --- | --- | --- |
| `1-1` | 05e3:0610 | — | GenesysLogic / USB2.1 Hub | 板载 USB Hub（4 个下游口） |
| `1-1.1` | 3068:0009 | 93FB134820D60BD41290 | ZLG / USBCANFD-100U-mini | 灵巧手 CAN 盒（非机械臂） |
| `1-1.2` | 1e45:8022 | 200901010001 | Generic / USB camera | USB 摄像头（**不是 CAN 设备**） |
| **`1-1.3`** | **1d50:606f** | **`004B00424548570120353731`** | bytewerk / candleLight USB to CAN adapter | **第一臂** |
| **`1-1.4`** | **1d50:606f** | **`004B003F4548570120353731`** | bytewerk / candleLight USB to CAN adapter | **第二臂** |

两个机械臂适配器是同型号（candleLight / `gs_usb` 原生 SocketCAN），**不是 USB 转串口**，因此系统里不会出现 `/dev/ttyUSB*`、`/dev/ttyACM*`；它们表现为网络接口 `canX`。`can0` 是板载 SPI 的 TCAN4X5X（`m_can` / `tcan4x5x`），与机械臂无关。

**另外两条 USB 链路与机械臂完全不同，迁移时最容易搞混：**

| 设备 | USB 口 | 在 Linux 上的形态 | 访问方式 |
| --- | --- | --- | --- |
| 灵巧手 ZLG USBCANFD-100U-mini | `1-1.1` | USB 设备（`3068:0009`），**无 `canX` 接口**、无 `/dev/ttyUSB*` | 厂商 `libdexhand.so` 通过 **libusb** 直连私有协议，Python SDK 的 `DexHand021S(AdapterType.ZLG_MINI)` 打开；需要 udev 给权限 |
| 掌心 UVC 相机 | `1-1.2` | `/dev/video*` | OpenCV V4L2（`--cam-backend any`），**不能用 Windows 的 `dshow`/`msmf` 后端** |

> 也就是说：X5 上同时存在 **三条互相独立的总线**——两路 SocketCAN（机械臂）、一路厂商私有 USB-CANFD（灵巧手）、一路 UVC（相机）。灵巧手**不占** `can_arm1/can_arm2`，反过来机械臂脚本也绝不能去开 ZLG 盒子。
> 注意：`SN=200901010001` 属于摄像头，不要误当成某个 CAN 适配器；只查单个端口的序列号、不打印 VID:PID 与产品名，很容易误判。

---

## 2. 核心绑定关系（USB 口 ↔ 臂 ↔ CAN 接口）

| 机械臂 | USB-CAN 序列号 | 当前 USB 口 | 固定 CAN 接口名 | 说明 |
| --- | --- | --- | --- | --- |
| **第一臂** | `004B00424548570120353731` | `1-1.3` | **`can_arm1`** | 最早那台，曾被官方脚本改名为 `can_piper` |
| **第二臂** | `004B003F4548570120353731` | `1-1.4` | **`can_arm2`** | 后接的那台 |

绑定按 **USB 序列号** 生效，与插在哪个 USB 口、内核枚举顺序、板子是否重启都无关。

---

## 3. 为什么必须绑定

内核按设备枚举顺序依次分配 `can1`、`can2`，同一个适配器在不同时刻会拿到不同名字，甚至两臂互换。本项目实测到的变化：

| 时间 | 事件 | 当时的映射 |
| --- | --- | --- |
| 11:20 | 首次接入两路 | `can_piper`(1-1.4, SN 004B0042) = 第一臂；`can1`(1-1.2, SN 004B003F) = 第二臂 |
| 11:50 | 板子重启 | `can_piper` 名字消失，第一臂变 `can2`、第二臂变 `can1` |
| 12:12 | 现场 USB 重插（未重启），并新增摄像头与 ZLG 盒 | `can1`(1-1.3, SN 004B0042) = 第一臂；`can2`(1-1.4, SN 004B003F) = 第二臂，**与 11:50 正好互换** |
| 12:20 | 写入 udev 规则并生效 | 固定为 `can_arm1` / `can_arm2` |

风险很直接：若沿用上一轮的 `--channel can1` 当第二臂去驱动，实际会动到第一臂。因此**每次动手前仍应重新核对映射**，不要凭记忆写接口名。

---

## 4. udev 规则

板端文件：`/etc/udev/rules.d/99-piper-can.rules`（权限 644，root 属主）

```udev
# PiPER 双 USB-CAN (candleLight / gs_usb) —— 按 USB 序列号固定命名，避免 can1/can2 漂移或互换
# 第一臂（原 can_piper 那台）: VID:PID 1d50:606f
SUBSYSTEM=="net", ACTION=="add", ATTRS{idVendor}=="1d50", ATTRS{idProduct}=="606f", ATTRS{serial}=="004B00424548570120353731", NAME="can_arm1"
# 第二臂（新接那台）: VID:PID 1d50:606f
SUBSYSTEM=="net", ACTION=="add", ATTRS{idVendor}=="1d50", ATTRS{idProduct}=="606f", ATTRS{serial}=="004B003F4548570120353731", NAME="can_arm2"
```

### 为什么用 `ATTRS{serial}` 而不是 `KERNELS`

`udevadm info -a /sys/class/net/can1` 显示，网络接口的父设备链中包含 USB device 层，其属性可直接读取：

```
ATTRS{idVendor}=="1d50"
ATTRS{idProduct}=="606f"
ATTRS{serial}=="004B00424548570120353731"
ATTRS{manufacturer}=="bytewerk"
ATTRS{product}=="candleLight USB to CAN adapter"
```

`KERNELS=="1-1.3:1.0"` 这类写法绑定的是 **USB 端口路径**，而端口路径会随插拔变化（本项目已从 1-1.2 → 1-1.4 → 1-1.3 变过多次），不可用。序列号才稳定。

### 部署与生效

```bash
# 1) 写规则（内容同上）
vi /etc/udev/rules.d/99-piper-can.rules
chmod 644 /etc/udev/rules.d/99-piper-can.rules

# 2) 重载规则
udevadm control --reload-rules

# 3) 生效方式二选一
#    a. 重新插拔两个 USB-CAN（或重启板子）—— 最可靠，新枚举时接口初始为 DOWN，可直接改名
#    b. 本次立即生效（确认无程序占用 CAN 后）：
#       ip link set can1 down; ip link set can1 name can_arm1
#       ip link set can1 type can bitrate 1000000 sample-point 0.750 restart-ms 100
#       ip link set can1 txqueuelen 1000; ip link set can1 up
#       （can2 -> can_arm2 同理）
```

> udev 无法重命名一个已 `UP` 的接口（`Network interface is already up, cannot rename`），所以重新插拔/重启是让规则生效的标准方式。规则本身是持久化的，重刷系统后重新放置该文件并 reload 即可。

---

## 5. 验证与每次动手前的预检

```bash
# 遍历所有 Hub 下游口，打印 VID:PID + 序列号 + 产品名
for d in /sys/bus/usb/devices/*; do
  b=$(basename "$d"); case "$b" in 1-1|1-1.*) ;; *) continue;; esac
  [ -f "$d/idVendor" ] || continue
  printf '%-8s %s:%s  SN=%-26s %s / %s\n' "$b" \
    "$(cat $d/idVendor)" "$(cat $d/idProduct)" "$(cat $d/serial 2>/dev/null)" \
    "$(cat $d/manufacturer 2>/dev/null)" "$(cat $d/product 2>/dev/null)"
done

# 确认接口挂在哪个 USB 设备上
for i in can_arm1 can_arm2 can0; do
  printf '%-10s -> %s\n' "$i" "$(readlink -f /sys/class/net/$i/device 2>/dev/null)"
done

# 规则是否命中（模拟，不改实际接口）
udevadm test --action=add /sys/class/net/can_arm1 2>&1 | grep -i "NAME 'can_arm"

# 接口状态与反馈帧
ip -br link show type can
ip -d link show can_arm1 | grep -E "can state|bitrate|parentbus"
timeout 2 candump -n 5 can_arm1
```

2026-12-06 12:20 验证快照：`can_arm1` / `can_arm2` 均 `UP`、`ERROR-ACTIVE`、1 Mbps、sample-point 0.750、restart-ms 100，两路均收到 `0x2A1~0x2A8` 等周期反馈帧。

---

## 6. 后续使用约定

- 所有板端脚本显式写通道，**不再使用默认 `can0`**（那是板载 SPI CAN）：
  ```bash
  cd ~/piper_test && export PYTHONPATH=~/piper_test/sdk/piper_sdk
  ./rdk_x5/.venv/bin/python rdk_x5/read_joint_status.py   --channel can_arm1   # 第一臂（只读）
  ./rdk_x5/.venv/bin/python rdk_x5/read_joint_status.py   --channel can_arm2   # 第二臂（只读）
  ./rdk_x5/.venv/bin/python rdk_x5/test_enable_toggle.py --channel can_arm1 --log-file ~/piper_test/mon_arm1.log
  ```
- **不要**再运行官方 `can_activate.sh` / `can_config.sh` / `deploy.sh can usb`：它们按 USB 端口把单路接口改名成 `can_piper`，与本绑定冲突；两路同时存在时还会报「CAN 模块数量≠1」。
- 板子重启后接口会回到 `DOWN`，需重新激活（一次配一条）：
  ```bash
  ip link set can_arm1 down
  ip link set can_arm1 type can bitrate 1000000 sample-point 0.750 restart-ms 100
  ip link set can_arm1 txqueuelen 1000
  ip link set can_arm1 up
  ```
  名字不会变——这正是绑定的意义。
- **两臂必须分开测试**：一次只启动一个脚本实例、只驱动一条臂的指定轴，另一臂不得动；动作/使能代码由操作者本人在命令行执行。
- 上使能后 6 个关节带电保持当前位置，动作前确认周围空旷、支架稳固、24V 供电、已退出松灵上位机、机械臂处于 CAN/从臂模式。

### 6.1 灵巧手 / 相机的额外约定（`jim-hand` 分支新增）

- **ZLG 盒子权限**：厂商库通过 libusb 直连，普通用户会打不开设备。把仓库副本 `rdk_x5/99-dexrobot-libusb.rules` 放到板端 `/etc/udev/rules.d/` 并重载：
  ```bash
  sudo cp ~/piper_test/rdk_x5/99-dexrobot-libusb.rules /etc/udev/rules.d/
  sudo udevadm control --reload-rules && sudo udevadm trigger
  lsusb -d 3068:0009     # 应看到 USBCANFD-100U-mini
  ```
  规则内容：`SUBSYSTEM=="usb", ATTR{idVendor}=="3068", ATTR{idProduct}=="0009", MODE="0777"`。
- **动态库必须用完整版**：官方 Python SDK 子模块 `dexhand_sdk_python/cpp/sdk/lib/linux/aarch64/libdexhand.so` 缺 3 个触觉增量导出（`get_normal_pressure_delta_021s` / `get_tangent_pressure_angle_021s` / `get_tangent_pressure_delta_021s`），与 Windows 上踩过的坑相同。迁移版脚本统一把 `LibDexHand` 换成 `dexhand_sdk_cpp/lib/linux/aarch64/libdexhand.so`（完整版）。两个库 SHA256 不同，**不要用 `cpp/sdk` 里那个**。
- **相机后端**：X5 用 V4L2，控制台默认 `--cam-backend any`；`--list-cam` 枚举 `/dev/video*`。DShow/MSMF 是 Windows 专用。
- **板端目录**：灵巧手 SDK 建议放 `~/piper_test/sdk/dexrobot/`（内含 `dexhand_sdk_python/` 与 `dexhand_sdk_cpp/`），与 `sdk/piper_sdk/` 平级；若板端已有软链接指向别处，用 `--sdk <目录>` 或 `DEXHAND_SDK` 环境变量显式指定，**不要猜路径**。
- **预检必须遍历所有口**：`for d in /sys/bus/usb/devices/1-1*; ...` 打印 VID:PID + 序列号 + 产品名；每次动手前重新确认，绝不沿用上一轮结论。

---

## 7. 相关文件

| 文件 | 说明 |
| --- | --- |
| `rdk_x5/99-piper-can.rules` | 双机械臂 udev 规则的**仓库副本**（按 SN 绑定 `can_arm1/can_arm2`）；重刷板子时复制到 `/etc/udev/rules.d/` 并 `udevadm control --reload-rules` |
| `rdk_x5/99-dexrobot-libusb.rules` | 灵巧手 ZLG 盒子 libusb 权限规则的**仓库副本**（`3068:0009`） |
| `/etc/udev/rules.d/99-piper-can.rules` | 板端 udev 绑定规则（本文件第 4 节，不在 git 仓库内） |
| `rdk_x5/README.md` | **jim-hand 版迁移说明**：双链路、aarch64 动态库坑、部署步骤与验证清单 |
| `rdk_x5/USB-CAN绑定说明.md` | 本文件：USB 拓扑、绑定关系、漂移时间线与预检命令 |
| `rdk_x5/deploy.sh` | 板端一键部署；`can usb` / 官方 `can_activate.sh` 已弃用，见第 6 节 |
| `docs/PiPER-X产品手册.md` | 机械臂安全与 CAN 连接章节 |
