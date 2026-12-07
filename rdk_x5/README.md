# RDK X5 迁移说明（jim-hand 分支版）

> 适用分支：**`jim-hand`**（当前工作分支，远端 `28371cf`）。
> 目标板：RDK X5 / RDK OS 3.5.0 / Ubuntu 22.04 / aarch64 / 内核 6.1.83。
> 本文替代旧版 README（旧版只覆盖机械臂 4 个脚本、默认 `can0`、完全没有灵巧手侧）。
> USB 端口与绑定依据：[`USB-CAN绑定说明.md`](USB-CAN绑定说明.md)（本文第 2 节为摘要）。
> 修订：2026-12-06。

---

## 0. 一页速览

**问：按现在的 `jim-hand` 分支，迁移到 RDK X5 怎么做？**

答：**旧迁移版已失效，需要重新生成一版**。原因是 `jim-hand` 把 `cli/` 重构成了 `arm/` 与 `hand/` 两个子目录，并新增了套袋单手调试控制台 `bagging_console/`，而 `rdk_x5/` 仍是旧版（生成器源路径、默认 CAN 接口、灵巧手部分全部对不上）。本版已把生成器、部署脚本、迁移产物和说明文档整体重做。

| 链路 | 设备 | Linux 形态 | 板端入口 |
| --- | --- | --- | --- |
| 机械臂 1 / 2 | 两台 PiPER-X + candleLight USB-CAN（1d50:606f） | **SocketCAN** `can_arm1` / `can_arm2`（按 SN 固定） | `deploy.sh can` / `run --channel can_arm*` |
| 灵巧手 | DexHand021 S + ZLG USBCANFD-100U-mini（3068:0009，USB 1-1.1） | **厂商私有 USB 链路**（libusb），**不产生 `canX` 接口** | `deploy.sh hand-setup` / `hand` |
| 掌心相机 | Generic UVC（1e45:8022，USB 1-1.2） | `/dev/video*`（V4L2） | 控制台 `--cam-backend any` |

**三条总线互相独立**：灵巧手不占机械臂的 `can_arm1/2`，机械臂脚本也绝不能去开 ZLG 盒子。

最短路径（开发机 → 板端）：

```bash
# 开发机（dpg-hackson 根目录）
python rdk_x5/migrate.py --check     # 10 个任务全部规则匹配
python rdk_x5/migrate.py             # 生成 rdk_x5/*.py 与 rdk_x5/hand/**

# 拷贝到板端（见第 6 节完整命令）
scp -r rdk_x5 sdk/piper_sdk/piper_sdk sdk/dexrobot/dexhand_sdk_* <user>@<X5_IP>:~/piper_test/

# 板端
cd ~/piper_test && chmod +x rdk_x5/deploy.sh
./rdk_x5/deploy.sh all               # install + hand-setup + can + check（不自动启动程序）
./rdk_x5/deploy.sh run --channel can_arm1     # 机械臂交互（需 ssh -t）
./rdk_x5/deploy.sh hand                        # 套袋控制台 → http://<X5_IP>:5001
```

> ✅ **2026-12-06 15:20 已实机部署验证**：板端 `root@10.10.2.14`，实际部署在 **`/root/piper_test/`**（沿用板端既有的 `.venv`，不是 `/home/sunrise/piper_test`）。两路 CAN、ZLG 盒、掌心相机、灵巧手 SDK 均已跑通，详见第 7 节。
> 下文 `~/piper_test/` 泛指「板端部署根」，本次等价于 `/root/piper_test/`；若改用 `sunrise` 用户则对应 `/home/sunrise/piper_test/`，用 `BASE`/`DEX_DIR`/`SDK_DIR` 显式指定即可。

---

## 1. 为什么要重做一版（现状诊断）

### 1.1 `jim-hand` 相对旧 `master` 的变化

| 变化 | 提交 | 对迁移的影响 |
| --- | --- | --- |
| `cli/` 重构为 `arm/` + `hand/`，修正 SDK 路径基准 | `fb9baba` | 旧 `migrate.py` 的 `SRC = ROOT/cli` 全部失配 |
| 新增 `cli/hand/bagging_console/`（45KB Python + 32KB 网页 + phases.json） | `28371cf` | `rdk_x5/` 里**完全没有对应迁移版** |
| `test_enable_toggle.py` 换成 383 行新实现（旧版 1028 行） | `fb9baba` | 生成物需重新生成 |
| `.gitignore` 不同（不再忽略 `hand.zip`） | — | 拷贝时注意别把 73MB 上位机包误传板端 |

**实测**：切到 `jim-hand` 后直接跑旧生成器，报
`[FAIL] 缺少源文件: .../cli/test_enable_toggle.py` → 退出码 1。
也就是说，**不先改 `migrate.py`，一条迁移版脚本都生成不出来**。

### 1.2 旧 `rdk_x5/` 另外三个硬伤

1. **默认 `--channel can0`**：`can0` 是板载 SPI TCAN4X5X（`m_can`/`tcan4x5x`），**不是机械臂**。按回车上使能会打到空总线上；更糟的是历史上有过 `can1/can2` 两臂互换，用漂移名可能动错臂。
2. **仍建议 `can_piper` / `can_activate.sh` / `deploy.sh can usb`**：`develop` 分支已按 USB 序列号做了 udev 固定命名，官方脚本会按端口把单路改名成 `can_piper`，与固定名冲突、两路同时在还会报「接口数≠1」。
3. **没有灵巧手链路**：旧的"纯 CAN 后端切换"结论只回答了机械臂，灵巧手走的是完全不同的厂商 USB 协议。

### 1.3 本版改了什么

| 文件 | 变更 |
| --- | --- |
| `rdk_x5/migrate.py` | **重写**：源改到 `cli/arm` 与 `cli/hand`；默认接口 `can_arm1`；新增 hand 侧 4 个生成任务 + 2 个静态文件；保留「规则出现次数断言」 |
| `rdk_x5/deploy.sh` | **重写**：双固定接口 `can_arm1/can_arm2`；废弃 `can usb`；新增 `hand-setup` / `hand`；`all` 不再自动启动交互程序 |
| `rdk_x5/*.py`（4 个） | **重新生成**：默认 `can_arm1`，示例/排错/帮助改板端，`test_enable_toggle.py` 保留 SIGTERM/SIGHUP 自动失能 |
| `rdk_x5/hand/**` | **新增**：`control_fingers.py`、`read_finger_servo_status.py`、`bagging_console/`（含 `phases.json`、`static/index.html`、README） |
| `rdk_x5/99-piper-can.rules` | 从 `develop` 恢复（按 SN 绑定两臂） |
| `rdk_x5/99-dexrobot-libusb.rules` | 新增（ZLG 盒子 `3068:0009` 的 libusb 权限） |
| `rdk_x5/USB-CAN绑定说明.md` | 从 `develop` 恢复并补「灵巧手/相机非 SocketCAN 链路」与 aarch64 库约定 |
| `rdk_x5/README.md` | 本文 |

**未迁移**：`check_can_adapter.py`、`check_dexhand021s_link.py` —— 纯 Windows `zlgcan.dll` 诊断工具，Linux 上由 `hand-setup` 的符号校验 + `lsusb` 取代。
**不动**：`cli/` 仍是唯一真源；`piper_sdk/` 源码一行未改（仅部署时把自带 `.sh` 的 CRLF 转 LF）。

---

## 2. 硬件与 USB 拓扑（来自之前的记录）

完整表格、漂移时间线、udev 规则全文与预检命令见 [`USB-CAN绑定说明.md`](USB-CAN绑定说明.md)，此处只列结论：

| USB 口 | VID:PID | 序列号 | 设备 | 链路 |
| --- | --- | --- | --- | --- |
| `1-1` | 05e3:0610 | — | Genesys USB2.1 Hub | — |
| `1-1.1` | **3068:0009** | 93FB… | ZLG USBCANFD-100U-mini | 灵巧手（libusb 私有协议） |
| `1-1.2` | 1e45:8022 | 200901010001 | Generic USB camera | 掌心相机（V4L2） |
| `1-1.3` | 1d50:606f | **004B0042…3731** | candleLight | **第一臂 → `can_arm1`** |
| `1-1.4` | 1d50:606f | **004B003F…3731** | candleLight | **第二臂 → `can_arm2`** |

- 两个 candleLight 走 `gs_usb` 原生 SocketCAN，**不是 USB 转串口**，没有 `/dev/ttyUSB*` 是正常的。
- `can0` = 板载 SPI TCAN4X5X，与本项目外设无关，**弃用**。
- `can1/can2/can_piper` 会漂移甚至两臂互换（实测发生过两次），**全部弃用**。
- udev 规则按 `ATTRS{serial}` 绑定，与插在哪个口、枚举顺序、是否重启都无关。
- **每次动手前重新遍历所有 USB 口**，打印 VID:PID + SN + 产品名；只查单个口的 SN 会把摄像头误判成 CAN 适配器。

---

## 3. 原理：两条 CAN 链路不是一回事

### 机械臂（沿用旧结论，仍成立）

`piper_sdk/` 源码未改；变的只是 `connect()` 里那一行：

```python
# Windows 开发版                              # RDK X5 迁移版
piper.CreateCanBus("0", "agx_cando", ...)   →  piper.CreateCanBus("can_arm1", "socketcan", ...)
```

`agx_cando` 是 python-can 在 Windows 上封装 `cando.dll` 的插件（x86 PE，aarch64/Linux 加载不了）；Linux 用内核原生 SocketCAN，`channel` 语义从「DLL 设备下标」变成「网络接口名」。波特率在 Python 外由 `ip link ... bitrate 1000000` 设置（socketcan 后端会忽略 `CreateCanBus` 的 bitrate 实参）。协议帧（0x471 使能、0x155~0x157 关节控制、0x2A1~0x2A8 反馈）是纯字节编码，与 CPU/OS 无关。

### 灵巧手（本版新增，与上面完全不同）

灵巧手不经过 python-can / SocketCAN：

```
bagging_console.py / control_fingers.py
    → dexhand_sdk_python（dexhand.dexhand，ctypes 包装）
    → libdexhand.so（厂商 C++ 库）
    → libusb-1.0 / libusbcanfd.so / libserial.so
    → USB 1-1.1 的 ZLG USBCANFD-100U-mini（3068:0009）
    → CANFD 私有协议 → DexHand021 S 三指手
```

所以：
- 板上不会出现「灵巧手的 `canX` 接口」，用 `candump` 也抓不到它的帧；
- 必须给普通用户 libusb 权限（`99-dexrobot-libusb.rules` 的 `MODE="0777"`）；
- `AdapterType.ZLG_MINI`（值 42）由 SDK 打开盒子，`--adapter mini` 是板端固定参数；
- 相机是第三条独立链路，走 V4L2，Windows 的 `dshow`/`msmf` 后端在板端不可用。

---

## 4. 关键技术坑：aarch64 动态库缺 3 个接口

这是本版最硬的发现。官方仓库里有两个不同的 `libdexhand.so`：

| 库 | 大小 | SHA256 前缀 | 3 个触觉增量导出 |
| --- | --- | --- | --- |
| `dexhand_sdk_python/cpp/sdk/lib/linux/aarch64/libdexhand.so` | 2.47 MB | `7698c18…` | **缺** |
| `dexhand_sdk_cpp/lib/linux/aarch64/libdexhand.so` | 3.18 MB | `db648da…` | **齐全** |

缺失的接口（本机实测符号对比）：

```
get_normal_pressure_delta_021s        ✗ / ✓
get_tangent_pressure_angle_021s       ✗ / ✓
get_tangent_pressure_delta_021s       ✗ / ✓
```

这与 `2026-12-06` 在 Windows 上踩过的 `dexhand.dll` 缺接口是**同一个坑**：Python SDK 锁定的 `cpp/sdk` 子模块比 wrapper 旧。`dexhand.py` 在 `import` 时就用 `cdll.LoadLibrary(.../cpp/sdk/lib/linux/aarch64/libdexhand.so)` 加载了旧库，运行到触觉接口就会 AttributeError。

**三层修复（缺一不可）：**

1. **部署时覆盖**（`deploy.sh hand-setup`）：把完整版 `dexhand_sdk_cpp/lib/linux/<arch>/libdexhand.so` 拷到 `cpp/sdk/lib/linux/<arch>/`，原文件备份为 `.bak`，并用 `grep -a` 校验 3 个符号。
2. **运行时双保险**（`migrate.py` 生成的 3 个 hand 脚本）：Linux 分支显式 `_dh.LibDexHand = CDLL(完整版绝对路径, mode=RTLD_GLOBAL)`，即使跳过 `hand-setup` 也尽量可用。
3. **shell 层 `LD_LIBRARY_PATH`**：两个 `.so` 都没有 `$ORIGIN` RUNPATH，却依赖 `libusbcanfd.so` / `libserial.so`。Python 进程**启动后**再改 `os.environ["LD_LIBRARY_PATH"]` 对 glibc 的 dlopen 已无效，所以必须在 `deploy.sh hand` / `hand-setup` 里 `export`，而不是在 Python 里设。
4. **重建 soname 软链接**（板端实机新发现）：官方 SDK 在 Windows 打包时把符号链接解引用成了「内容 = 目标文件名」的小文本，`libusbcanfd.so.1.0.12` 只有 14 字节、`libserial.so` 只有 18 字节，dlopen 报 `OSError: libusbcanfd.so.1.0.12: file too short`。`readelf -d` 显示 `libdexhand.so` 的 NEEDED 是 `libusbcanfd.so.1.0.12` + `libserial.so.1`，而 `libusbcanfd.so` 又需要 `libusb-1.0.so.0`。`hand-setup` 会在两个 aarch64 库目录幂等重建这 5 个链接：

   | 链接名 | 指向 |
   | --- | --- |
   | `libusbcanfd.so.1.0.12` / `.1.0.8` | `libusbcanfd.so` |
   | `libserial.so.1` / `libserial.so` | `libserial.so.1.0.0` |
   | `libusb-1.0.so.0` | `libusb-1.0.so` |

**另外两处只在 Linux 才暴露的 Python bug**（Windows 不走对应分支，一直没被发现；已修在 `cli/hand/bagging_console/bagging_console.py`，重新生成迁移版后生效）：

- `_prepare_linux()` 里 `libdir = lib_path.parent` 是 `PosixPath`，`libdir + os.pathsep` 抛 `TypeError: unsupported operand type(s) for +: 'PosixPath' and 'str'`；同时 `CDLL(p)` 也需要 str 路径。→ 改成 `libdir = str(...)` + `os.path.join`。
- `locate_sdk()` 原逻辑「哪个文件存在就优先选哪个」，而 SDK 包里**同时带有 `lib/windows/dexhand.dll`**，在 Linux 上会误把 x86 PE DLL 交给 `CDLL`。→ 改成按 `SYSTEM` 分支：Windows 选 `.dll`，Linux 只选 `lib/linux/<arch>/libdexhand.so`。

> 顺带区分：`DexHandGUI-Pro-v1.1.0.b251124` 上位机包里 82 个 ELF **全是 x86-64**，在 X5 上直接 `Exec format error`（退出码 126），板端无 `qemu-x86_64`。那个包不能用；能用的是官方 SDK 里的 **aarch64 动态库 + Python wrapper**。
> 若板端已有指向灵巧手 SDK 的软链接或别的目录，用 `DEX_DIR=...` / `DEXHAND_SDK=...` / `--sdk <目录>` 显式指定，**不要猜路径**。

---

## 5. 迁移变更清单（生成规则）

`migrate.py` 保持「每条规则带出现次数断言」的设计，`--check` 不写文件；源文件被改过导致失配时会明确报出期望/实际次数。

| 源（`cli/`） | 产物（`rdk_x5/`） | 规则数 | 主要改动 |
| --- | --- | --- | --- |
| `arm/test_enable_toggle.py` | `test_enable_toggle.py` | 12 | 默认 `can_arm1`、板端示例、信号自动失能、排错文案 |
| `arm/test_arm_comm.py` | `test_arm_comm.py` | 11 | 同上，含两处排查建议块 |
| `arm/read_joint_status.py` | `read_joint_status.py` | 6 | 默认 `can_arm1`、用法块 |
| `arm/read_arm_status_motion.py` | `read_arm_status_motion.py` | 5 | 复用 base 默认值、7 处命令替换 |
| `hand/control_fingers.py` | `hand/control_fingers.py` | 2 | SDK 根注释 + **完整库替换** |
| `hand/read_finger_servo_status.py` | `hand/read_finger_servo_status.py` | 2 | 同上 |
| `hand/bagging_console/bagging_console.py` | `hand/bagging_console/bagging_console.py` | 9 | SDK 候选路径指向 `~/piper_test/sdk/dexrobot`、**完整库替换**、V4L2 后端、`--host 0.0.0.0`、`--cam-backend any` |
| `hand/bagging_console/README.md` | 同名 | 2 | 板端运行命令与注意事项 |
| `hand/bagging_console/phases.json` | 同名 | 直接拷贝 | — |
| `hand/bagging_console/static/index.html` | 同名 | 直接拷贝 | — |

`cli/*.py` 是 CRLF，产物统一写 LF（`newline="\n"`），避免板端 `bad interpreter: /bin/sh^M`。

---

## 6. 操作步骤（怎么做）

### 6.0 开发机：重新生成

```bash
cd "C:/Users/17306/Desktop/OPC大赛/dpg-hackson"
python rdk_x5/migrate.py --check    # 期望：[CHECK DONE] 8 个生成任务 + 2 个静态文件全部匹配
python rdk_x5/migrate.py            # 生成；--arm-only / --hand-only 可只跑一半
python -m py_compile rdk_x5/*.py rdk_x5/hand/*.py rdk_x5/hand/bagging_console/*.py
```

以后改功能：**改 `cli/`，再跑一次 `migrate.py`**，不要手改 `rdk_x5/*.py`。

### 6.1 板端目录与拷贝

```
~/piper_test/
├── rdk_x5/          迁移版（本目录整体拷过去；内含 .venv，位置不可移动）
├── cli/             自研命令行程序
├── web/             Web 控制台
├── sdk/             第三方 SDK 与离线依赖
│   ├── piper_sdk/   内含 piper_sdk/__init__.py（官方包）
│   ├── dexrobot/    dexhand_sdk_python/ + dexhand_sdk_cpp/（**必须含 aarch64 库**）
│   └── wheels/      可选，离线 whl
├── log/             运行日志（mon_*.log / web_server.log 等）
├── _backup/         旧版备份（rdk_x5.bak_*）
├── piper_sdk -> sdk/piper_sdk   （旧位置软链兜底）
├── dexrobot  -> sdk/dexrobot    （旧位置软链兜底）
└── wheels    -> sdk/wheels      （旧位置软链兜底）
```

> 本次实机用的是 `root@10.10.2.14`（`~` = `/root`），目标即板端既有的 `/root/piper_test/`；若改用 `sunrise`，把 `U` 换掉即可，或用 `BASE`/`DEX_DIR`/`SDK_DIR` 显式指定。

```bash
IP=10.10.2.14; U=root
ssh $U@$IP "mkdir -p ~/piper_test/sdk/piper_sdk ~/piper_test/sdk/dexrobot ~/piper_test/sdk/wheels"
scp -r rdk_x5                                  $U@$IP:~/piper_test/
scp -r sdk/piper_sdk/piper_sdk                     $U@$IP:~/piper_test/sdk/piper_sdk/
scp -r sdk/dexrobot/dexhand_sdk_python \
      sdk/dexrobot/dexhand_sdk_cpp          $U@$IP:~/piper_test/sdk/dexrobot/
# 可选：离线依赖
scp -r sdk/wheels                                  $U@$IP:~/piper_test/sdk/
```

> `sdk/dexrobot/` 被 `.gitignore` 排除（约 1.2 GB，含仿真仓库），**不在 git 里**，必须单独拷；板端只需要 `dexhand_sdk_python` 与 `dexhand_sdk_cpp` 两个。
> 不要拷 `python-can-agx-cando/`（Windows DLL）、`DexHandGUI-Pro-*` 压缩包（x86-64 跑不了）、`hand.zip`。

### 6.2 udev 与 CAN（机械臂）

```bash
cd ~/piper_test && chmod +x rdk_x5/deploy.sh
./rdk_x5/deploy.sh hand-setup     # 会同时装两臂的 99-piper-can.rules 与 ZLG 权限规则
# 固定名需接口 DOWN 才能生效：重新插拔两个 candleLight 或重启板子
./rdk_x5/deploy.sh can           # both：can_arm1 + can_arm2 各 1M / sample-point 0.750 / restart-ms 100
./rdk_x5/deploy.sh can arm1      # 也可只配一路
```

**不要**跑 `can_activate.sh` / `can_config.sh` / `deploy.sh can usb`：本版遇到这些参数会直接报错拒绝。

### 6.3 依赖

```bash
./rdk_x5/deploy.sh install       # python3-venv / can-utils / ethtool / iproute2 / libusb / usbutils / v4l-utils
                                 # + venv(python-can==4.6.1, typing_extensions)
./rdk_x5/deploy.sh hand-setup    # + flask / numpy / opencv-python-headless
```

无网络时先把 whl 放进 `~/piper_test/sdk/wheels/`，或设 `PIP_INDEX=<内网源>`。

### 6.4 自检

```bash
./rdk_x5/deploy.sh check
# 逐项输出：两路 CAN 的 state/bitrate、candump 抓 0x2A1~ 反馈帧、
#           piper_sdk 导入、lsusb -d 3068:0009、/dev/video*、两份 udev 规则
```

另可无硬件验证：
```bash
python3 rdk_x5/read_joint_status.py --demo
python3 rdk_x5/read_arm_status_motion.py --demo
python3 rdk_x5/hand/bagging_console/bagging_console.py --no-hand --no-cam   # 网页但无硬件
```

### 6.5 启动

```bash
# 机械臂（交互，需 ssh -t 分配 TTY；默认 can_arm1）
./rdk_x5/deploy.sh run --channel can_arm1
./rdk_x5/deploy.sh run --channel can_arm2     # 第二臂，另开一个会话

# 灵巧手套袋控制台（浏览器开 http://<X5_IP>:5001）
./rdk_x5/deploy.sh hand
./rdk_x5/deploy.sh hand --no-cam             # 没接相机时
./rdk_x5/deploy.sh hand --no-hand            # 只调前端/阶段参数
./rdk_x5/deploy.sh hand --list-cam           # 枚举 /dev/video*
```

`hand` 会自动 `export LD_LIBRARY_PATH`（两个 aarch64 库目录）与 `PYTHONPATH`，并带上 `--host 0.0.0.0 --adapter mini`。控制台的按键/滑条语义、`phases.json` 五阶段参数、CSV 电流记录、截图联动与 Windows 版一致。

---

## 7. 验证状态

**本地已验证（2026-12-06）**
- `migrate.py --check`：8 个生成任务 + 2 个静态文件全部规则匹配，重复运行幂等。
- `migrate.py` 实际生成 10 个文件；全部 `.py` 通过 `py_compile`。
- 4 个 arm 脚本默认值均为 `("socketcan", "can_arm1")`；`read_arm_status_motion.py` 经 `base._default_iface()` 继承。
- 两个 `--demo` 无硬件运行正常；`bash -n deploy.sh` 通过；`deploy.sh --help` 正常。
- `rdk_x5/` 下所有 `.py/.sh/.json/.html/.md/.rules` 均为 LF。
- 两个 aarch64 库符号对比、udev 规则内容、目录自洽性已静态核对。

**板端实机已验证（2026-12-06 15:12~15:25，`root@10.10.2.14` / `/root/piper_test/`）**
- 上传：16.46 MB / 561 文件，`sha256sum -c` **560 OK / 0 FAIL**；旧 `rdk_x5/` 备份为 `rdk_x5.bak_20261206_151712`。
- 写入前重新遍历 USB：1-1.1 ZLG `3068:0009`、1-1.2 摄像头、1-1.3 SN `004B0042…` → `can_arm1`、1-1.4 SN `004B003F…` → `can_arm2`，与绑定说明一致。
- `hand-setup`：两份 udev 规则装好、完整版 aarch64 库覆盖并校验 3 个符号、soname 软链接修复、flask 补齐（numpy/opencv 已存在故跳过，避免 headless 冲突）、`import dexhand` 成功且 3 个触觉接口 OK。
- `can both`：两路 `UP / ERROR-ACTIVE / 1 Mbps / sample-point 0.750`，`parentdev` 分别为 `1-1.3:1.0` / `1-1.4:1.0`。
- `check`：`candump can_arm1` 抓到 `2A1~2A5` 反馈帧；`python-can 4.6.1` 与 `piper_sdk` 导入 OK；`lsusb -d 3068:0009` 命中；`/dev/video0,1` 存在。
- 只读读两臂六轴：第一臂 J1=-94.36°、第二臂 J6=-124.70°，两臂 `arm_status=0 / err_code=0 / 全轴失能 / 通讯正常`（高速帧 102~105 Hz、低速 20 Hz）。
- 控制台：`--list-cam` 枚举到 `CAM 0 640x480 可读帧=是`；`--no-hand --no-cam` 下 Flask 起在 `0.0.0.0`，`load_sdk()` 定位到完整版 aarch64 库、`DexHand021S loaded: True`。

**仍未验证（按约定由操作者本人执行）**
- 所有**使能 / 运动**指令（`EnablePiper`、`JointCtrl`、灵巧手点动、套袋阶段回放）一次都没跑；两臂仍保持失能。
- ZLG 盒子真正打开并与灵巧手通信（读 device_id / 固件版本）、相机 MJPEG 实时画面、网页端实际操作，待真机联调。
- 板端原「灵巧手链接」核查：全盘只有 `/root/dexhand_gui/.../lib/libdexhand.so`（x86-64，不可用），**没有可用的 SDK 目录或软链接**；本次已新建 `/root/piper_test/sdk/dexrobot/`，只传运行必需部分（241 MB 的 URDF 模型未传，需要仿真时再补）。

---

## 8. 常见问题

| 现象 | 处理 |
| --- | --- |
| `migrate.py --check` 报「缺少源文件」 | 确认当前分支是 `jim-hand` 且 `cli/arm|hand/` 存在；本版已适配新布局 |
| `[FAIL] 规则期望 N 处、实际 M 处` | `cli/` 被改过；同步更新 `migrate.py` 里对应规则，**不要**手工改生成物 |
| `can_arm1: No such device` | udev 规则未生效：放 `99-piper-can.rules` → `udevadm control --reload-rules` → 在接口 DOWN 时重插/重启；见绑定说明第 4 节 |
| `candump` 无帧 | 24V 供电、CAN_H/CAN_L 是否接反、两端 120Ω、机械臂是否处于 CAN/从臂模式 |
| 灵巧手 `create_021s 返回空实例` | ZLG 盒权限/被占用：确认 `lsusb -d 3068:0009`、`99-dexrobot-libusb.rules` 已装、没有别的进程占着盒子 |
| `AttributeError: get_*_delta_021s` | 用了 `cpp/sdk` 的缺接口旧库；跑 `./rdk_x5/deploy.sh hand-setup` 覆盖完整版 |
| `libusbcanfd.so: cannot open shared object file` | `LD_LIBRARY_PATH` 没在 shell 层 export；用 `./rdk_x5/deploy.sh hand` 启动，别直接 `python bagging_console.py` |
| 网页打不开 5001 | 迁移版默认 `--host 0.0.0.0`；确认板端 IP、防火墙，或 `--host 127.0.0.1` 只在板内访问 |
| 相机黑屏 / 枚举不到 | `ls /dev/video*`；用 `--cam-backend any` / `--list-cam`；`v4l-utils` 已装则 `v4l2-ctl --list-devices` |
| `No module named piper_sdk` / `dexhand` | 检查 `~/piper_test/sdk/piper_sdk/piper_sdk/__init__.py` 与 `~/piper_test/sdk/dexrobot/dexhand_sdk_python/dexhand/` |
| `Exec format error` | 又在跑 x86-64 的 `DexHandGUI-Pro` 上位机；板端只能用 aarch64 库 |
| 退出后机械臂仍带力 | `q` / Ctrl+C / SSH 断连 / SIGTERM 都走自动失能；真异常请急停断电 |
| `libusbcanfd.so.1.0.12: file too short` | 官方包的 soname 软链接被打包成小文本；`./rdk_x5/deploy.sh hand-setup` 会幂等重建 5 个链接（见第 4 节） |
| `TypeError: PosixPath + str` / 动态库显示 TypeError | `_prepare_linux()` 的 `libdir` 未转 str；已修在真源并重新生成，重传 `bagging_console.py` |
| 控制台动态库指向 `.dll` / `CDLL` 打不开 | `locate_sdk()` 按系统分支选择，Linux 只取 `lib/linux/<arch>/libdexhand.so`；已修 |
| `opencv-python` 与 headless 冲突 | `hand-setup` 只装缺失项（板端已有 opencv-python，跳过 headless） |

---

## 9. 安全约定（必须遵守）

- **两臂必须分开测试**：一次只启动一个脚本实例、只驱动一条臂的指定轴，另一臂不得动；动作/使能代码由操作者本人在命令行执行。
- 上使能后 6 轴带电保持位置；动作前确认周围空旷、支架稳固、24V 供电、已退出松灵上位机、机械臂处于 CAN/从臂模式。
- 灵巧手点动前先小角度逐段验证 `phases.json`；手指1 机械零位约 2°，0x55 霍尔模式曾实测堵转，堵转后需清错 + 等 3 s。
- 每次动手前**重新遍历所有 USB 口**确认接口↔设备映射，绝不沿用上一轮结论。
- `deploy.sh all` 到 `check` 为止，**不自动启动任何交互/动作程序**。

---

## 10. 文件索引

| 文件 | 说明 |
| --- | --- |
| `rdk_x5/migrate.py` | 开发机迁移生成器（唯一真源 `cli/`） |
| `rdk_x5/deploy.sh` | 板端一键部署与启动 |
| `rdk_x5/README.md` | 本文 |
| `rdk_x5/USB-CAN绑定说明.md` | USB 拓扑、SN 绑定、漂移时间线、udev 规则全文、预检命令 |
| `rdk_x5/99-piper-can.rules` | 双机械臂按 SN 绑定 `can_arm1/can_arm2`（仓库副本） |
| `rdk_x5/99-dexrobot-libusb.rules` | ZLG 盒子 libusb 权限（仓库副本） |
| `rdk_x5/hand/bagging_console/README.md` | 套袋控制台功能与板端运行参数 |
| `cli/arm|hand/` | Windows 开发版（唯一真源） |
| `docs/交接-板端上传switch_arm_mode.md` | 另一会话留下的 `switch_arm_mode.py` 上传交接（注意该文件在当前分支未跟踪） |
