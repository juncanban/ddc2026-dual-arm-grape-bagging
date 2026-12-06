# RDK X5 迁移说明

> **更新提示（2026-12-06）**：双机械臂场景已改为按 USB 序列号固定命名，接口统一为 `can_arm1` / `can_arm2`。
> 本文及 `deploy.sh` 中提到的 `can_piper` / `can_activate.sh` / `deploy.sh can usb` 方案**已弃用**（会与固定命名冲突，且两路同时存在时会报「CAN 模块数量≠1」）。
> USB 端口映射、udev 规则与验证方法见 [`USB-CAN绑定说明.md`](USB-CAN绑定说明.md)。

本目录（`dpg-hackson/rdk_x5/`）存放 **RDK X5 / Ubuntu 22.04 / ARM64 + SocketCAN** 专用迁移版程序。
开发版（Windows）在 `../self_written/`，官方 SDK 源码在 `../piper_sdk/`，两者均未修改。

## 一句话结论

**`piper_sdk/` 源码一行没改，业务层调用 SDK 的代码也一行没改；变的是 CAN 传输层：python-can 后端、`channel` 语义、运行依赖、波特率设置方式、初始化实参，以及运行/退出方式。**

## 目录内容

| 文件 | 作用 |
| --- | --- |
| `test_enable_toggle.py` | 使能/失能翻转（回车）、回零（z）、1~6 轴各转 5°、夹爪张开/关闭（g/o/c）、现场快照（d）、10 Hz 事件驱动状态监测 |
| `test_arm_comm.py` | RAW CAN / SDK 反馈通信自检 |
| `read_joint_status.py` | 六个关节状态读取 |
| `read_arm_status_motion.py` | 状态 + 运动参数联合读取（依赖同目录 `read_joint_status.py`） |
| `migrate.py` | 开发机执行：从 `self_written/` 重新生成上面 4 个 Linux 版脚本 |
| `deploy.sh` | 板端执行：`install` / `can` / `check` / `run` / `all` |
| `README.md` | 本文件 |

`migrate.py` 每条替换规则都带出现次数断言；以后改功能改 `self_written/`，再跑 `python rdk_x5/migrate.py` 即可，**不要手改 `rdk_x5/*.py`**。

## 迁移变更清单

| 项 | Windows 开发版 | RDK X5 迁移版 |
| --- | --- | --- |
| CAN 后端 | `agx_cando`（python-can 插件，封装 `cando.dll`） | `socketcan`（内核原生） |
| `--channel` | 设备索引 `"0"/"1"/"2"` | SocketCAN 接口名 `can0` / `can_piper` |
| 波特率 | 插件内部 `cando_set_timing` | Python 外 `ip link set can0 type can bitrate 1000000` |
| 依赖 | `python-can-agx-cando` + `python-can` + `typing_extensions` | `python-can` + `typing_extensions` + `can-utils`/`ethtool`/`iproute2` |
| 帮助/排错/示例 | PowerShell、`python xxx.py`、`agx_cando` 提示 | bash、`python3 rdk_x5/xxx.py`、`ip link`/`candump`/`deploy.sh` 提示 |
| 退出安全 | Ctrl+C / EOF 自动失能 | 额外补 `SIGTERM`/`SIGHUP`，SSH 断连、systemd 停止也走失能链 |
| 业务逻辑 | 使能/失能、回零、1~6 轴 5°、限位表、方向标注、状态读取 | **完全不变** |

业务 API 调用数对比（开发版 / 迁移版）：`18/18`、`16/16`、`13/13`、`1/1`。
用 `diff --strip-trailing-cr` 对比，差异只有标题、示例、默认值、帮助文本、排错提示和信号兜底代码。

---

## 原理问答

### Q1：为什么切换后不再有 `agx_cando`、`cando.dll`、数字设备索引？

`agx_cando` 不是硬件接口，而是 **python-can 的一个后端插件名**，由 `python-can-agx-cando/pyproject.toml:31` 注册成 `can.interface` 入口，存在的唯一目的是在 Windows 上封装厂商 `cando.dll`：

- `python-can-agx-cando/setup.py:6` 明确拒绝非 Windows 安装；`python-can-agx-cando/agx_cando/dll.py:43` 用 `ctypes.WinDLL` + `os.add_dll_directory` 加载 DLL，都是 Windows API。RDK X5 是 **ARM64 + Linux**，PE 格式的 x86/x64 DLL 在架构和 ABI 上都加载不了。
- Linux 内核自带 **SocketCAN**，把 CAN 控制器注册成标准网络设备 `can0`，`python-can` 原生支持 `interface="socketcan"`。驱动（官方 USB-CAN 模块的 `gs_usb`，或板载 TCAN4550 的 `m_can/tcan4x5x`）已经做了 DLL 做的事：枚举设备、设波特率、收发帧。
- 因此 Linux 上 `agx_cando` 这个后端名根本不存在，`can.Bus(interface="agx_cando")` 会抛 `CanInterfaceNotImplementedError`。**DLL 与内核驱动是二选一的替代关系**，不是少了什么功能。

### Q2：为什么 `--channel` 改成 SocketCAN 接口名（`can0`/`can_piper`）？

`channel` 的含义由后端定义，SDK 只是原样透传：

| 后端 | `channel` 含义 | 证据 |
| --- | --- | --- |
| `agx_cando` | DLL 扫描出的设备列表下标 `0/1/2` | `python-can-agx-cando/agx_cando/bus.py:206` 把 `self._channel_index` 传给 `cando_malloc(...)` 选第 N 个 USB 设备 |
| `socketcan` | Linux **网络接口名** | `piper_sdk/piper_sdk/hardware_port/can_encapsulation_v0_4_0.py:157` 把 `channel_name` 直接传给 `can.interface.Bus(channel=...)`；`:271` 用 `/sys/class/net/<channel>/operstate` 判断接口是否存在 |

传 `"0"` 时 SocketCAN 会去找一个叫 `0` 的网卡，必然 `No such device`。
`can_piper` 不是另一种硬件，而是官方 `can_activate.sh` 按 USB 硬件端口把接口**重命名固定**后的名字——板子重启或有多个 CAN 设备时 `can0/can1` 会漂移，固定名才能避免「控制左臂动了右臂」。

顺带：波特率的设置位置也变了。Windows 由插件 `cando_set_timing` 设置；Linux 必须在 Python 外用 `ip link` 设置，`CreateCanBus(..., bitrate, ...)` 的参数在 socketcan 后端会被 `python-can` 忽略。

### Q3：说白了 SDK 完全没变，只是 CAN 接口变了、调用 SDK 的变了，是吗？

基本对，但要精确化三点。

**① 变的只是初始化那一行**（`connect()` 里）：

```python
# Windows 开发版                          # RDK X5 迁移版
piper.CreateCanBus("0",    "agx_cando", 1000000, False)
piper.CreateCanBus("can0", "socketcan", 1000000, False)

# 以下全部一字未改
piper.ConnectPort()
piper.EnablePiper() / DisablePiper()
piper.ModeCtrl(0x01, 0x01, 30, 0x00)
piper.JointCtrl(...) / GripperCtrl(...)
piper.GetArmJointMsgs() / GetArmStatus()
```

`EnablePiper()` 内部只是组一个 CAN 帧交给 `_arm_can.SendCanMessage()`，完全不知道底层是 DLL 还是 SocketCAN。协议帧（0x471 使能、0x155~0x157 关节控制等）是纯字节编码，与 CPU/OS 无关。

**② "调用 SDK 的变了"只变在默认值/参数/文案，不是业务调用**：
`self_written/test_enable_toggle.py:69` 返回 `("agx_cando","0")`，`rdk_x5/test_enable_toggle.py:91` 返回 `("socketcan","can0")`；另外改了 `--channel` 帮助文本、运行示例、失败提示。`test_enable_toggle.py` 新增的 SIGTERM/SIGHUP 自动失能属于「部署形态变了」，不是 CAN 接口变了。

**③ 同一份 SDK 源码内部本来就有平台分支**，所以严格说运行时行为也变了，只是不需要我们改代码：

- `piper_sdk/piper_sdk/hardware_port/can_encapsulation_v0_4_0.py:97`：`_share_bus_between_rx_tx = platform.system() in ("Windows", "Darwin")` → Windows 收发共用一个 `can.Bus`，Linux 建 recv/send 两个 Bus（SocketCAN 天然支持）。
- 同文件 `:171` `JudgeCanInfo()` 走 `/sys/class/net` + `ip -details link show`（`:338`），是 Linux 专用路径；我们 `CreateCanBus(..., judge_flag=False)` 跳过了它，所以不依赖。
- `piper_sdk/piper_sdk/interface/piper_interface_v2.py:430`：构造函数在 `can_auto_init=True` 时本来就硬编码 `bustype="socketcan"`。Linux 上甚至可以直接 `C_PiperInterface_V3("can0")` 而不调 `CreateCanBus`；保留显式写法只是为了与 Windows 版对称、方便 `--interface` 覆盖。

唯一被改动的第三方文件是 SDK 里 5 个 `.sh` 辅助脚本的 **CRLF→LF**（`deploy.sh install` 里的 `sed -i 's/\r$//'`），`.py` 源码没有任何改动；`rdk_x5/*.py` 本身是 LF、`self_written/*.py` 是 CRLF，仅是文件格式差异。

RDK X5 的 BPU / 10 TOPS 与这次迁移完全无关。

---

## 部署步骤

### 0. 板子准备
- 刷 **Ubuntu 22.04 完整镜像**（RDKOS ≥ 3.0）；Buildroot 镜像没有 Python，跑不了。
- 电源用 **5V/5A** Type-C，机械臂另接 24V，确认 SSH 可登录。
- 机械臂先在 Windows 上位机切到 **CAN 模式 / 从臂模式**（Linux 无上位机；主臂模式下 `EnablePiper()` 永远失败）。用过拖动示教的，先切「待机模式」再切「CAN 模式」。

### 1. 开发机生成迁移版（已生成，可跳过）
```powershell
cd c:\Users\17306\Desktop\OPC大赛\dpg-hackson
python rdk_x5/migrate.py --check
python rdk_x5/migrate.py
```

### 2. 拷贝到板端（目录结构必须如此）
```bash
ssh sunrise@<X5_IP> "mkdir -p ~/piper_test/piper_sdk"
scp -r rdk_x5 sunrise@<X5_IP>:~/piper_test/
scp -r piper_sdk/piper_sdk sunrise@<X5_IP>:~/piper_test/piper_sdk/
scp -r wheels sunrise@<X5_IP>:~/piper_test/          # 可选：无网络离线装依赖
```
```
~/piper_test/
├── rdk_x5/        (4 个 .py + deploy.sh + migrate.py + README.md)
├── piper_sdk/     (内含 piper_sdk/__init__.py 与 can_activate.sh)
└── wheels/        (可选)
```
不要拷 `python-can-agx-cando/`：它依赖 Windows `cando.dll`，Linux 装不上也不需要。

### 3. 一键部署
```bash
cd ~/piper_test
chmod +x rdk_x5/deploy.sh
./rdk_x5/deploy.sh all          # install + can + check + run
```
远程执行请用 `ssh -t` 分配 TTY（`all` 最后会启动交互程序）。

`all` 各步：
1. `install`：装 `python3-venv / can-utils / ethtool / iproute2`，建 `rdk_x5/.venv`，优先用 `wheels/` 离线装 `python-can==4.6.1` + `typing_extensions`，把 SDK 自带 `.sh` 的 CRLF 转成 LF，验证 `import piper_sdk`。
2. `can`：默认板载 CAN FD（`modprobe can/can_raw/m_can` + `insmod tcan4x5x` → `ip link ... bitrate 1000000 restart-ms 100` → `up`、`txqueuelen 1000`），**不开 `fd on`**（PiPER 用经典 CAN 2.0B 帧）。
   `CAN_SOURCE=usb`（随臂 USB-CAN 模块）时改为：先 `modprobe can/can_raw/gs_usb`（SDK 的 `can_activate.sh` 里 `modprobe gs_usb` 是注释掉的，必须由 `deploy.sh` 先加载），再调 `find_all_can_port.sh` + `can_activate.sh <CAN_IFACE> 1000000 [USB_PORT]`。
3. `check`：核对 `state UP` / `bitrate 1000000` / 无 `fd on`，`timeout 3 candump -n 10` 看约 200Hz 反馈帧（0x2A1~0x2A8 / 0x251~0x256），验证依赖与 SDK 导入。
4. `run`：带 `--interface socketcan --channel can0` 启动交互程序，自动设 `LANG=C.UTF-8`、`PYTHONPATH`。

### 4. 分步 / 自定义
```bash
./rdk_x5/deploy.sh install
./rdk_x5/deploy.sh can                       # 板载 CAN FD
CAN_SOURCE=usb ./rdk_x5/deploy.sh can        # 或 ./rdk_x5/deploy.sh can usb（随臂 USB-CAN 模块）
./rdk_x5/deploy.sh check
./rdk_x5/deploy.sh run --channel can_piper   # run 后面的参数透传给 Python
```
环境变量：`CAN_IFACE=can0`、`CAN_SOURCE=onboard|usb`、`USB_PORT="1-1:1.0"`、`SDK_DIR=...`、`BITRATE=1000000`。
若板载 `can0` 与 USB 模块同时存在，官方 `can_activate.sh` 会因「接口数≠1」报错：先 `bash ~/piper_test/piper_sdk/piper_sdk/find_all_can_port.sh` 查 USB 地址，再用 `USB_PORT="1-1:1.0" CAN_SOURCE=usb ./rdk_x5/deploy.sh can`。

### 5. 交互与验证
- **回车** = 上使能 / 再按 = 下使能；**z** = 回零；**1~6** = 对应轴转 5°（正方向不可达自动改负方向并标注）；**g** = 夹爪张开/关闭 10 mm（优先张开，不可达自动改关闭并标注）；**o** = 夹爪完全张开（70 mm）；**c** = 夹爪完全关闭（0 mm）；**d** = 立即打印现场快照；**q** = 退出（自动失能 + 夹爪安全下电）
- 夹爪由 CAN `0x159` 独立控制（行程模式 + 夹爪使能），**不要求 6 轴已上使能**；反馈来自 `0x2A8`
- 夹爪行程范围 0~70 mm（SDK `gripper_range=[0.0, 0.07]` m），力矩默认 1000 = 1 N·m
- 夹爪指令防堆积：`0x159` 发送间隔 50 ms、最长连发 1.5 s，**到位立即停发**，并在事件里记录实际发送帧数
- 退出时若本会话驱动过夹爪，会先发 `GripperCtrl(当前行程, 0, 0x00=失能)` 安全下电；加 `--keep-gripper` 可跳过

### 6. 状态监测（排查「6 轴突然全部失能」用）
程序启动后有一个 10 Hz 后台线程**只读**采样整机状态，**只在状态变化 / 异常时**打印一行（不是流水账）：

| 输出 | 含义 |
| --- | --- |
| `[MON +xx.xxs] 状态变化 \| 字段: 旧 -> 新` | 关键字段变化：ctrl_mode / arm_status / mode_feed / err_code / 使能位 / 6 轴驱动状态码 / 通信异常位 / 角度超限位 / 夹爪状态码 |
| `[ALERT +xx.xxs] ...` | 异常：arm_status≠0、err_code≠0、轴/夹爪驱动故障位、**非预期失能**、**CAN 收帧停滞 ≥0.5 s**、CAN 错误/丢包计数增长 |
| `[DUMP +xx.xxs] 现场快照` | 告警触发或按 `d` 键时打印：0x2A1 全字段 + 故障码位解码 + 6 轴 `foc_status_code` 解码 + 夹爪 + `/sys/class/net/<can>/statistics` + 最近 20 条指令事件 |

- 故障码**不锁存**：机械臂失能/掉电后回读 `err_code` 往往是 0，所以必须靠运行时监测抓现场
- 建议带日志跑：`python3 rdk_x5/test_enable_toggle.py --channel can_piper --log-file /root/piper_test/mon.log`
- 判读要点：`arm_status=0x05 关节通信异常` / `err_code` 高字节 bit0-5 = 轴 1~6 通信异常 → 多半是 CAN 链路（USB-CAN 掉线重枚举、接触不良、终端电阻）；配合 `[ALERT] CAN 收帧停滞` 与 `dmesg | grep -i usb` 一起看
- 无硬件验证显示：`python3 rdk_x5/read_joint_status.py --demo`、`python3 rdk_x5/read_arm_status_motion.py --demo`
- 只读通信自检：`python3 rdk_x5/test_arm_comm.py --raw-only --duration 3`
- 退出后机械臂应可徒手掰动（说明已下使能）；`ip -details -s link show can0` 看总线错误计数

## 常见问题

| 现象 | 处理 |
| --- | --- |
| `can0: No such device` | 板载 CAN 需 `modprobe m_can` + `insmod tcan4x5x.ko`；或改 `CAN_SOURCE=usb` |
| USB 模式看不到 can 接口 | `sudo modprobe gs_usb`（`deploy.sh can usb` 已自动执行）；再 `lsusb` / `ip -br link show type can` 确认模块在位 |
| `can_activate.sh` 报「CAN 模块数量≠1」 | 板载 can0 与 USB 模块同时存在：先 `bash ~/piper_test/piper_sdk/piper_sdk/find_all_can_port.sh` 查 USB 地址，再 `USB_PORT="1-1:1.0" CAN_IFACE=can_piper CAN_SOURCE=usb ./rdk_x5/deploy.sh can` |
| `candump` 无帧 | 24V 供电、CAN_H/CAN_L 是否接反、两端 120Ω、机械臂是否处于 CAN 模式 |
| `bad interpreter: /bin/sh^M` | `./rdk_x5/deploy.sh install` 已自动修；手动 `sed -i 's/\r$//' ~/piper_test/piper_sdk/piper_sdk/*.sh` |
| 中文日志乱码 | 脚本已设 `LANG=C.UTF-8 PYTHONIOENCODING=utf-8` |
| `No module named piper_sdk` | 确认 `~/piper_test/piper_sdk/piper_sdk/__init__.py` 存在，或用 `--sdk-dir` 指定 |
| 接口名漂移 | 用 `can_activate.sh` 固定为 `can_piper`，再 `CAN_IFACE=can_piper ./rdk_x5/deploy.sh all` |
| 退出后仍带力 | `q` / Ctrl+C / SSH 断连 / SIGTERM 都会走自动失能；真异常请急停断电 |
| 6 轴突然全部失能 | 打开监测看 `[ALERT]`：`arm_status=0x05` / `err_code` 高字节=通信异常 → 查 USB-CAN（`dmesg \| grep -i usb`、`lsusb`、换直插口/短线、独立 5V 供电）；`arm_status=0x07`=碰撞、0x01=急停、0x06=抱闸未打开 |
| 夹爪不动 / 指令堆积 | 夹爪 `0x159` 已改为 50 ms 间隔 + 到位停发；`[CMD]` 事件里能看到实际发送帧数 |

## 验证状态

- **已验证**：`migrate.py --check` 全规则匹配；4 个迁移脚本 `py_compile` 通过；`bash -n deploy.sh` 通过；`deploy.sh --help` 正常；两个 `--demo` 无硬件运行正常；四个脚本默认值均为 `("socketcan","can0")`；SDK 根目录解析指向 `dpg-hackson/piper_sdk`；信号处理器安装无异常（Windows 无 SIGHUP 已做兼容）；`deploy.sh` 与迁移版 `.py` 均为 LF 换行。
- **未验证**：真实 RDK X5 硬件上的 `apt` / `modprobe` / `ip link` / `candump` / `EnablePiper` 等，需板端实机测试。
