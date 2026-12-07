# DDC2026 双臂葡萄套袋机器人

DDC2026 黑客松作品：基于 RDK X5 的双臂协同葡萄套袋机器人。硬件包含两台 AgileX PiPER-X 六轴机械臂、DexHand021 S 三指灵巧手、两个 candleLight USB-CAN 适配器、ZLG USBCANFD-100U-mini 与掌心 UVC 相机。

仓库：<https://github.com/juncanban/ddc2026-dual-arm-grape-bagging.git>

当前主控制方式是 **笔记本浏览器 + 板端 Web 桥接**：`web/console.html` 提供极简数字键盘控制台，`web/server.py` 把 HTTP 指令翻译成 `piper_sdk` / 灵巧手 SDK 调用。流程默认以**单步调试模式**执行 13 步套袋动作，每一步执行前暂停，便于点动微调。

---

## 1. 软件架构

```text
笔记本浏览器  web/console.html（也可打开 http://<X5_IP>:8080/console.html）
      │  HTTP / JSON，X-Auth-Token
      ▼
RDK X5  web/server.py（Python 标准库 HTTP 服务，无 Web 框架）
      ├── piper_sdk + python-can ──► SocketCAN can_arm1 ──► 臂1（含夹爪）
      │                        └──► SocketCAN can_arm2 ──► 臂2
      ├── dexhand_sdk_python ──► libdexhand.so + libusb ──► ZLG 盒 ──► DexHand021 S
      └── /dev/video*（UVC 相机；当前 13 步流程未调用）
```

关键点：

- 两路机械臂 CAN 与灵巧手 USB 链路**互相独立**；灵巧手不占 `can_arm1/2`，也不产生 SocketCAN 接口。
- `web/server.py` 复用板端 `cli/test_enable_toggle.py`、`cli/arm/arm_console.py`、`cli/arm/dual_arm_flow.py` 的业务函数，因此板端必须保留完整 `cli/` 目录。
- Web 层只用标准库；运动层依赖板端 `rdk_x5/.venv` 中的 `python-can`、`piper_sdk` 与灵巧手 SDK。
- 所有运动指令在服务端全局锁内串行执行；多开页面会互相打断连续点动，建议只开一个控制台。

---

## 2. 目录结构

| 路径 | 说明 |
| --- | --- |
| `web/server.py` | HTTP API 服务：双臂使能/点动/夹爪、灵巧手、13 步流程、单步暂停、参数微调 |
| `web/console.html` | 极简数字键盘控制台（当前默认 UI），单步流程、起始步、两臂/夹爪/灵巧手参数面板 |
| `web/index.html` | 服务根路径 `/` 提供的完整控制面板 |
| `cli/arm/` | 机械臂命令行真源：`arm_console.py`、`dual_arm_flow.py`、`test_enable_toggle.py`、`piper_console.py`、`workspace.json`、`flow.json` |
| `cli/hand/` | 灵巧手命令行脚本与套袋控制台 |
| `cli/switch_arm_mode.py` | 机械臂模式切换 |
| `rdk_x5/` | 板端迁移包：`deploy.sh`、`migrate.py`、udev 规则、Linux 版脚本、`USB-CAN绑定说明.md` |
| `sdk/` | 第三方 SDK：`piper_sdk/`、`piper_ros/`、`dexrobot/`（灵巧手官方 SDK）、`wheels/` 等；大体积目录已 gitignore |
| `docs/` | `PiPER-X产品手册.md`、本地化配图、灵巧手 SDK 索引、CAN 检测报告、历史交接文档 |
| `rdk_ssh.py` / `rdk_put.py` / `rdk_sftp.py` | 开发机侧 SSH 命令、SFTP 上传、SFTP 下载工具；凭据从 `RDK_PWD` 环境变量读取，不落盘 |
| `requirements.txt` | 依赖清单（`python-can==4.6.1`、`typing_extensions` 等） |
| `README.en.md` | 英文版框架说明 |
| `log/` `tmp/` `__pycache__/` | 运行产物，已忽略 |

`dexrobot` 是 Windows 下指向 `sdk/dexrobot` 的目录联接，供本地灵巧手脚本按 `ROOT/dexrobot` 定位 SDK。

---

## 3. 硬件链路与固定命名

完整 USB 拓扑、udev 规则与漂移记录见 [`rdk_x5/USB-CAN绑定说明.md`](rdk_x5/USB-CAN绑定说明.md)。

| 设备 | 链路 | 板端名称 |
| --- | --- | --- |
| 第一台 PiPER-X + candleLight SN `004B0042…` | SocketCAN 1 Mbps | `can_arm1` |
| 第二台 PiPER-X + candleLight SN `004B003F…` | SocketCAN 1 Mbps | `can_arm2` |
| DexHand021 S + ZLG USBCANFD-100U-mini (`3068:0009`) | 厂商私有 USB 协议 | `libusb`，无 `canX` |
| 掌心相机 (`1e45:8022`) | V4L2 | `/dev/video*` |

`can0` 是板载 SPI CAN，`can1/can2/can_piper` 会漂移甚至两臂互换，**一律弃用**。不要运行官方 `can_activate.sh` / `can_config.sh` / `deploy.sh can usb`。

### 板子重新上电后恢复 CAN

板端部署根为 `/root/piper_test/`（本次实机 `root@10.10.2.14`）。重启后 `can_arm1/2` 与 Web 服务都会丢失，需重新拉起：

```bash
cd dpg-hackson
RDK_PWD=<密码> python rdk_ssh.py "for c in can_arm1 can_arm2; do ip link set \$c down; ip link set \$c type can bitrate 1000000 sample-point 0.750 restart-ms 100; ip link set \$c txqueuelen 1000; ip link set \$c up; done"
RDK_PWD=<密码> python rdk_ssh.py "cd /root/piper_test && setsid rdk_x5/.venv/bin/python web/server.py --host 0.0.0.0 --port 8080 --token piper >log/web_server.log 2>&1 < /dev/null &"
RDK_PWD=<密码> python rdk_ssh.py "pgrep -af web/server.py; ss -tln | grep 8080; ip -br link show type can | grep arm"
```

第二条命令因 SSH 通道未释放可能显示本地超时，但 `setsid` 已让服务脱离会话；用第三条命令确认即可。

---

## 4. 启动 Web 服务

```bash
# 板端（真机）
cd /root/piper_test
rdk_x5/.venv/bin/python web/server.py --host 0.0.0.0 --port 8080 --token piper

# 开发机无硬件自检
python web/server.py --demo --port 8080
```

常用参数：

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `--host` | `127.0.0.1` | 局域网访问必须 `0.0.0.0` 并配 `--token` |
| `--port` | `8080` | HTTP 端口 |
| `--arm1-channel` / `--arm2-channel` | `can_arm1` / `can_arm2` | 两路 SocketCAN 接口名 |
| `--interface` | `socketcan` | python-can 后端 |
| `--bitrate` | `1000000` | 仅作初始化参数；实际波特率由 `ip link` 设置 |
| `--token` | 空 | 请求头 `X-Auth-Token` 校验，当前部署用 `piper` |
| `--demo` | 关 | 无硬件模拟，验证前端与 API |
| `--cont-period-ms` | `40` | 后端连续点动周期 |
| `--debug-max-step-ceiling` | `30` | 调试区单次角度上限（度） |

页面地址：

- 极简控制台：<http://10.10.2.14:8080/console.html?token=piper&auto=1>
- 完整面板：<http://10.10.2.14:8080/>
- 也可在笔记本直接双击本地 `web/console.html`，在页面里填服务地址 `http://10.10.2.14:8080` 与令牌 `piper`

---

## 5. 笔记本控制台：默认单步调试

页面读取 `/api/flow/plan` 后显示 13 步序列；服务端 `FlowState.step_mode` 默认 `true`，即**每步执行前暂停**。

推荐操作顺序：

1. 点「两臂使能」（或流程第 1 步自动使能）
2. 在「起始步」填编号，点「从该步单步跑」；也可按 `9 → Enter`
3. 暂停时横幅显示**下一步编号与标题**，序列里该步标为「待放行」
4. 需要微调时直接用数字键盘点动，或在参数面板改值后点「应用全部微调」
5. 按 `n`、`Enter` 或点「放行本步」执行当前步，随后自动在下一步前暂停
6. `0` 为急停（立即失能掉力，注意姿态下垂）

数字键盘：

| 键 | 功能 | 键 | 功能 |
| --- | --- | --- | --- |
| `/` `*` | 切换设备 a1 / a2 / g / h | `1`–`6` | 选轴（臂 J1–J6、手 f1–r、夹爪行程） |
| `-` `+` | 点动 ∓/± 当前步长 | `.` | 步长循环 0.1→1→5→10（夹爪 1→5→10→20 mm） |
| `7` | 状态一行 | `8` | 回基准位 |
| `9` | 跑流程 / 查看确认条 | `Enter` | 暂停时放行本步，否则查看点位 |
| `0` | 急停 / 确认态取消 | `Esc` `q` `NumLock` | 安全收工（两臂回零 → 夹爪 50mm → 灵巧手回零 → 失能） |

故障模式下键位自动变为 `+` 清错重试、`-` 跳过本步、`0` 急停。

---

## 6. 13 步套袋流程

| 步 | 动作 |
| --- | --- |
| 1 | 两臂同时上使能 |
| 2 | 臂1 回 0 位（先回臂1，不动夹爪） |
| 3 | 臂2 回 0 位（臂1 到位后才动臂2，避免碰撞） |
| 4 | 夹爪张到 50.0 mm |
| 5 | 灵巧手清错 + 回初始位 |
| 6 | 臂2 去工作坐标 |
| 7 | 灵巧手占位序列（指1/指2·3/旋转分步到位） |
| 8 | 臂1 去工作坐标 |
| 9 | 夹爪夹紧到 0.0 mm |
| 10 | 夹紧后保持（`hold` 默认 0s） |
| 11 | 灵巧手回零 + 夹爪复位到 50.0 mm |
| 12 | 臂1 回 0 位 |
| 13 | 臂2 回 0 位 |

工作坐标来自 `cli/arm/workspace.json`，可被页面参数面板临时覆盖：

| 设备 | 六轴目标（度） |
| --- | --- |
| 臂1 | `[-90.0, 0.0, -25.0, 30.0, 2.5, -0.5]` |
| 臂2 | `[0.0, 0.0, -45.0, 60.0, 10.0, -90.0]` |

### 默认流程参数

| 参数 | 默认值 | 作用 |
| --- | --- | --- |
| `open` / `clamp` | `50.0` / `0.0` mm | 夹爪张开 / 夹紧行程 |
| `hold` | `0.0` s | 夹紧后保持，已去掉空等 |
| `f1` / `a` / `b` / `rot` | `30.0` / `40.0` / `40.0` / `40.0`° | 灵巧手占位角度 |
| `hand_speed` | `150` | `move_finger` 速度参数；`0` 为不限速，易超调 |
| `hand_max_step` | `10.0`° | 大角度拆成 ≤10° 分步下发 |
| `home.f1/f2/f3/r` | `2.0 / 0.0 / 0.0 / 20.0`° | 灵巧手回零目标 |

流程状态里的 `elapsed` 只累计动作耗时，**不包含单步暂停时的人工等待**。

### 实机调校结论

- 灵巧手 SDK 的 `JIM_SETTLE`、`JIM_CMD_GAP` 不能随意压到 0；曾导致第 5/7/11 步回零失败。
- 手指速度参数传 `0` 会超调；改为固定中速 `150`，并把大角度拆成 10° 分步后，三指往返测试无错误码、跟随误差约 1°。
- 夹爪底层到位等待偶尔超时，但实测行程已到目标；流程里增加「实测行程复核」，误差 ≤1.5 mm 即判成功。
- 当前完整 13 步已实机单步跑通，动作耗时约 45s（不含人工暂停）。

---

## 7. 参数微调面板

页面「流程微调」区包含：

- 两臂各 6 个关节角度输入框（`arm1` / `arm2`）
- 夹爪：张开 mm、夹紧 mm、保持 s
- 灵巧手：f1°、指23°、指23二段°、旋转°、手速、分步°
- 灵巧手回零：f1 / f2 / f3 / r

点「应用全部微调」会调用 `/api/flow/target` 与 `/api/flow/param`；点「恢复点位」调用 `/api/flow/reset_target` 与 `/api/flow/reset_param`，回到 `workspace.json` 与默认参数。临时覆盖只保存在服务端内存，重启服务后失效。

---

## 8. 主要 HTTP API

所有 `/api/*` 请求需带 `X-Auth-Token: piper`（静态页面 `/`、`/console.html` 不需要）。

| 方法 | 路径 | 说明 |
| --- | --- | --- |
| GET | `/api/health` `/api/limits` `/api/status` | 健康检查、限位参数、两臂/夹爪实时状态 |
| GET | `/api/flow/status` `/api/flow/plan` | 流程状态与计划（标题、参数、工作坐标、单步开关） |
| GET | `/api/hand/status` | 灵巧手四关节角度、错误码、电流 |
| POST | `/api/enable` `/api/disable` `/api/zero` `/api/estop` | 使能、失能、回零、急停 |
| POST | `/api/joint` `/api/jog_start` `/api/jog_stop` `/api/jog` | 绝对角度、连续点动、单拍点动 |
| POST | `/api/gripper` | 夹爪行程控制 |
| POST | `/api/hand/jog` `/api/hand/move` `/api/hand/home` `/api/hand/clear` `/api/hand/enable` `/api/hand/disable` `/api/hand/reset` | 灵巧手控制 |
| POST | `/api/flow/start` `retry` `skip` `stop` | 启动、重试、跳过、急停 |
| POST | `/api/flow/mode` `next` | 单步模式开关、放行当前步 |
| POST | `/api/flow/target` `param` `reset_target` `reset_param` | 微调与恢复 |

---

## 9. 命令行工具与迁移包

```bash
# 开发机远程执行板端命令
RDK_PWD=<密码> python rdk_ssh.py "uname -a"
# SFTP 上传/下载（凭据不落盘）
RDK_PWD=<密码> python rdk_put.py web/server.py /root/piper_test/web/server.py
RDK_PWD=<密码> python rdk_sftp.py ./backup /root/piper_test/web/server.py
# 板端 TUI 极简控制台（8 步流程，点位在 cli/arm/flow.json）
cd /root/piper_test && rdk_x5/.venv/bin/python cli/arm/piper_console.py
# 本地无硬件自测
python cli/arm/piper_console.py --sim --plain --keys '9|~'
```

常用校验：

```bash
python -m py_compile web/server.py cli/arm/*.py rdk_x5/*.py
python rdk_x5/migrate.py --check
python web/server.py --demo --port 8080
```

> 注意：`migrate.py --check` 当前机械臂侧 4 条规则通过，但 `cli/hand/control_fingers.py` 已改动，hand 侧规则失配。Web 控制台不依赖该生成器；若需重新生成 `rdk_x5/` 迁移版，先同步 `rdk_x5/migrate.py` 里的 hand 规则。

[`rdk_x5/README.md`](rdk_x5/README.md) 是早期 `jim-hand` 分支的迁移记录（USB 拓扑、aarch64 动态库、udev 规则仍有参考价值），其中「未验证运动指令」等状态描述早于当前 Web 控制台实机联调，阅读时以本文和 `web/server.py` 为准。

---

## 10. 依赖

- Python 3.10+（板端 `/root/piper_test/rdk_x5/.venv`）
- `python-can==4.6.1`、`typing_extensions`
- `paramiko`（开发机 SSH/SFTP 工具）
- `piper_sdk` 源码（板端 `sdk/piper_sdk` / 兼容软链 `piper_sdk`）
- 灵巧手官方 `dexhand_sdk_python` + `dexhand_sdk_cpp` 的 aarch64 动态库、`libusb`
- `can-utils`、`iproute2`、`ethtool`、`usbutils`、`v4l-utils`（板端部署脚本安装）

详见 [`requirements.txt`](requirements.txt)。注意 `sdk/dexrobot/` 等大体积第三方目录被 `.gitignore` 排除，不在 git 里，需要单独部署到板端。

---

## 11. 安全约定

- 机械臂**无自动避障与感应传感器**，动作前确认周围空旷、支架稳固、24V 供电正常、在视距内操作。
- `0` 急停会立即失能掉力，伸展姿态会下垂；确认下方无人员与物品。
- 上使能后关节带电保持位置；异常时立即急停，勿擅自处理。
- 每次动手前重新核对 `can_arm1` / `can_arm2` 与两台机械臂的对应关系，不沿用漂移接口名。
- 一次只开一个控制台页面；服务端串行执行运动指令，多页面会互相打断连续点动。
- 灵巧手指1 机械零位约 2°；不要用不限速 `hand_speed=0` 做大角度动作。
- 最大载重 1.5 kg，工作温度 -20℃~50℃，默认防护等级 IP22。

---

## 12. 文档索引

| 文档 | 内容 |
| --- | --- |
| [`README.en.md`](README.en.md) | 英文版项目框架说明 |
| [`rdk_x5/README.md`](rdk_x5/README.md) | 早期 RDK X5 迁移记录、依赖与 aarch64 库排错 |
| [`rdk_x5/USB-CAN绑定说明.md`](rdk_x5/USB-CAN绑定说明.md) | USB 拓扑、按 SN 固定命名、udev 规则全文 |
| [`docs/PiPER-X产品手册.md`](docs/PiPER-X产品手册.md) | PiPER-X 产品手册全文与本地化配图 |
| [`docs/dexhand/DexHand021S_SDK_代码索引.md`](docs/dexhand/DexHand021S_SDK_代码索引.md) | 灵巧手 Python SDK 接口索引 |
| [`requirements.txt`](requirements.txt) | 依赖清单与离线安装说明 |
