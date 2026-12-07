# 葡萄双臂套袋机器人 · DDC 2026 地瓜机器人黑客松

> 把「定位 / 套袋 / 压实」这类重复、易疲劳、依赖农艺经验的动作，变成可复现、可单步调试、可追溯的自动化流程。

本仓库是 **DDC 2026 黑客松参赛项目**的公开仓库：早期框架说明与过程留痕（赛前夹爪 + 压头方案）保留在 `docs/`，当前真机代码、部署脚本与 Web 控制台已上传。

> 当前真机方案已不是框架版里的「慧灵夹爪 + EL05 压头」，而是 **RDK X5 + 两台 AgileX PiPER-X 机械臂 + DexHand021 S 三指灵巧手 + 掌心 UVC 相机**。本 README 按现场实机实现补齐了架构、复现方法、现场新增与测试结果；需要队员名单核对的条目标注为「待确认」。

---

## 0. 原初愿景、架构余量与潜力（重点）

> 海报原初命题：`robofarmer` · **具身智能走入果园作业 / Embodied AI in the Orchard** · **让 AI 在农业触手可得 / AI Within Reach for Every Grower**。
>
> 背景数据：我国年用果袋超 **1000 万只**，连起来可绕上海外环 20 圈，目前仍全部靠手工；果园机器人最难的是**手部动作**（`10M+ bags a year, all by hand; Hardest part: the gripper.`）。

黑客松现场受时间限制，本仓库先交付了「可运行、可单步调试、可追溯」的执行与编排底座：**固定 13 步流程 + 双机械臂 / 夹爪 / 灵巧三指 + Web 控制台**。但系统架构从一开始就按原初目标**留余量**，不把视觉、触觉、示范学习与强化学习写死在控制循环里，后续可以在不推翻现有安全机制的前提下升级为具身智能系统。

### 0.1 海报里的两条末端路线，当前已具备硬件底座

| 原初末端 | 海报动作语义 | 当前仓库对应 |
| --- | --- | --- |
| 松灵机械臂 + 夹爪 | `grip → bag → release`，夹持果袋、套袋释放 | 臂1 自带夹爪，流程第 4/9/11 步控制张开/夹紧 |
| 松灵机械臂 + 灵巧智能 3 指 | `pinch → align → bag`，捏取理袋、套袋 | DexHand021 S，流程第 5/7/11 步；`hand_speed=150` + 10° 分步抑制超调 |

三种视觉尺度已在海报中标为 `作业近景 CLOSE-UP / 作业远景 WIDE VIEW / 作业目标 TARGET`；当前掌心 UVC 相机链路已打通，但 **13 步流程尚未调用**，这正是留给视觉决策层的第一个接口位。

### 0.2 VTA 技术路线与当前架构的对应关系

| VTA 阶段 | 海报定义 | 当前已具备的余量 | 下一步 |
| --- | --- | --- | --- |
| **01 一遍复现 ONE-SHOT** | 一遍示范即可复现整套动作 / `One demo → full motion replay` | 单步流程、逐步计时、`FLOW_PARAMS` / `FLOW_TARGETS` 热更新、工作坐标 JSON | 把一次人工示教记录为 `trajectory.json`，由流程引擎回放 |
| **02 视触分工 V+T SPLIT** | 视觉用于学习，触觉驱动动作 / `Vision learns task; touch executes` | `/dev/video*` 相机链路、夹爪 `effort`、灵巧手 `cur` / `err`、状态快照 | 视觉服务输出目标位姿；力/电流反馈做局部修正 |
| **03 样本自优化 RL SAMPLE** | 每次动作独立成 RL 样本，自动调优 / `Auto-tune on every RL sample` | `FlowState.snapshot()` 已记录每步 `idx / result / cost / detail` | 补充 state/action/reward/next_state，自动调 `FLOW_PARAMS` 与点位 |

### 0.3 为什么这个项目有潜力

- **真实需求足够大**：千万级果袋用量、全手工、难点集中在末端手部动作；一旦跑通，单穗套袋节拍与成功率都可直接量化。
- **硬件组合已覆盖关键难点**：夹爪负责持袋释放，三指手负责捏取理袋，两臂分工避免单臂换工具；这正是海报两条末端路线的合体。
- **底座可演进，不是一次性 demo**：全局运动锁、急停、双 CAN 固定命名、单步暂停、参数热更新都是长期可复用的安全与调试机制。
- **数据飞轮可建立**：每一步的角度、行程、电流、错误码、耗时都已可读；加视觉与触觉后即可形成「示范 → 回放 → 评估 → 自优化」闭环。
- **低成本边缘部署**：RDK X5 + 标准库 HTTP 服务即可跑执行层，视觉/RL 可放在旁路进程或上位机，不必把模型塞进实时控制回路。
- **产品化入口清晰**：海报指向 `www.wisseed.cn` 与小程序 `Hfseed`；后续可以把作业近景/远景/目标、主视觉占位图（`HERO VISUAL 488 × 325 · PLACEHOLDER`）、演示视频与遥测面板接到同一套流程状态上。

> 说明：本节是**原初构想与展望**，不是已实现功能清单。当前实现状态以第 3、6、10、13 节为准；架构预留点见 3.4，分阶段路线见第 13 节。

---

## 1. 项目简介

**一句话**：一套笔记本浏览器控制的双臂套袋系统，由板端 `web/server.py` 把数字键盘指令翻译成机械臂、夹爪与灵巧手动作，并把一次套袋固化为可急停、可逐步放行的 13 步流程。

- 任务：葡萄果穗套袋（双臂就位 → 灵巧手占位 → 夹爪夹紧 → 复位）
- 执行机构：两台 AgileX PiPER-X 六轴臂（臂1 自带夹爪）+ DexHand021 S 三指灵巧手
- 控制端：RDK X5（Ubuntu 22.04 / aarch64）+ `/root/piper_test/rdk_x5/.venv`
- 操作端：笔记本浏览器 `web/console.html`，HTTP API 带 `X-Auth-Token`
- 决策端：当前未接入视觉识别；UVC 相机已接入板端但 13 步流程不调用
- 交付形态：极简数字键盘 Web 控制台 + CLI 控制台 + 板端部署包 + 过程文档

---

## 2. 应用场景

葡萄套袋作业目前高度依赖人工，三个现实痛点：

1. **重复度高、强度大**：单穗套袋是高频重复动作，长期作业易疲劳，效率与质量随疲劳下降。
2. **质量口径难统一**：双臂到位角度、灵巧手占位与夹爪行程需要反复微调，人工执行差异大。
3. **过程不可追溯**：出了问题只能看结果，无法逐步回放角度、错误码与动作耗时。

本项目把动作工程化：13 步流程每步执行前暂停，允许点动微调并即时修改两臂目标、夹爪行程和灵巧手参数；流程状态记录每步结果、耗时与故障原因。

**适用边界**：本仓库聚焦执行与编排侧（双臂协同、灵巧手分步、流程单步调试、故障处理）。视觉识别与农艺决策尚未接入当前流程。

---

## 3. 系统方案架构

### 3.1 硬件拓扑

```text
笔记本浏览器  web/console.html
      │  HTTP / JSON（X-Auth-Token）
      ▼
RDK X5: web/server.py（Python 标准库 HTTP 服务）
      │
      ├── piper_sdk + python-can ──► can_arm1 ──► 臂1（六轴 + 夹爪）
      │                         └─► can_arm2 ──► 臂2（六轴）
      │
      ├── dexhand_sdk_python ──► libdexhand.so + libusb
      │                         └─► ZLG USBCANFD-100U-mini ──► DexHand021 S
      │
      └── /dev/video*（UVC 相机，当前流程未使用）
```

- 两路机械臂走 SocketCAN，接口名按 USB 序列号固定为 `can_arm1` / `can_arm2`，1 Mbps、sample-point 0.750。
- 灵巧手走厂商私有 USB 链路，不产生 `canX` 接口；`can0` 是板载 SPI CAN，与本项目无关。
- 掌心相机走 V4L2，是第三条独立链路。

### 3.2 软件分层

| 层 | 文件 | 职责 |
| --- | --- | --- |
| 操作层 | `web/console.html`、`web/index.html` | 数字键盘控制台、13 步序列、参数微调面板、状态与日志 |
| HTTP 层 | `web/server.py` | API、全局运动锁、单步流程状态机、夹爪到位复核、参数覆盖 |
| 机械臂层 | `cli/arm/test_enable_toggle.py`、`arm_console.py`、`dual_arm_flow.py` | `piper_sdk` 封装、使能/关节/夹爪/灵巧手业务函数 |
| 板端迁移 | `rdk_x5/deploy.sh`、`migrate.py`、udev 规则 | Linux 部署、双 CAN 固定命名、灵巧手 SDK 环境 |
| 命令行 | `cli/arm/piper_console.py` | 数字键盘 TUI（8 步流程，点位在 `cli/arm/flow.json`） |
| 远程工具 | `rdk_ssh.py`、`rdk_put.py`、`rdk_sftp.py` | 开发机到板端的命令/文件传输，密码从 `RDK_PWD` 读取 |
| 文档 | `README.md`、`docs/`、`rdk_x5/*.md` | 框架说明、产品手册、过程留痕、USB 绑定与排障记录 |

`web/server.py` 复用板端 `cli/test_enable_toggle.py`、`cli/arm/arm_console.py`、`cli/arm/dual_arm_flow.py`，因此板端必须保留完整 `cli/` 目录。Web 层只用标准库，运动层依赖 `python-can`、`piper_sdk` 与灵巧手 aarch64 SDK。

### 3.3 关键工程约定

1. **运动指令串行化**：所有动作在服务端全局锁内执行；一次只驱动当前设备，多开页面会互相打断连续点动。
2. **急停是复合动作**：`0` 会停止连续点动、夹爪力矩清零、两臂立即失能；伸展姿态会掉力下垂。
3. **双 CAN 固定命名**：只认 `can_arm1` / `can_arm2`，不跑官方 `can_activate.sh` / `can_config.sh`，避免接口漂移动错臂。
4. **灵巧手分步 + 限速**：`hand_speed=150`、`hand_max_step=10°`，大角度拆成小步；速度传 `0` 会超调，SDK 到位等待也不能压缩过头。
5. **夹爪实测复核**：底层 8s 等待超时后，若实测行程与目标误差 ≤1.5 mm 仍判成功。
6. **单步默认开启**：`FlowState.step_mode` 默认 `true`，每步执行前暂停；`elapsed` 只统计动作耗时，不含人工等待。

### 3.4 架构余量：为 VTA 路线预留的插拔点

当前代码是「执行底座」，不是终态具身智能系统。以下边界刻意保持松耦合，方便后续接入 ONE-SHOT / V+T SPLIT / RL SAMPLE，而不用重写安全机制：

| 预留点 | 现在的实现 | 可演进方向 |
| --- | --- | --- |
| **流程定义** | `FLOW_TITLES` + `flow_step(idx)` 的 13 步表 | 改成数据驱动的 Action Graph / `trajectory.json`，可插入感知、触觉、等待、重试节点 |
| **策略注入** | `/api/flow/param`、`/api/flow/target`，`FLOW_PARAMS` / `FLOW_TARGETS` 内存覆盖 | 视觉或 RL 策略直接输出目标角度、夹爪行程、手速与分步大小 |
| **观测与样本** | `/api/status` 返回六轴角度、使能、夹爪 `effort`、手 `cur` / `err`；`FlowState.snapshot()` 返回逐步 `result / cost / detail` | 追加图像帧、触觉帧、reward、state/action/next_state，形成每次动作独立 RL 样本 |
| **设备抽象** | `arm1` / `arm2` / `hand` 三类设备键，SDK 调用集中在 `web/server.py` 与 `cli/` | 增加相机、力/触觉传感器、第三末端或移动底盘，不改浏览器键位与急停语义 |
| **服务边界** | 浏览器只依赖 HTTP JSON + `X-Auth-Token`，不接触厂商 SDK 类型 | 视觉服务、触觉服务、策略服务作为独立进程旁路接入，避免把模型塞进实时控制回路 |
| **人在环调试** | 默认单步暂停、`n` / `Enter` 放行、暂停时可点动与改参数 | 直接作为一遍示范采集器：记录人工微调后的逐步轨迹并回放 |
| **不可让渡的边界** | 全局锁、急停失能、双 CAN 固定命名、夹爪行程复核、灵巧手限速分步 | 无论上层是脚本、视觉还是 RL，动作下发仍必须经过这些安全检查 |

因此，后续新增能力应优先表现为「新的观测输入 + 新的参数/轨迹输出」，而不是把视觉模型或 RL 训练写进 `flow_step()` 内部。

---

## 4. 硬件连接

| 设备 | 关键参数 | 板端入口 |
| --- | --- | --- |
| 第一臂 candleLight SN `004B0042…` | `1d50:606f`，SocketCAN 1 Mbps | `can_arm1` |
| 第二臂 candleLight SN `004B003F…` | `1d50:606f`，SocketCAN 1 Mbps | `can_arm2` |
| DexHand021 S + ZLG USBCANFD-100U-mini | `3068:0009`，厂商私有 USB 协议 | libusb / `libdexhand.so` |
| 掌心 UVC 相机 | `1e45:8022` | `/dev/video*` |

- udev 规则：`rdk_x5/99-piper-can.rules`（按序列号绑定两臂）、`rdk_x5/99-dexrobot-libusb.rules`（ZLG 权限）。
- 完整 USB 口映射、漂移时间线与排错见 [`rdk_x5/USB-CAN绑定说明.md`](rdk_x5/USB-CAN绑定说明.md)。
- 早期框架版的夹爪/电机线束与故障码见 [`docs/gripper-motor-link-manual.md`](docs/gripper-motor-link-manual.md)，仅供赛前过程留痕参考，不是当前真机链路。
- 板子重新上电后 `can_arm1/2` 会变成 DOWN，Web 服务也会消失，必须按第 6 节恢复。

---

## 5. 依赖与复现

### 5.1 环境

- 板端：RDK X5 / RDK OS 3.5.0 / Ubuntu 22.04 / aarch64 / Python 3.10+
- 开发机：Windows + Python 3.11（SSH 工具、语法检查、无硬件 demo）
- Python 依赖：`python-can==4.6.1`、`typing_extensions`、`paramiko`；详见 [`requirements.txt`](requirements.txt)
- 系统包：`can-utils`、`iproute2`、`ethtool`、`usbutils`、`v4l-utils`、`libusb`

### 5.2 外部工程依赖（本仓库不收录厂商源码）

- `piper_sdk` 源码与 `dexhand_sdk_python` / `dexhand_sdk_cpp` aarch64 动态库体积大或有授权限制，通过 `sdk/` 单独部署到板端 `/root/piper_test/`，不在 git 中。
- `sdk/dexrobot/`、`sdk/_packages/`、`sdk/hand/`、日志与 `tmp/` 均已 gitignore。
- 板端目录根为 `/root/piper_test/`（本次实机 `root@10.10.2.14`），`rdk_x5/.venv` 位置不可移动。

### 5.3 硬件链路自检

```bash
# 开发机
RDK_PWD=<密码> python rdk_ssh.py "ip -br link show type can | grep arm; ss -tln | grep 8080"
# 板端
./rdk_x5/deploy.sh check
candump can_arm1        # 应看到 0x2A1~0x2A8 反馈帧
lsusb -d 3068:0009      # ZLG 盒
```

---

## 6. 运行方法

### 6.1 板子重新上电后恢复

```bash
cd dpg-hackson
RDK_PWD=<密码> python rdk_ssh.py "for c in can_arm1 can_arm2; do ip link set \$c down; ip link set \$c type can bitrate 1000000 sample-point 0.750 restart-ms 100; ip link set \$c txqueuelen 1000; ip link set \$c up; done"
RDK_PWD=<密码> python rdk_ssh.py "cd /root/piper_test && setsid rdk_x5/.venv/bin/python web/server.py --host 0.0.0.0 --port 8080 --token piper >log/web_server.log 2>&1 < /dev/null &"
```

第二条命令可能因 SSH 通道未释放显示本地超时，服务已由 `setsid` 脱离会话；用 `RDK_PWD=<密码> python rdk_ssh.py "pgrep -af web/server.py; ss -tln | grep 8080"` 确认。

### 6.2 启动 Web 服务

```bash
# 板端
cd /root/piper_test
rdk_x5/.venv/bin/python web/server.py --host 0.0.0.0 --port 8080 --token piper

# 开发机无硬件自检
python web/server.py --demo --port 8080
```

浏览器打开：

```text
http://10.10.2.14:8080/console.html?token=piper&auto=1
```

也可双击本地 `web/console.html`，在页面里填 `http://10.10.2.14:8080` 与令牌 `piper`。

### 6.3 单步调试 13 步流程

1. 点「两臂使能」（或由流程第 1 步自动使能）。
2. 在「起始步」填编号，点「从该步单步跑」；也可按 `9 → Enter`。
3. 暂停时横幅显示下一步编号与标题，序列里该步标为「待放行」。
4. 用 `/` `*` 切设备、`1`–`6` 选轴、`-` / `+` 点动，或在面板改两臂目标、夹爪、灵巧手参数后点「应用全部微调」。
5. 按 `n` / `Enter` 或点「放行本步」；随后自动在下一步前暂停。
6. `0` 急停，故障态 `+` 重试 / `-` 跳过，`Esc` / `q` 安全收工。

### 6.4 其他命令

```bash
# 开发机语法检查
python -m py_compile web/server.py cli/arm/*.py rdk_x5/*.py
# 迁移生成器校验（当前 hand 侧规则需同步，见第 13 节）
python rdk_x5/migrate.py --check
# 板端 TUI 控制台（8 步流程）
cd /root/piper_test && rdk_x5/.venv/bin/python cli/arm/piper_console.py
# 本地无硬件模拟
python cli/arm/piper_console.py --sim --plain --keys '9|~'
```

---

## 7. 已有基础（赛前已完成的工程底座）

- **框架与过程留痕**：仓库保留了早期「电动夹爪 + EL05 压头」方案的目录骨架、工程手册、2026-10-17~10-21 排障记录与曲线截图；这些是赛前工程底座，不是当前真机执行链路。
- **双臂硬件底座**：按 USB 序列号固定 `can_arm1` / `can_arm2`，避免历史上 `can1/can2` 漂移导致动错臂；ZLG 盒与 UVC 相机链路已打通。
- **板端迁移包**：`rdk_x5/deploy.sh`、`migrate.py`、udev 规则、aarch64 灵巧手 SDK 排错与 `LD_LIBRARY_PATH` 处理已沉淀。
- **动作编排**：当前 13 步流程、两臂工作坐标 `cli/arm/workspace.json`、8 步 TUI 流程 `cli/arm/flow.json`、单步暂停与参数覆盖均已实现。
- **安全与可观测**：急停失能、串行运动、流程逐步计时、错误码/电流/角度反馈、夹爪实测复核。

---

## 8. DDC 现场新增

- **视觉接入**：当前未接入识别模型；掌心 UVC 相机已在板端枚举为 `/dev/video*`，13 步流程不调用，避免把未验证的能力写成已完成。
- **双臂 / 多执行协同的现场打通**：RDK X5 上同时驱动两台 PiPER-X、臂1 夹爪与 DexHand021 S；双 SocketCAN + 厂商 USB 链路并行，流程按「臂1 回零 → 臂2 回零 → 夹爪张开 → 手回零 → 臂2 就位 → 手占位 → 臂1 就位 → 夹紧 → 复位」顺序串行执行。
- **端到端作业闭环**：13 步流程已实机完整跑通，动作耗时约 45s（不含单步暂停）；实机记录见第 10.2 节。视觉到套袋的全自动闭环尚未打通。
- **现场遇到并解决的问题**：灵巧手快速回零因压缩 SDK 等待而失败 → 恢复必要时序并加 10° 分步；手指不限速导致超调 → 固定 `hand_speed=150`；夹爪到位等待误判 → 增加实测行程复核；板子上下电后 CAN/服务丢失 → 固化恢复命令；流程难以微调 → 默认单步 + 参数面板。
- **现场演示脚本**：确认周围空旷 → 恢复 CAN 与服务 → 打开 `console.html` → 两臂使能 → 从起始步单步跑 → 每步用 `n` / `Enter` 放行 → 异常按 `0` 急停 → 结束按 `q` 安全收工。

---

## 9. 成员贡献

> 队员姓名须与平台提交名单一致；以下依据仓库提交记录与模块归属整理，待团队最终核对。

| 成员 | 负责模块 | 具体产出（仓库路径 / 提交记录） |
| --- | --- | --- |
| JIM（提交记录） | Web 服务、流程联调、文档 | `web/`、`cli/arm/`、`README.md`、`README.en.md` |
| 待确认 | 机械臂 / CAN 部署 | `rdk_x5/`、`rdk_x5/USB-CAN绑定说明.md` |
| 待确认 | 灵巧手 SDK / 现场调试 | `cli/hand/`、`docs/dexhand/` |

---

## 10. 测试结果

### 10.1 离线自检

当前真机仓库没有早期框架版的 `selftest.py`；可用的无硬件检查为：

```bash
python -m py_compile web/server.py cli/arm/*.py rdk_x5/*.py
python web/server.py --demo --port 8080
python cli/arm/piper_console.py --sim --plain --keys '9|~'
```

- `web/server.py` 与 `web/console.html` 内嵌 JS 均通过语法检查。
- `/api/health`、`/api/flow/plan`、`/api/flow/status`、`/api/status` 在真机服务上验证通过。
- 早期框架版 106 项离线断言属于赛前工程记录，保留在 `docs/过程留痕/`，不作为当前代码的自检结果。

### 10.2 实机测试

| 指标 | 结果 | 备注 |
| --- | --- | --- |
| 三指独立往返测试 | 18 次 ±10° 点动全程 `err=0x00` | 固定手速 150，跟随误差约 1°；f1 停在 10° 是 2° 下限保护 |
| 13 步流程 | `mode=done`，13/13 步 `ok` | 单步放行执行；最后 4 步也单独复跑通过 |
| 动作耗时 | 约 45s 全流程 / 9.8s（第 10–13 步） | 只统计动作，不含人工暂停 |
| 第 4 / 9 / 11 步夹爪 | 通过 | 实测行程复核生效，第 4 步从 9.6s 超时误判降到 0.1s |
| 两臂通信 | `comm_fault` 全 false | `can_arm1` / `can_arm2` 均 UP、ERROR-ACTIVE |
| 结束状态 | 两臂回零，灵巧手 `err=0` | 流程收尾会清一次手错误缓存 |
| 单穗套袋成功率 | 未统计 | 尚未做连续 N 穗稳定性试验 |
| 视觉闭环 | 未验证 | 当前流程不依赖相机 |

---

## 11. 过程留痕索引

`docs/过程留痕/` 保留赛前真实排障记录（现象 → 假设 → 验证 → 结论）：

- 2026-10-17 夹爪开合排查
- 2026-10-18 压实方案与验证 / 电机压不下去排查
- 2026-10-20 分段压实试跑工具、夹爪掉线、批处理编码、故障位图与 VBUS、旋转负角度、反馈丢失误报
- 2026-10-21 推送到 Gitee 成功路径

现场新增记录：

- [`docs/hand_finger1_stall_diagnosis_20261207.md`](docs/hand_finger1_stall_diagnosis_20261207.md)：手指1 堵转与电流诊断
- [`rdk_x5/README.md`](rdk_x5/README.md)：早期 RDK X5 迁移、aarch64 动态库与 soname 排错
- [`rdk_x5/USB-CAN绑定说明.md`](rdk_x5/USB-CAN绑定说明.md)：双 CAN 按序列号绑定
- 本 README 第 8 / 10 节：现场调校结论与实机测试结果

配套曲线与截图见 `docs/过程留痕/images/`；厂商手册等有版权的参考资料不入库。

---

## 12. 目录结构

```text
ddc2026-dual-arm-grape-bagging/
├── README.md                  # 本文件（比赛项目说明 + 真机实现）
├── README.en.md               # 英文版框架说明
├── LICENSE                    # MIT
├── requirements.txt           # 运行依赖
├── .gitignore                 # 排除 SDK / 日志 / 模型 / 凭据
├── web/
│   ├── server.py              # HTTP API + 13 步流程 + 单步状态机
│   ├── console.html           # 极简数字键盘控制台（默认 UI）
│   └── index.html             # 完整控制面板
├── cli/
│   ├── arm/                   # 机械臂真源、workspace.json / flow.json、TUI 控制台
│   ├── hand/                  # 灵巧手命令行与套袋控制台
│   └── switch_arm_mode.py
├── rdk_x5/                    # 板端迁移包、deploy.sh、migrate.py、udev 规则
├── rdk_ssh.py / rdk_put.py / rdk_sftp.py
├── sdk/                       # 第三方 SDK（大目录 gitignore，单独部署）
├── docs/
│   ├── README.md / README.en.md
│   ├── gripper-motor-link-manual.md
│   ├── PiPER-X产品手册.md
│   ├── dexhand/
│   ├── 过程留痕/ + images/
│   └── archive/
├── link/ tools/ assets/       # 早期框架目录与占位说明
└── log/ tmp/                  # 运行产物（忽略）
```

---

## 13. 已知限制、展望与潜力

### 13.1 当前限制

- 视觉识别与农艺决策尚未接入；当前 13 步是固定点位流程，不是全自动视觉闭环。
- `sdk/dexrobot/` 等大体积第三方目录不入库，克隆仓库后不能「直接跑硬件」，需按 `rdk_x5/README.md` 单独部署 SDK。
- 服务端为单会话串行指令；多开页面会互相打断连续点动，未做鉴权以外的多机并发控制。
- 板子重新上下电后 CAN 与 Web 服务不会自动恢复，需执行第 6.1 节命令。
- `rdk_x5/migrate.py --check` 当前机械臂侧 4 条规则通过，但 `cli/hand/control_fingers.py` 已改动导致 hand 侧规则失配；Web 控制台不依赖该生成器，重新生成迁移版前需同步规则。

### 13.2 VTA 三阶段展望（对应第 0 节原初海报）

1. **ONE-SHOT 一遍复现**：先把单步暂停作为人在环示教器——记录一次人工微调后的六轴目标、夹爪行程、灵巧手角度、手速、分步与每步耗时，序列化成 `trajectory.json`；再由流程引擎一键回放。当前已具备单步、参数热更新与逐步日志，缺的是录制器与轨迹格式。
2. **V+T SPLIT 视触分工**：视觉侧按海报的 `CLOSE-UP / WIDE VIEW / TARGET` 三类视角组织数据，输出果穗/果袋目标与双臂工作位姿；触觉侧用夹爪 `effort`、灵巧手 `cur` / `err` 与到位误差驱动局部修正。当前相机与力/电流反馈链路已可读，但未接入模型。
3. **RL SAMPLE 样本自优化**：把 `FlowState.lines` 的每步结果扩展成 `(state, action, reward, next_state)`，每次动作独立成样本；策略自动调 `FLOW_PARAMS`、`hand_speed`、`hand_max_step` 与两臂工作坐标。当前已有 `result / cost / detail`，缺 reward 与自动调参闭环。

### 13.3 产品化潜力

- **从单穗到连续作业**：先验证连续 N 穗成功率与节拍，再把固定 13 步升级为「感知 → 选点 → 执行 → 评估 → 重试」的闭环动作图。
- **从套袋到果园多任务**：同一套双 CAN + 双末端 + 单步调试底座，可迁移到摘袋、疏果、巡检取样等同样依赖手部精细动作的任务。
- **从现场脚本到数据飞轮**：作业近景/远景/目标图像 + 逐步遥测 + 失败原因，可沉淀为示范数据集与 RL 样本库，形成「一遍示范 → 回放 → 评估 → 自优化」的迭代闭环。
- **从板端服务到农户可用产品**：RDK X5 负责确定性执行，视觉/学习放在旁路；上层接 `www.wisseed.cn` 与 `Hfseed` 小程序，用主视觉图、作业视频和遥测面板降低使用门槛，呼应「让 AI 在农业触手可得」。
- **从工程底座到可评审资产**：补上主视觉占位图（`HERO VISUAL 488 × 325`）、演示视频、连续成功率曲线与队员名单后，仓库即可同时呈现「已跑通的真机执行」与「可延展的具身智能路线」。

### 13.4 近期里程碑

1. 录制/回放一层示教轨迹，打通 ONE-SHOT 最小闭环。
2. 接入一路视觉目标检测，输出臂1/臂2 工作坐标，保留人工确认与急停。
3. 把每步遥测落盘为结构化样本，补 reward 与失败标签。
4. 做连续多穗稳定性试验，统计节拍、成功率与人工干预次数。
5. 补主视觉图、演示视频与开机自启，形成可展示的产品原型。

---

## 14. License

MIT License，详见 [`LICENSE`](LICENSE)。厂商 SDK、模型权重与有版权的参考资料不在本仓库授权范围内。

---

## 15. 提交前自检清单

- [x] 仓库为 Public，README 位于仓库根目录
- [x] 第 0 节「原初愿景、架构余量与潜力」、第 3.4 节「架构余量」、第 13 节「展望与潜力」已补齐
- [x] 第 8 节「现场新增」、第 10.2 节「实机测试」已按真机结果补齐
- [ ] 第 9 节「成员贡献」按平台提交名单最终核对
- [ ] 主视觉占位图、演示视频与连续多穗成功率曲线待补
- [x] 硬件链路、运行命令、API 与目录结构按当前代码更新
- [x] 敏感信息检查：密码只以 `<密码>` / `RDK_PWD` 占位，未写入仓库
- [x] `.gitignore` 已排除厂商 SDK、日志、模型权重、凭据与工作区数据
- [x] GitHub 仓库链接与相对文档链接已检查
- [ ] 附件与队员名单在首次正式提交前最后核对
