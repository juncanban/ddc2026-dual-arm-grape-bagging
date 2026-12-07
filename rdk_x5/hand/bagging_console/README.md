# 水果套袋 · 单手调试控制台

综合 `dexhand_palm_cam_test` 的两个脚本，做成一个网页控制台，模拟/调试**水果套袋**单手动作：

| 来源 | 综合进来的是什么 |
|---|---|
| `hand_web.py` | DexHand021S 三指手 CAN 控制：四自由度实时状态、手动滑条、动作序列设计/重放 |
| `live_preview.py` | 掌心相机（UVC 独立 USB）：预热/重试/断线重连，改为网页 MJPEG 实时画面 |
| 葡萄套袋视频分析（P2~P6 相位） | 预置「套袋动作阶段」参数表：单步执行 / 自动连跑 / 在线编辑保存 |

## 套袋动作阶段（可在网页上改，存 phases.json）

| 阶段 | 手指1 | 手指2 | 手指3 | 旋转关节 | 说明 |
|---|---|---|---|---|---|
| P1 张口准备 | 2° | 0° | 0° | 20° | 张手等待袋口 |
| P2 夹住袋口 | 18° | 24° | 24° | 20° | 轻屈夹袋口边（防破袋轻夹） |
| P3 收拢聚口 | 50° | 58° | 58° | 20° | 聚拢束口 |
| P4 捻转封口 | 50° | 58° | 58° | 85° | 保持收拢 + 旋转拧袋口（模拟拧扎丝） |
| P5 松开撤离 | 2° | 0° | 0° | 20° | 张手撤离 |

> 默认值只是起点，**务必在真机上小角度逐段验证**后再加大；网页上每格都能改，
> 「载入滑条 → 微调 → 写回所选阶段」是最常用的调参路径。
> 执行时只下发与当前实际角度差 >0.5° 的关节；堵转自动清错并等 3 s。

## 两种手动模式

| 模式 | 用法 |
|---|---|
| 按钮（默认） | 拖滑条 → 点「立即执行」，带到位等待 |
| **实时生效模式**（勾选） | 拖动滑杆立即下发，约 120ms 节流、跳过到位等待；阶段/序列执行中自动暂停下发 |

## 回放时记录电流 CSV

勾选「记录电流CSV」再点重放：记录器以 **10Hz** 采样四关节的
角度/电流/速度 + 当前序列步号，重放结束（含停止/急停）自动保存到
`records/cur_<序列名>_<时间戳>.csv`（utf-8-sig，Excel 直接打开）。
用途：对比不同步间隔/角度下的电流冲击（堵转前兆、到达冲击），分析动作平顺性。

> 注：手指电流静止时常读 0（该手已知特性），**运动瞬间的电流尖峰 + 速度**才是有效特征。

## 运行

```bash
cd bagging_console
python3 bagging_console.py                 # 连真实手 + 相机（默认端口 5001）
python3 bagging_console.py --no-hand       # 手用模拟数据（无 CAN 盒也能看界面）
python3 bagging_console.py --no-cam        # 不开相机
python3 bagging_console.py --list-cam      # 枚举相机索引
python3 bagging_console.py --cam-index 2   # 换相机索引（本机 0/2 都是 640x480，掌心相机二选一）
python3 bagging_console.py --adapter mini  # CAN 盒型号：mini / 200u / lys
```

板端启动后浏览器打开 http://&lt;X5_IP&gt;:5001（迁移版默认 --host 0.0.0.0）

> **RDK X5 注意**：① CAN 盒型号用 `--adapter mini`（ZLG USBCANFD-100U-mini，USB 1-1.1）；② 相机走 V4L2，`--cam-backend any` / `--list-cam` 枚举 `/dev/video*`；③ 灵巧手 SDK 放 `~/piper_test/sdk/dexrobot/`，部署前先跑 `./rdk_x5/deploy.sh hand-setup`（写 udev 权限 + 覆盖完整版 aarch64 库 + 装 flask/opencv/numpy）。

## 截图联动

点「📷 截图联动保存」→ `captures/snap_时间戳.png + .json`（同一时刻的相机帧 + 四关节角度），
用于离线对照片核对"看到袋口时的手指角度"。

## 与原文件夹的关系

- 不改动 `dexhand_palm_cam_test/`，本目录独立运行，SDK 按候选路径自动搜索
  （同级参考仓库 → `D:\000-code-ws\D-robot\灵巧智能三指\...` → `--sdk` 手动指定）。
- `sequences/`、`captures/`、`phases.json` 均在本目录内，互不干扰。
