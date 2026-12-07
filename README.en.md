# ddc2026-dual-arm-grape-bagging

## Description

DDC2026 hackathon project: a dual-arm cooperative grape-bagging robot running on RDK X5. The system uses two AgileX PiPER-X arms, a DexHand021 S three-finger hand, two candleLight USB-CAN adapters, a ZLG USBCANFD-100U-mini adapter and a palm UVC camera.

The primary control path is a laptop browser running `web/console.html`, which talks to the Python HTTP bridge `web/server.py` on the RDK X5. The bridge drives the arms through `piper_sdk` / SocketCAN and the hand through the vendor USB SDK. A 13-step bagging flow runs in **single-step debug mode by default**: it pauses before every step so the operator can jog, edit targets and then release the step.

## Software Architecture

```text
Laptop browser (web/console.html or http://<X5_IP>:8080/console.html)
        | HTTP / JSON with X-Auth-Token
        v
RDK X5: web/server.py (Python standard library HTTP server)
        |-- piper_sdk + python-can --> can_arm1 --> arm 1 + gripper
        |                         --> can_arm2 --> arm 2
        |-- dexhand_sdk_python ----> libdexhand.so + libusb --> ZLG box --> DexHand021 S
        `-- /dev/video* (UVC camera, not used by the current 13-step flow)
```

Key modules:

- `web/server.py`: HTTP API, arm/gripper/hand control, 13-step flow, single-step pause, editable parameters.
- `web/console.html`: numpad-style console with step selector, `n` / `Enter` release, tuning panel.
- `cli/arm/`: command-line source of truth (`arm_console.py`, `dual_arm_flow.py`, `test_enable_toggle.py`, `piper_console.py`, `workspace.json`, `flow.json`).
- `cli/hand/`: hand command-line tools and bagging console.
- `rdk_x5/`: board migration package, `deploy.sh`, udev rules and Linux scripts.
- `sdk/`: third-party SDKs; large directories are gitignored and must be deployed separately.
- `docs/`: product manual, local images and hand SDK notes.

## Installation

1. Clone the repository and keep the directory layout: `cli/`, `web/`, `rdk_x5/`, `sdk/`.
2. On the RDK X5, deploy to `/root/piper_test/` (the verified board is `root@10.10.2.14`). Keep the virtualenv at `/root/piper_test/rdk_x5/.venv`.
3. Install `python-can==4.6.1`, `typing_extensions`, `piper_sdk`, the aarch64 `dexhand_sdk_python` / `dexhand_sdk_cpp` libraries and `libusb`. On the development machine install `paramiko` for the SSH helper scripts.
4. Install the udev rules `rdk_x5/99-piper-can.rules` and `rdk_x5/99-dexrobot-libusb.rules`. The two arm interfaces must be named `can_arm1` and `can_arm2` by USB serial number; do not use `can0`, `can1`, `can2` or `can_piper`.
5. After every board power cycle, bring up both CAN interfaces and start the service:

```bash
for c in can_arm1 can_arm2; do
  ip link set "$c" down
  ip link set "$c" type can bitrate 1000000 sample-point 0.750 restart-ms 100
  ip link set "$c" txqueuelen 1000
  ip link set "$c" up
done

cd /root/piper_test
setsid rdk_x5/.venv/bin/python web/server.py \
  --host 0.0.0.0 --port 8080 --token piper \
  >log/web_server.log 2>&1 < /dev/null &
```

The development-machine helpers read the SSH password from `RDK_PWD` and never store it:

```bash
RDK_PWD=<password> python rdk_ssh.py "uname -a"
RDK_PWD=<password> python rdk_put.py web/server.py /root/piper_test/web/server.py
```

## Instructions

Open the console in a laptop browser:

```text
http://10.10.2.14:8080/console.html?token=piper&auto=1
```

Single-step workflow:

1. Enable both arms, or let step 1 do it.
2. Enter a start step and click **从该步单步跑**; alternatively press `9` then `Enter`.
3. While paused, jog with `/` `*`, `1`-`6`, `-` / `+`, or edit the tuning panel and click **应用全部微调**.
4. Press `n` / `Enter` or **放行本步** to execute the highlighted step; the flow pauses before the next one.
5. Press `0` for emergency stop (arms lose torque immediately); `Esc` / `q` performs a safe shutdown.

Useful keys: `7` status, `8` home, `.` step-size cycle, `+` retry and `-` skip in fault mode.

Default 13-step flow: enable both arms → arm1 zero → arm2 zero → gripper open → hand home → arm2 to work pose → hand placing sequence → arm1 to work pose → gripper close → hold → hand home + gripper open → arm1 zero → arm2 zero.

Tunable parameters include both arms' six joint targets, gripper open/close/hold, hand `f1` / `a` / `b` / `rot` angles, `hand_speed` (150 by default; 0 means unlimited speed and can overshoot), `hand_max_step` (10 degrees), and hand home angles. Parameters are temporary and reset when the service restarts.

For a hardware-free check:

```bash
python web/server.py --demo --port 8080
python -m py_compile web/server.py cli/arm/*.py rdk_x5/*.py
```

See [`README.md`](README.md) for the full Chinese documentation, API table, safety notes and deployment details.

## Contribution

1. Fork the repository.
2. Create a `Feat_xxx` branch.
3. Commit your code with a clear message.
4. Create a Pull Request.

Please keep `cli/` as the source of truth for command-line behavior and update `web/server.py` / `web/console.html` consistently when changing the flow or HTTP API.

## References

- [`README.md`](README.md) — full Chinese documentation.
- [`rdk_x5/README.md`](rdk_x5/README.md) — earlier RDK X5 migration notes.
- [`rdk_x5/USB-CAN绑定说明.md`](rdk_x5/USB-CAN绑定说明.md) — USB topology and udev rules.
- [`docs/PiPER-X产品手册.md`](docs/PiPER-X产品手册.md) — PiPER-X product manual.
- [`requirements.txt`](requirements.txt) — dependency list.
