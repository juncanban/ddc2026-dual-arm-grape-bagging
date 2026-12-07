# ddc2026-dual-arm-grape-bagging

## Description

DDC2026 hackathon project: a dual-arm cooperative grape-bagging robot running on RDK X5. The system uses two AgileX PiPER-X arms, a DexHand021 S three-finger hand, two candleLight USB-CAN adapters, a ZLG USBCANFD-100U-mini adapter and a palm UVC camera.

The primary control path is a laptop browser running `web/console.html`, which talks to the Python HTTP bridge `web/server.py` on the RDK X5. The bridge drives the arms through `piper_sdk` / SocketCAN and the hand through the vendor USB SDK. A 13-step bagging flow runs in **single-step debug mode by default**: it pauses before every step so the operator can jog, edit targets and then release the step.

## Vision and Potential (Original Concept)

The original poster framed the project as `robofarmer` / **Embodied AI in the Orchard** / **AI Within Reach for Every Grower**. Its motivation: `10M+ bags a year, all by hand; Hardest part: the gripper.` Three visual scales were identified: `CLOSE-UP`, `WIDE VIEW`, `TARGET`. Two end-effector routes were proposed:

| Poster route | Action semantics | Current hardware base |
| --- | --- | --- |
| AgileX Arm + Gripper | `grip → bag → release` | Arm 1 gripper, controlled in flow steps 4 / 9 / 11 |
| AgileX + 3-Finger Hand | `pinch → align → bag` | DexHand021 S, controlled in steps 5 / 7 / 11 |

The poster's **VTA Tech Route** is the long-term target, not a completed feature list:

| VTA stage | Poster definition | Headroom in this repository |
| --- | --- | --- |
| **01 ONE-SHOT** | One demo → full motion replay | Single-step flow, runtime-editable `FLOW_PARAMS` / `FLOW_TARGETS`, per-step timing |
| **02 V+T SPLIT** | Vision learns task; touch executes | UVC camera path, gripper `effort`, hand `cur` / `err`, status snapshots |
| **03 RL SAMPLE** | Auto-tune on every RL sample | `FlowState.snapshot()` records per-step `result / cost / detail` |

Because of hackathon time constraints, this repository first delivers a runnable execution and orchestration base: dual arms, gripper, three-finger hand, a Web console, and a 13-step flow. The architecture deliberately leaves headroom for demonstration recording, vision/touch models and RL sample collection without rewriting the safety layer. See **Architecture Headroom** below and the Outlook section for staged plans.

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

## Architecture Headroom

The current system is an execution base, not the final embodied-AI system. These boundaries are intentionally loose so the VTA route can be added later without replacing the safety mechanisms:

| Extension point | Current implementation | Future evolution |
| --- | --- | --- |
| Flow definition | `FLOW_TITLES` + `flow_step(idx)` table | Data-driven Action Graph / `trajectory.json`, with perception, touch, wait and retry nodes |
| Policy injection | `/api/flow/param`, `/api/flow/target`, in-memory `FLOW_PARAMS` / `FLOW_TARGETS` | Vision or RL policies output joint targets, gripper travel, hand speed and step size |
| Observation / samples | `/api/status` (joint angles, enable flags, gripper effort, hand current/errors); per-step `result / cost / detail` | Add image frames, tactile frames, reward and `(state, action, next_state)` tuples |
| Device abstraction | `arm1` / `arm2` / `hand` keys, SDK calls isolated in `web/server.py` and `cli/` | Add cameras, force/tactile sensors, a third end-effector or a mobile base |
| Service boundary | Browser depends only on HTTP JSON + `X-Auth-Token`, never on vendor SDK types | Vision, tactile and policy services run as separate processes |
| Human-in-the-loop | Default single-step pause, `n` / `Enter` release, jog and tune while paused | Use as a one-shot demonstration recorder and trajectory replayer |
| Non-negotiable safety | Global motion lock, emergency stop, fixed CAN names, gripper travel recheck, hand speed/step limits | Every scripted, vision-driven or RL-driven action must still pass these checks |

New capabilities should therefore appear as **new observation inputs and new parameter/trajectory outputs**, not as vision models or RL training code embedded inside `flow_step()`.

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

## Outlook and Potential

### Staged VTA roadmap

1. **ONE-SHOT**: record one human-corrected demonstration (joint targets, gripper travel, hand angles, speed, step size and per-step timing) into `trajectory.json`, then replay it with the existing flow engine. The single-step console and per-step logs are already the scaffold; a recorder and trajectory format are still needed.
2. **V+T SPLIT**: a vision service consumes `CLOSE-UP / WIDE VIEW / TARGET` views and outputs target poses; tactile signals (gripper effort, hand current/error, in-position error) drive local correction. The camera path and feedback fields exist, but no model is connected.
3. **RL SAMPLE**: turn each `FlowState` line into `(state, action, reward, next_state)` and auto-tune `FLOW_PARAMS`, `hand_speed`, `hand_max_step` and the two arm work poses. `result / cost / detail` is already recorded; reward and auto-tuning are not.

### Why it matters

- The problem is real and measurable: millions of bags per year, manual labor, and the gripper is the hard part.
- Both poster end-effector routes already have a hardware base: gripper for holding/releasing, three-finger hand for pinching/aligning/bagging.
- The safety and debugging layer is reusable: global motion lock, emergency stop, fixed CAN naming, single-step pause and runtime parameter editing.
- A data flywheel is possible: per-step angles, travel, current, error codes and timing can become demonstration and RL samples once vision/touch are attached.
- Low-cost edge deployment: RDK X5 handles deterministic execution; vision and learning can live in sidecar processes or an upper-level computer.
- Productization: the poster points to `www.wisseed.cn` and the `Hfseed` mini program. A hero visual (`HERO VISUAL 488 × 325 · PLACEHOLDER`), demo video, close-up/wide/target imagery and telemetry panels can be attached to the same flow state later.

### Near-term milestones

1. Record and replay one demonstration trajectory.
2. Add one visual detector that outputs arm work poses while keeping human confirmation and emergency stop.
3. Persist structured per-step telemetry with rewards and failure labels.
4. Run continuous multi-bunch trials and report cycle time, success rate and intervention count.
5. Add the hero visual, demo video and service auto-start for a demonstrable product prototype.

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
