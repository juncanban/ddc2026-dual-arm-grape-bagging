# Dual-Arm Grape Bagging Robot
> DDC 2026 developer hackathon project by the D-Robotics community.

## Description

A bagging control system for grape clusters, built around two cooperating actuators: an electric gripper that holds and positions the bag, and an EL05 motor used as a press head to compact and seal it. The whole bagging motion is expressed as action groups — validated, abortable and replayable sequences — rather than ad-hoc motion commands.

## Hardware

- Z-ERG-20C electric gripper over RS485 / Modbus-RTU (115200, slave id 1, 0-20 mm stroke)
- EL05 motor driven through a PEAK PCAN-USB channel (1 Mbit/s, CAN id 1), used as the press head
- Serial fallback link for the motor at 921600 baud with automatic baud detection

## Software

- link/ — orchestration core: connection management, action-group execution engine, emergency stop
- link/sequence.py — action-group model; STEP_DEFS is the single source of truth shared by engine and UI
- link/faults.py — decodes the six-bit EL05 fault bitmap (fault=1 means undervoltage)
- web/ — local control console: step editor, telemetry, fault diagnostics, log viewer
- run.py — CLI action-group runner; selftest.py — offline self-test with fake drivers (no hardware needed)

## Quick start

```bash
python -m pip install -r requirements.txt
python selftest.py          # offline self-test
python serve.py             # console at 127.0.0.1:8770
```

See the Chinese README for full documentation, test results and the engineering process log.
