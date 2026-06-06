# drone-crazyflie

Preflight health check and first-flight scripts for the [Bitcraze Crazyflie 2.1+](https://www.bitcraze.io/products/crazyflie-2-1-plus/) nano-drone, built on [`cflib`](https://github.com/bitcraze/crazyflie-lib-python).

The preflight script reads the firmware's own `supervisor` flags plus battery, attitude, Kalman convergence, and ToF range, then prints a single **READY / NOT READY** verdict — so you can catch a flat battery, a non-level start, or an unconverged estimator *before* the props spin.

> Code comments are in Traditional Chinese; this README is in English.

## Hardware requirements

- **Crazyflie 2.1 / 2.1+** with up-to-date firmware
- **Crazyradio** (PA) USB dongle
- Optional expansion decks — auto-detected, and the checks adapt accordingly:
  - Flow deck v2 (enables Kalman-convergence and ToF range checks)
  - Multi-ranger deck
  - Z-ranger deck

## Setup

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
```

## Usage

### Preflight health check

```bash
python src/preflight_health_check.py
```

Connects to the drone and prints a `rich` table covering:

- Installed decks
- Battery voltage and power state
- Attitude / level (roll & pitch)
- Kalman estimator convergence (when a Flow deck is present)
- ToF ground reading
- Firmware `supervisor.info` flags (`canBeArmed`, `isTumbled`, `isLocked`, …)

It then shows **🟢 READY TO FLY** or **🔴 NOT READY**, preferring the firmware's own
`supervisor` judgment when available.

### First flight

```bash
python src/first_flight.py
```

A minimal demo: takes off to 0.4 m, hovers for 3 seconds, then lands.

### Advanced flight scenarios

These build on the Flow deck (positioning) and Multi-ranger deck (five-way ranging).
Each shares `src/_common.py` for connect / arm / estimator-reset and lands safely on
`Ctrl-C`. **Charge to ≥4.0 V and pass the preflight check first.**

```bash
python src/gesture_push.py         # 手勢互動：手靠近哪一面，它就往反方向退
python src/autonomous_wander.py    # 自主避障：向前巡航，遇障礙自動轉向繞開
python src/geofence.py             # 電子圍欄：飛出安全盒就自動拉回 / 降落
python src/trajectory_flight.py [circle|figure8|square]   # 軌跡飛行 + 3D 重建報告
```

| Script | Needs | What it does |
| --- | --- | --- |
| `gesture_push.py` | Flow + Multi-ranger | Hovers at 0.3 m; pushes away from a hand on any side. Hand from above lands it. |
| `autonomous_wander.py` | Flow + Multi-ranger | Cruises forward, turns toward the clearer side when an obstacle is ahead. |
| `geofence.py` | Flow | Soft boundary pulls it back toward center; hard boundary triggers an immediate landing. |
| `trajectory_flight.py` | Flow | Flies circle / figure-8 / square, records telemetry, writes a self-contained HTML report with top-down + isometric SVG plots of the actual path (no matplotlib needed). |

Reports land in `reports/`, matching the preflight report's dark theme.

### Selecting the radio URI

Both scripts default to `radio://0/80/2M`. Override it without editing the code via the
standard `cflib` environment variable:

```bash
export CFLIB_URI="radio://0/80/2M"
```

## Safety notes

- Fly in a clear, open area with nothing within reach of the propellers.
- **Run the preflight check first** and resolve any ❌ / 🟡 items before flying.
- With a Flow deck, wait for the Kalman estimator to converge before takeoff — the
  preflight check reports this.
- Place the drone level and stationary at startup so the estimator initializes correctly.

## License

[Apache License 2.0](LICENSE)
