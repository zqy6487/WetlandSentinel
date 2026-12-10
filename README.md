# WetlandSentinel

An ellipsoidal amphibious robot for shallow wetland ecological monitoring, together with its ESP32 firmware, software-in-the-loop (SIL) testbench, and MuJoCo 3D simulation.

Accompanying code and simulation for *WetlandSentinel: An Ellipsoidal Amphibious Robot for Wetland Ecological Monitoring* (Qiyun Zheng, IEEE ICDM Workshops, Teen Research Track, 2026).

[Paper (PDF)](https://zqy6487.github.io/WetlandSentinel/WetlandSentinel_Qiyun_Zheng.pdf)

![MuJoCo 3D shallow-water simulation snapshots](simulation/results/mujoco_3d_snapshots.png)

## Overview

WetlandSentinel is a sealed, rolling amphibious platform designed for shallow wetlands, mudflats, and vegetated water margins where exposed propellers entangle and conventional wheeled or legged platforms sink.

All actuators and electronics sit inside a four-part split ellipsoidal shell with silicone seals and pressure rings. An internal MG540 DC geared motor drives the outer shell through a three-stage gear train and internal ring gear (1:10 speed reduction), rolling the robot on land and propelling it in shallow water via 10 mm peripheral blades. Steering and roll-assisted probe immersion are handled internally by a 35 mm stepper motor that translates a counterweight along the major axis on a rack and linear guide ($\pm 600$ steps), shifting the center of mass without external rudders or shafts.

Two turntable-decoupled end domes allow payload swaps without opening the central drive compartment: a perforated PETG sensing dome carrying a SEN0161 pH probe and TS-300B turbidity sensor, and a clear acrylic dome housing a Sentry2 K210 vision module for local bird detection (egret, black-headed gull, mallard). Three ESP32 nodes coordinate motion control, water-quality sampling, and vision telemetry over an SX1278 LoRa link to a handheld dual-joystick OLED terminal.

| Specification | Value |
| :--- | :--- |
| Dimensions (nominal / CAD envelope) | 420 x 420 x 640 mm / 416 x 636 x 416 mm |
| Total mass | ~13 kg |
| Propulsion | MG540 DC geared motor, 1:10 internal ring gear, 10 mm peripheral blades |
| Steering & roll | 35 mm stepper + rack-and-guide sliding counterweight ($\pm 600$ steps) |
| Sensing dome | SEN0161 pH probe (0.025 pH MAE), TS-300B turbidity sensor (1.00% max dev at 5 NTU) |
| Vision dome | Sentry2 K210 local object detector (3 wetland bird classes) |
| Compute & telemetry | 3x ESP32, MPU6050 IMU, SX1278 LoRa (~600 m LOS field range) |
| Enclosure & power | 15 cm working depth (3 h leak test), ~3.2 h bench endurance, ~USD 380 BOM |

In physical 3 m shallow-water tank trials (15 cm depth, 0.25 m/s target speed), the prototype completed the course in 12.1 s (3.2 cm max lateral deviation) without obstacles, 15.3 s (7.8 cm) across three 5 cm stones, and 14.7 s (6.5 cm) through ~30% synthetic vegetation.

## Layout

```text
WetlandSentinel/
├── WetlandSentinel_Qiyun_Zheng.pdf     # Paper PDF (also served via index.html)
├── firmware/
│   ├── ESP32主控代码/NEW_BALL_MAX_8.30.1/
│   │   ├── WetlandControl.h            # Header-only C++ control core (ESP32 + host SIL)
│   │   └── NEW_BALL_MAX_8.30.1.ino     # Main ESP32 motion controller
│   ├── PH_浑浊度代码/BALL_2/BALL_2.ino  # pH & turbidity sensor node
│   ├── 遥控器代码/BALL_PS2/BALL_PS2.ino # Handheld PS2/LoRa remote
│   └── K210代码/K210/                  # Vision & LoRa relay
└── simulation/
    ├── sil/sil_api.cpp                 # Builds WetlandControl.h as a shared library
    ├── wetland_sim/                    # 2-axis plant, runner, and SIL wrapper
    ├── assets/                         # STL meshes exported from the SolidWorks assembly
    ├── run_pid_sim.py                  # Step, disturbance, cascade & Monte Carlo tests
    ├── mujoco_wetland.py               # 15 cm shallow-water 3 m MuJoCo trials + snapshots
    └── results/                        # Plots and JSON metrics
```

## Firmware and control

Motion control is implemented in `WetlandControl.h` as header-only C++ with no Arduino dependencies, so both the ESP32 motion sketch and the host simulation compile the exact same controller.

- Attitude estimation uses a scalar Kalman filter per axis (`roll`, `pitch`) with `rad/s` to `deg/s` conversion, `atan2f` gravity projection, gimbal-lock clamping, `gz` bias removal, and acceleration-norm scaling on measurement noise $R_{\mathrm{eff}}$ to reject impact shocks.
- Gain scheduling runs a 5x5 fuzzy PID using uniform Ruspini triangular membership functions evaluated symmetrically on $(|e|, \mathrm{sgn}(e)\dot{e})$ with a positive gain floor.
- The counterweight stepper is driven by a position-commanded 4 kHz `esp_timer` DDS step generator (`holdInDeadzone = true`), paired with a 0.20 s pitch washout filter and 10 ms EMA encoder velocity feedback on the drive motor.
- Board and telemetry configuration: `PWMB` on `GPIO18` (MPU6050 I2C SDA on `GPIO19`), `LED_PIN` on `GPIO2` (LoRa `M0` on `GPIO13` in `BALL_2.ino`), `IRAM_ATTR` quadrature ISR, LoRa commands (`roll=`, `stepmove=r/l`, `failsafe=<sec>`), and NVS Flash parameter persistence (`save` / `resetcfg`).

## Simulation

### Setup

```bash
pip install numpy scipy matplotlib mujoco
# On Windows without g++, install ziglang to build the SIL DLL:
# pip install ziglang
```

### Run

```bash
cd simulation
python run_pid_sim.py       # Roll/pitch step, disturbance, cascade, and 20-trial +/-25% Monte Carlo
python mujoco_wetland.py    # 3 m shallow-water (15 cm) MuJoCo trials + 3D snapshots
```

### MuJoCo 3 m shallow-water trials

Evaluated with the exported SolidWorks outer-shell convex hull (`416 x 636 x 416 mm`, 13 kg) at 15 cm water depth and 0.25 m/s target speed using the compiled `WetlandControl.h` SIL library.

| Condition | Time (s) | Max lateral dev | Relative dev | Roll RMS |
| :--- | :---: | :---: | :---: | :---: |
| No obstacle | 12.60 | 16.88 cm | 5.63% | 9.62 deg |
| Three 5 cm stones | 13.27 | 74.42 cm | 24.81% | 17.91 deg |
| ~30% vegetation | 12.77 | 23.33 cm | 7.78% | 11.78 deg |

## Citation

```bibtex
@inproceedings{zheng2026wetlandsentinel,
  author    = {Zheng, Qiyun},
  title     = {{WetlandSentinel}: An Ellipsoidal Amphibious Robot for Wetland Ecological Monitoring},
  booktitle = {2026 IEEE International Conference on Data Mining Workshops (ICDMW)},
  year      = {2026},
  note      = {Teen Research Track}
}
```
