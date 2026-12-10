# WetlandSentinel

Firmware, software-in-the-loop (SIL) testbench, and MuJoCo 3D simulation for **WetlandSentinel: An Ellipsoidal Amphibious Robot for Wetland Ecological Monitoring** (Qiyun Zheng, IEEE ICDM Workshops, Teen Research Track, 2026).

[Paper (PDF)](https://zqy6487.github.io/WetlandSentinel/WetlandSentinel_Qiyun_Zheng.pdf)

![MuJoCo 3D shallow-water simulation snapshots](simulation/results/mujoco_3d_snapshots.png)

## Layout

```text
WetlandSentinel/
├── WetlandSentinel_Qiyun_Zheng.pdf     # Paper PDF (also served via index.html)
├── firmware/
│   ├── ESP32主控代码/NEW_BALL_MAX_8.30.1/
│   │   ├── WetlandControl.h            # Pure C++ control core (ESP32 + host SIL)
│   │   └── NEW_BALL_MAX_8.30.1.ino     # Main ESP32 motion controller
│   ├── PH_浑浊度代码/BALL_2/BALL_2.ino  # pH & turbidity sensor node
│   ├── 遥控器代码/BALL_PS2/BALL_PS2.ino # PS2/LoRa remote
│   └── K210代码/K210/                  # Vision & LoRa relay
└── simulation/
    ├── sil/sil_api.cpp                 # Builds WetlandControl.h as a shared library
    ├── wetland_sim/                    # 2-axis plant, legacy baseline, SIL wrapper
    ├── assets/                         # STL meshes exported from the SolidWorks assembly
    ├── run_pid_sim.py                  # Step, disturbance, cascade & Monte Carlo tests
    ├── mujoco_wetland.py               # 15 cm shallow-water 3 m MuJoCo trials + snapshots
    └── results/                        # Plots and JSON metrics
```

## Firmware & control

All motion-control logic lives in `WetlandControl.h` as header-only C++ with no Arduino dependencies. Both the ESP32 sketch and the host simulation compile the same file, so tuning and bug fixes stay in sync.

Key changes over the original firmware:
- Unified attitude Kalman filter units (`rad/s` to `deg/s`, `atan2f`, gimbal-lock clamp, `gz` bias removal) and added acceleration-norm scaling on measurement noise $R_{\text{eff}}$ to handle impact shocks.
- Replaced the asymmetric fuzzy gain scheduler with uniform Ruspini triangular membership functions evaluated on $(|e|, \operatorname{sgn}(e)\dot{e})$ with a positive gain floor.
- Switched the counterweight stepper to a position-commanded 4 kHz `esp_timer` DDS generator (`holdInDeadzone = true`), and added a 0.20 s pitch washout filter with 10 ms EMA encoder velocity feedback.
- Fixed hardware pin conflicts (`PWMB` moved from `GPIO19` to `GPIO18` to clear I2C SDA; `LED_PIN` in `BALL_2.ino` moved from `GPIO13` to `GPIO2` to clear LoRa M0).
- Fixed LoRa command parsing (`roll=`, `stepmove=r/l`), `-650` homing clamp, `IRAM_ATTR` quadrature ISR, NVS Flash parameter persistence (`save` / `resetcfg`), and optional LoRa timeout failsafe (`failsafe=<sec>`).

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

Tested with the exported SolidWorks outer-shell convex hull (`416 x 636 x 416 mm`, 13 kg) at 15 cm water depth and 0.25 m/s target speed. Full curves are in `simulation/results/mujoco_wetland_3m_trials.png`.

| Condition | Controller | Time (s) | Max lateral dev | Relative dev | Roll RMS |
| :--- | :--- | :---: | :---: | :---: | :---: |
| No obstacle | Original | 6.93 | 17.29 cm | 5.76% | 14.99 deg |
| No obstacle | Fixed (SIL) | 12.60 | 16.88 cm | 5.63% | 9.62 deg |
| Three 5 cm stones | Original | 14.27 | 334.03 cm | 111.34% | 60.86 deg |
| Three 5 cm stones | Fixed (SIL) | 13.27 | 74.42 cm | 24.81% | 17.91 deg |
| ~30% vegetation | Original | 7.49 | 4.23 cm | 1.41% | 44.70 deg |
| ~30% vegetation | Fixed (SIL) | 12.77 | 23.33 cm | 7.78% | 11.78 deg |

## Citation

```bibtex
@inproceedings{zheng2026wetlandsentinel,
  title     = {WetlandSentinel: An Ellipsoidal Amphibious Robot for Wetland Ecological Monitoring},
  author    = {Zheng, Qiyun},
  booktitle = {IEEE International Conference on Data Mining Workshops (ICDMW), Teen Research Track},
  year      = {2026}
}
```
