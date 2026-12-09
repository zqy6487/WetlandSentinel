# WetlandSentinel

Qiyun Zheng

**WetlandSentinel: An Ellipsoidal Amphibious Robot for Wetland Ecological Monitoring**

IEEE ICDM Workshops (ICDMW), Teen Research Track, 2026.

[Read the original PDF](https://zqy6487.github.io/WetlandSentinel/WetlandSentinel_Qiyun_Zheng.pdf)

The website opens the original PDF directly. The PDF preserves selectable text and its original resolution.

---

## Repository Structure

```text
WetlandSentinel/
├── WetlandSentinel_Qiyun_Zheng.pdf   # Published paper (PDF)
├── index.html                        # GitHub Pages direct PDF redirect
├── firmware/                         # Verified ESP32 & K210 firmware (zero-warning build)
│   ├── ESP32主控代码/NEW_BALL_MAX_8.30.1/
│   │   ├── WetlandControl.h          # Hardware-independent control core (shared with SIL)
│   │   └── NEW_BALL_MAX_8.30.1.ino   # Main motion controller (Kalman + 2-DOF Fuzzy PID + DDS stepper)
│   ├── PH_浑浊度代码/BALL_2/BALL_2.ino
│   ├── 遥控器代码/BALL_PS2/BALL_PS2.ino
│   ├── K210代码/K210/
│   └── 说明书.txt
└── simulation/                       # Software-in-the-Loop (SIL) & MuJoCo 3D validation
    ├── sil/sil_api.cpp               # Compiles firmware/WetlandControl.h verbatim into a shared library
    ├── wetland_sim/                  # Nonlinear 2-axis plant, legacy baseline, multi-rate runner
    ├── run_pid_sim.py                # Step, symmetry, disturbance, cascade & 20-trial Monte Carlo tests
    ├── mujoco_wetland.py             # MuJoCo 3D 15 cm shallow-water trials (no obstacle / stones / vegetation)
    └── results/                      # Generated figures & JSON metrics
```

## Key Firmware & Control Improvements

- **Shared Control Core (`WetlandControl.h`)**: Pure C++ header compiled identically by both the ESP32 firmware and the host-side SIL/MuJoCo simulations.
- **Adaptive Attitude Kalman Filter**: Consistent explicit units (`rad/s` → `deg/s`, `atan2f`, gimbal-lock guard, `gz` bias subtraction) and adaptive measurement noise $R_{\text{eff}}$ to reject linear acceleration and obstacle-impact shocks.
- **Symmetric 2-DOF Fuzzy Gain-Scheduled PID**: Uniform triangular Ruspini membership functions, sign-symmetric rule evaluation on $(|e|, \operatorname{sgn}(e)\dot{e})$ with positive gain lower bound, position-commanded 4 kHz non-blocking `esp_timer` DDS stepper control (`holdInDeadzone = true`), and pitch washout filtering (`tau = 0.20 s`) with 10 ms EMA encoder velocity feedback.
- **Hardware & Field Reliability**:
  - Resolved `PWMB` vs. MPU6050 `I2C_SDA` conflict on `GPIO19` (`PWMB` moved to `GPIO18`).
  - Resolved `LED` vs. LoRa `M0` conflict on `GPIO13` in `BALL_2.ino` (`LED_PIN` moved to `GPIO2`).
  - Fixed LoRa command parsing (`roll=`, `stepmove=r/l`), `-650` homing clamp, `IRAM_ATTR` quadrature ISR, ESP32 NVS Flash parameter persistence (`save`/`resetcfg`), and optional LoRa timeout failsafe (`failsafe=<sec>`).

## Running Simulations Locally

```bash
pip install numpy scipy matplotlib mujoco
cd simulation
python3 run_pid_sim.py        # PID step, disturbance, cascade & ±25% Monte Carlo robustness
python3 mujoco_wetland.py     # MuJoCo 3D shallow-water 3 m obstacle-traversal trials
```
