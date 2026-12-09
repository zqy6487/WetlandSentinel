"""
runner.py — 时序保真闭环仿真运行器 & 快/准/稳性能指标计算
"""
import math
import numpy as np
from .plant import Plant


def step_metrics(t, y, ref, t0=0.0, band_pct=0.02, band_abs=0.5):
    """计算阶跃响应的 快（上升/调节时间）、准（稳态误差/IAE）、稳（超调/振荡）指标"""
    m = t >= t0
    tt, yy = t[m] - t0, y[m]
    y0 = yy[0]
    amp = ref - y0
    tol = max(abs(amp) * band_pct, band_abs)

    # 上升时间 tr (10% -> 90%)
    tr = float("nan")
    if abs(amp) > 1e-3:
        s = 1.0 if amp > 0 else -1.0
        p = s * (yy - y0) / abs(amp)
        i10 = np.where(p >= 0.1)[0]
        i90 = np.where(p >= 0.9)[0]
        if len(i10) and len(i90):
            tr = float(tt[i90[0]] - tt[i10[0]])

    # 超调量 (%)
    os_pct = 0.0
    if abs(amp) > 1e-3:
        s = 1.0 if amp > 0 else -1.0
        peak = float(np.max(s * (yy - ref)))
        os_pct = max(0.0, peak / abs(amp) * 100.0)

    # 调节时间 ts（最后一次离开容差带的时间）
    out = np.where(np.abs(yy - ref) > tol)[0]
    if len(out) == 0:
        ts = 0.0
    elif out[-1] == len(tt) - 1:
        ts = float("inf")
    else:
        ts = float(tt[out[-1] + 1])

    # 稳态误差（末 20% 均值绝对值）与稳态峰峰值
    tail = yy[int(0.8 * len(yy)):]
    ess = float(abs(np.mean(tail) - ref))
    ripple = float(np.max(tail) - np.min(tail))
    iae = float(np.trapezoid(np.abs(yy - ref), tt))
    return dict(tr=tr, ts=ts, overshoot_pct=os_pct, ess=ess, ripple=ripple, iae=iae)


def simulate(ctrl, plant: Plant, T=10.0, scenario=None,
             dt_phys=0.0005, dt_sens=0.0025, dt_ctrl=0.005, dt_step=0.00025):
    """
    多速率闭环仿真：
      物理积分 2 kHz (0.5 ms) | 步进脉冲 4 kHz (0.25 ms)
      IMU/Kalman 400 Hz (2.5 ms) | PID 控制 200 Hz (5 ms) | 编码器测速 20 Hz (50 ms)
    """
    n_steps = int(round(T / dt_phys))
    sens_every = int(round(dt_sens / dt_phys))
    ctrl_every = int(round(dt_ctrl / dt_phys))
    enc_every = int(round((0.050 if getattr(ctrl, "name", "") == "original" else 0.010) / dt_phys))
    enc_dt = enc_every * dt_phys
    step_sub = int(round(dt_phys / dt_step))

    rec_every = ctrl_every
    n_rec = n_steps // rec_every + 1
    log = {k: np.zeros(n_rec) for k in [
        "t", "roll", "roll_est", "pitch", "pitch_est", "speed", "speed_meas",
        "pwm", "steps", "roll_ref", "speed_ref", "angle_comp", "roll_out", "x"
    ]}

    last_enc = 0
    speed_meas_pwm = 0.0
    cps_legacy = 0.0
    cps_full = plant.cps_at_full_pwm
    ri = 0

    for k in range(n_steps):
        t = k * dt_phys
        if scenario is not None:
            scenario(t, ctrl, plant)

        # 步进脉冲发生器
        dstep = ctrl.stepgen(step_sub, dt_step)
        plant.steps += dstep

        # 物理推进
        plant.pwm = ctrl.get("pwm")
        plant.step(dt_phys)

        # 编码器测速（修复版 10 ms + 0.5 EMA；原版 50 ms 无滤波且后退反转）
        if k > 0 and k % enc_every == 0:
            enc = plant.encoder_count()
            dc = enc - last_enc
            last_enc = enc
            cps = dc / enc_dt
            if getattr(ctrl, "name", "") == "original":
                speed_meas_pwm = cps * 255.0 / cps_full
                cps_legacy = -cps if getattr(ctrl, "motorState", 0) == 2 else cps
            else:
                speed_meas_pwm = 0.5 * speed_meas_pwm + 0.5 * (cps * 255.0 / cps_full)
                cps_legacy = cps

        # IMU + Kalman
        if k % sens_every == 0:
            g, a = plant.imu(dt_sens)
            ctrl.sensor(g, a, dt_sens)

        # PID 控制
        if k % ctrl_every == 0:
            ctrl.control(speed_meas_pwm, cps_legacy, dt_ctrl)
            if ri < n_rec:
                log["t"][ri] = t
                log["roll"][ri] = plant.roll_deg
                log["roll_est"][ri] = ctrl.get("roll")
                log["pitch"][ri] = plant.pitch_deg
                log["pitch_est"][ri] = ctrl.get("pitch")
                log["speed"][ri] = plant.speed
                log["speed_meas"][ri] = speed_meas_pwm
                log["pwm"][ri] = ctrl.get("pwm")
                log["steps"][ri] = plant.steps
                log["roll_ref"][ri] = getattr(ctrl, "_roll_ref", 0.0)
                log["speed_ref"][ri] = getattr(ctrl, "_speed_ref", 0.0)
                log["angle_comp"][ri] = ctrl.get("angleComp")
                log["roll_out"][ri] = ctrl.get("rollOut")
                log["x"][ri] = plant.x[0] * plant.p["R"]
                ri += 1

    for key in log:
        log[key] = log[key][:ri]
    return log
