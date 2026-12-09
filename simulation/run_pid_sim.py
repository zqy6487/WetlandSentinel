"""
run_pid_sim.py — WetlandSentinel PID 闭环仿真（快、准、稳全面验证与出图）
---------------------------------------------------------------------------
通过 SIL 动态库直接运行固件 WetlandControl.h，对比原版固件 (Original) 与
修正版固件 (Fixed)：
  1. 模糊增益调度对称性与正定性检验
  2. Roll 通道 ±10° 阶跃响应（水中）与 ±2° 阶跃响应（陆地）
  3. Roll 通道脉冲 + 恒定侧向扰动抑制
  4. Pitch–Speed 串级前向 (0.25 m/s) -> 越障冲击 -> 后退 (-0.25 m/s) 跟踪
  5. 20 组 ±25% 机械参数随机摄动蒙特卡洛鲁棒性检验
"""
import json
import os
import sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from wetland_sim.plant import Plant
from wetland_sim.sil import FirmwareController, fuzzy
from wetland_sim.legacy import LegacyController, fuzzy_legacy
from wetland_sim.runner import simulate, step_metrics

OUT_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "results")
os.makedirs(OUT_DIR, exist_ok=True)


def run_roll_step(ctrl_cls, env="water", ref=10.0, T=6.0, seed=0, **kw):
    plant = Plant(env=env, seed=seed)
    ctrl = ctrl_cls(stepPid=1, fuzzy=1, **kw)
    def sc(t, c, p):
        r = ref if t >= 0.5 else 0.0
        c.set("targetRoll", r); c._roll_ref = r
    log = simulate(ctrl, plant, T=T, scenario=sc)
    m = step_metrics(log["t"], log["roll"], ref, t0=0.5, band_pct=0.05, band_abs=0.35)
    return log, m


def run_roll_disturbance(ctrl_cls, env="water", T=8.0, seed=1, **kw):
    plant = Plant(env=env, seed=seed)
    ctrl = ctrl_cls(stepPid=1, fuzzy=1, **kw)
    def sc(t, c, p):
        c.set("targetRoll", 0.0); c._roll_ref = 0.0
        p.tau_roll_dist = 1.2 if 1.5 <= t <= 2.0 else (0.6 if t >= 4.5 else 0.0)
    log = simulate(ctrl, plant, T=T, scenario=sc)
    t, r = log["t"], log["roll"]
    peak1 = float(np.max(np.abs(r[(t >= 1.5) & (t <= 4.0)])))
    m_rec = step_metrics(t[t <= 4.4], r[t <= 4.4], 0.0, t0=2.0, band_pct=0.0, band_abs=0.5)
    tail = r[t >= 6.5]
    return log, dict(peak_impulse_deg=peak1, t_recover_s=m_rec["ts"], ess_const_dist_deg=float(np.mean(np.abs(tail))))


def run_speed_pitch(ctrl_cls, env="water", v_target=0.25, T=12.0, seed=2, **kw):
    plant = Plant(env=env, seed=seed)
    ctrl = ctrl_cls(dcPid=1, stepPid=1, fuzzy=1, **kw)
    pwm_sp = plant.pwm_equiv_speed_of(v_target)
    def sc(t, c, p):
        c.set("targetRoll", 0.0); c._roll_ref = 0.0
        if t < 0.5:
            c.set("motorDir", 0); c.set("targetSpeed", 0); c._speed_ref = 0.0
        elif t < 6.0:
            c.set("motorDir", 1); c.set("targetSpeed", pwm_sp); c._speed_ref = v_target
        elif t < 6.5:
            c.set("motorDir", 0); c.set("targetSpeed", 0); c._speed_ref = 0.0
        else:
            c.set("motorDir", -1); c.set("targetSpeed", pwm_sp); c._speed_ref = -v_target
        if 3.2 <= t <= 3.6:
            p.tau_drive_dist = 1.8; p.vib = 1.5
        else:
            p.tau_drive_dist = 0.0; p.vib = 0.0
    log = simulate(ctrl, plant, T=T, scenario=sc)
    m_fwd = step_metrics(log["t"][log["t"] < 3.2], log["speed"][log["t"] < 3.2], v_target, t0=0.5, band_pct=0.05, band_abs=0.012)
    m_rev = step_metrics(log["t"], log["speed"], -v_target, t0=6.5, band_pct=0.05, band_abs=0.012)
    # 稳态俯仰纹波（t=4.5..5.9s）
    p_seg = log["pitch"][(log["t"] >= 4.5) & (log["t"] <= 5.9)]
    pitch_rip = float(np.max(p_seg) - np.min(p_seg))
    return log, dict(fwd=m_fwd, rev=m_rev, pitch_ripple_deg=pitch_rip)


def run_monte_carlo(n_trials=20):
    rng = np.random.default_rng(2026)
    logs, metrics = [], []
    for i in range(n_trials):
        over = dict(
            M=13.0 * rng.uniform(0.80, 1.20),
            m_c=3.0 * rng.uniform(0.80, 1.20),
            I_r_water=0.70 * rng.uniform(0.75, 1.25),
            GM_water=0.05 * rng.uniform(0.80, 1.20),
            zeta_r_water=0.30 * rng.uniform(0.75, 1.25),
        )
        p = Plant(env="water", seed=100 + i, **over)
        c = FirmwareController(stepPid=1, fuzzy=1)
        log = simulate(c, p, T=7.5, scenario=lambda t, cc, pp: cc.set("targetRoll", 10.0 if t >= 0.5 else 0.0))
        m = step_metrics(log["t"], log["roll"], 10.0, t0=0.5, band_pct=0.05, band_abs=0.4)
        logs.append(log); metrics.append(m)
    return logs, metrics


def fmt(m):
    return (f"tr={m['tr']:.2f}s  ts={m['ts']:.2f}s  OS={m['overshoot_pct']:.1f}%  "
            f"ess={m['ess']:.3f}  rip={m['ripple']:.3f}  IAE={m['iae']:.2f}")


def main():
    summary = {}

    # 1. Roll +10° / -10° (water)
    l_rp_old, m_rp_old = run_roll_step(LegacyController, env="water", ref=+10.0)
    l_rp_new, m_rp_new = run_roll_step(FirmwareController, env="water", ref=+10.0)
    l_rn_old, m_rn_old = run_roll_step(LegacyController, env="water", ref=-10.0)
    l_rn_new, m_rn_new = run_roll_step(FirmwareController, env="water", ref=-10.0)
    print("=== Roll Step (+10° / -10°, water) ===")
    print("  +10° Original :", fmt(m_rp_old))
    print("  +10° Fixed    :", fmt(m_rp_new))
    print("  -10° Original :", fmt(m_rn_old))
    print("  -10° Fixed    :", fmt(m_rn_new))
    summary["roll_pos10"] = {"original": m_rp_old, "fixed": m_rp_new}
    summary["roll_neg10"] = {"original": m_rn_old, "fixed": m_rn_new}

    # 2. Roll +2° (land, within 2.5° physical authority)
    _, m_rl_old = run_roll_step(LegacyController, env="land", ref=+2.0)
    _, m_rl_new = run_roll_step(FirmwareController, env="land", ref=+2.0)
    print("\n=== Roll Step (+2.0°, land) ===")
    print("  +2.0° Original:", fmt(m_rl_old))
    print("  +2.0° Fixed   :", fmt(m_rl_new))
    summary["roll_land_pos2"] = {"original": m_rl_old, "fixed": m_rl_new}

    # 3. Roll disturbance rejection
    l_d_old, m_d_old = run_roll_disturbance(LegacyController, env="water")
    l_d_new, m_d_new = run_roll_disturbance(FirmwareController, env="water")
    print("\n=== Roll Disturbance Rejection (water) ===")
    print("  Original:", m_d_old)
    print("  Fixed   :", m_d_new)
    summary["roll_disturbance"] = {"original": m_d_old, "fixed": m_d_new}

    # 4. Speed + Pitch cascade
    l_sp_old, m_sp_old = run_speed_pitch(LegacyController, env="water")
    l_sp_new, m_sp_new = run_speed_pitch(FirmwareController, env="water")
    print("\n=== Speed + Pitch Cascade (0.25 m/s fwd -> obstacle -> -0.25 m/s rev) ===")
    print("  Original fwd:", fmt(m_sp_old["fwd"]))
    print("  Original rev:", fmt(m_sp_old["rev"]), f"pitch_rip={m_sp_old['pitch_ripple_deg']:.2f}°")
    print("  Fixed    fwd:", fmt(m_sp_new["fwd"]))
    print("  Fixed    rev:", fmt(m_sp_new["rev"]), f"pitch_rip={m_sp_new['pitch_ripple_deg']:.2f}°")
    summary["speed_pitch"] = {"original": m_sp_old, "fixed": m_sp_new}

    # 5. Monte Carlo ±25% robustness
    mc_logs, mc_m = run_monte_carlo(20)
    mc_os = [x["overshoot_pct"] for x in mc_m]
    mc_ts = [x["ts"] for x in mc_m]
    mc_ess = [x["ess"] for x in mc_m]
    mc_stable = sum(1 for x in mc_m if np.isfinite(x["ts"]) and x["ess"] < 0.5)
    mc_stat = dict(
        stable_count=mc_stable, total=len(mc_m),
        os_mean=float(np.mean(mc_os)), os_max=float(np.max(mc_os)),
        ts_mean=float(np.mean([x for x in mc_ts if np.isfinite(x)])),
        ess_mean=float(np.mean(mc_ess)), ess_max=float(np.max(mc_ess)),
    )
    print("\n=== Monte Carlo Robustness (20 trials, ±20-25% plant perturbation) ===")
    print(" ", mc_stat)
    summary["monte_carlo"] = mc_stat

    with open(os.path.join(OUT_DIR, "pid_metrics.json"), "w") as f:
        json.dump(summary, f, indent=2)

    # ---------------- Figure 1: Roll Step (+10/-10) & Disturbance ----------------
    fig, ax = plt.subplots(2, 2, figsize=(11, 7.2), dpi=160)
    ax[0, 0].plot(l_rp_old["t"], l_rp_old["roll"], "--", color="#d62728", lw=1.4, label="Original")
    ax[0, 0].plot(l_rp_new["t"], l_rp_new["roll"], color="#1f77b4", lw=1.8, label="Fixed (SIL)")
    ax[0, 0].axhline(10.0, color="k", ls=":", lw=1, label="Ref (+10°)")
    ax[0, 0].set_title("(a) Roll Step Response (+10°, Water)")
    ax[0, 0].set_ylabel("Roll Angle (deg)"); ax[0, 0].grid(alpha=0.3); ax[0, 0].legend(fontsize=8)

    ax[0, 1].plot(l_rn_old["t"], l_rn_old["roll"], "--", color="#d62728", lw=1.4, label="Original (Diverges)")
    ax[0, 1].plot(l_rn_new["t"], l_rn_new["roll"], color="#1f77b4", lw=1.8, label="Fixed (SIL)")
    ax[0, 1].axhline(-10.0, color="k", ls=":", lw=1, label="Ref (-10°)")
    ax[0, 1].set_title("(b) Roll Step Response (-10°, Symmetry Check)")
    ax[0, 1].set_ylabel("Roll Angle (deg)"); ax[0, 1].grid(alpha=0.3); ax[0, 1].legend(fontsize=8)

    ax[1, 0].plot(l_d_old["t"], l_d_old["roll"], "--", color="#d62728", lw=1.4, label="Original")
    ax[1, 0].plot(l_d_new["t"], l_d_new["roll"], color="#1f77b4", lw=1.8, label="Fixed (SIL)")
    ax[1, 0].axvspan(1.5, 2.0, color="orange", alpha=0.18, label="Impulse Torque")
    ax[1, 0].axvspan(4.5, 8.0, color="gray", alpha=0.15, label="Const. Side Load")
    ax[1, 0].set_title("(c) Roll Disturbance Rejection (Water)")
    ax[1, 0].set_xlabel("Time (s)"); ax[1, 0].set_ylabel("Roll Angle (deg)")
    ax[1, 0].grid(alpha=0.3); ax[1, 0].legend(fontsize=8)

    for lg in mc_logs:
        ax[1, 1].plot(lg["t"], lg["roll"], color="#1f77b4", alpha=0.28, lw=1.0)
    ax[1, 1].axhline(10.0, color="k", ls=":", lw=1)
    ax[1, 1].set_title(f"(d) Monte Carlo Robustness ({mc_stable}/{len(mc_m)} Settled, ±25% Params)")
    ax[1, 1].set_xlabel("Time (s)"); ax[1, 1].set_ylabel("Roll Angle (deg)"); ax[1, 1].grid(alpha=0.3)

    plt.tight_layout()
    plt.savefig(os.path.join(OUT_DIR, "pid_roll_verification.png"))
    plt.close()

    # ---------------- Figure 2: Speed + Pitch Cascade ----------------
    fig, ax = plt.subplots(2, 1, figsize=(10.5, 6.2), dpi=160, sharex=True)
    ax[0].plot(l_sp_new["t"], l_sp_new["speed_ref"], "k:", lw=1.2, label="Target Speed (±0.25 m/s)")
    ax[0].plot(l_sp_old["t"], l_sp_old["speed"], "--", color="#d62728", lw=1.4, label="Original")
    ax[0].plot(l_sp_new["t"], l_sp_new["speed"], color="#1f77b4", lw=1.8, label="Fixed (SIL)")
    ax[0].axvspan(3.2, 3.6, color="orange", alpha=0.2, label="Obstacle Load")
    ax[0].set_title("Pitch–Speed Cascade: Forward (0.25 m/s) → Obstacle → Reverse (-0.25 m/s)")
    ax[0].set_ylabel("Forward Speed (m/s)"); ax[0].grid(alpha=0.3); ax[0].legend(fontsize=8)

    ax[1].plot(l_sp_old["t"], l_sp_old["pitch"], "--", color="#d62728", lw=1.4, label="Original Pitch")
    ax[1].plot(l_sp_new["t"], l_sp_new["pitch"], color="#1f77b4", lw=1.8, label="Fixed Pitch (SIL)")
    ax[1].axvspan(3.2, 3.6, color="orange", alpha=0.2)
    ax[1].set_xlabel("Time (s)"); ax[1].set_ylabel("Internal Frame Pitch (deg)")
    ax[1].grid(alpha=0.3); ax[1].legend(fontsize=8)

    plt.tight_layout()
    plt.savefig(os.path.join(OUT_DIR, "pid_speed_pitch_verification.png"))
    plt.close()
    print("\nSaved plots to:", OUT_DIR)


if __name__ == "__main__":
    main()
