"""
mujoco_wetland.py — WetlandSentinel MuJoCo 3D 湿地浅水两栖环境仿真（CAD 实机装配体版）
------------------------------------------------------------------------------
在 MuJoCo 刚体接触物理引擎中构建论文 Sec. IV 的 2 m × 4 m 浅水（15 cm）测试水槽，
机器人采用 SolidWorks 实机装配体（两栖机器人装配体.STEP）导出的 3D CAD 网格
（实测包络 416 mm × 636 mm × 416 mm，总质量 13 kg）：
  - internal_frame（自由体，6 kg，含 MG513P30 电机、齿轮箱、MGN15C 导轨/齿条、K210、pH/浊度计）
  - counterweight（沿 y_b 滑动副，3 kg，含 35 步进电机/ZDT_X35 滑块组件，行程 ±0.071 m 对应 ±600 步）
  - outer_shell（绕 y_b 铰链，4 kg，含椭圆外壳、透明半球、镂空半球、波轮及 180T 内齿圈，凸包用于刚体接触）

浅水流体力学模型（每步通过 xfrc_applied 施加）：
  - 15 cm 水深的静水浮力与恢复力矩（按浸没深度与倾角解析计算）
  - 外壳波轮与周向桨叶在水中旋转产生的推进力（陆地靠外壳-地面接触滚动，水中靠桨叶推水+底面接触）
  - 水体平动/转动二次阻力，以及横滚倾角引发的偏航转向力矩（论文 Sec. III-A）

三种测试工况（对应论文 Table IV，3 m 直线路径，目标速度 0.25 m/s）：
  1. no_obstacle : 无障碍浅水
  2. stones      : 路径上布置 3 块高 5 cm 的石块（刚体接触碰撞）
  3. vegetation  : 覆盖约 30% 通道面积的柔性水草阻力与侧向扰动区

控制律直接调用编译自固件 WetlandControl.h 的动态库（SIL），保证仿真与实机代码完全一致。
"""
import math
import os
import sys
import numpy as np
import mujoco

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from wetland_sim.sil import FirmwareController
from wetland_sim.legacy import LegacyController

G = 9.81
RHO_WATER = 1000.0

# 实机 CAD 外壳半轴 (416 mm × 636 mm × 416 mm)
SHELL_A = 0.208
SHELL_B = 0.318
SHELL_C = 0.208

ASSETS_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "assets")
CAD_MESH_FILES = [
    "shell_main.stl",
    "shell_transparent.stl",
    "shell_perforated.stl",
    "shell_paddles.stl",
    "shell_collision_hull.stl",
    "internal_frame.stl",
    "counterweight.stl",
]

_CAD_ASSETS_CACHE = None


def load_cad_assets():
    """将 CAD STL 网格读入内存字典，避免 Windows 含中文路径时 MuJoCo C++ 文件读取失败。"""
    global _CAD_ASSETS_CACHE
    if _CAD_ASSETS_CACHE is not None:
        return _CAD_ASSETS_CACHE
    assets = {}
    for fn in CAD_MESH_FILES:
        path = os.path.join(ASSETS_DIR, fn)
        if not os.path.exists(path):
            raise FileNotFoundError(f"Missing CAD mesh asset: {path}")
        with open(path, "rb") as f:
            assets[fn] = f.read()
    _CAD_ASSETS_CACHE = assets
    return assets


def build_mjcf(condition="no_obstacle"):
    """生成对应工况的 MuJoCo XML 模型（集成 SolidWorks CAD 装配体网格）"""
    obstacles = ""
    if condition == "stones":
        # 3 块高 5 cm 的石块，交错布置在 3 m 路径上（产生真实的俯仰+横滚冲击）
        stones = [
            ("stone1", 0.85,  0.06, 0.025, "0.09 0.11 0.025"),
            ("stone2", 1.65, -0.07, 0.025, "0.10 0.10 0.025"),
            ("stone3", 2.40,  0.05, 0.025, "0.09 0.12 0.025"),
        ]
        for name, x, y, z, sz in stones:
            obstacles += (
                f'    <geom name="{name}" type="ellipsoid" pos="{x} {y} {z}" '
                f'size="{sz}" rgba="0.45 0.43 0.40 1" friction="0.7 0.02 0.01"/>\n'
            )
    elif condition == "vegetation":
        # 视觉上用半透明绿色块标出约 30% 覆盖的水草区（物理阻力由水草柔性力模型施加）
        patches = [
            ("veg1", 0.70,  0.10, 0.075, "0.22 0.25 0.075"),
            ("veg2", 1.55, -0.10, 0.075, "0.25 0.25 0.075"),
            ("veg3", 2.35,  0.08, 0.075, "0.24 0.25 0.075"),
        ]
        for name, x, y, z, sz in patches:
            obstacles += (
                f'    <geom name="{name}" type="box" pos="{x} {y} {z}" '
                f'size="{sz}" contype="0" conaffinity="0" rgba="0.18 0.55 0.25 0.35"/>\n'
            )

    xml = f"""
<mujoco model="wetland_sentinel_cad_{condition}">
  <option timestep="0.0005" gravity="0 0 -9.81" integrator="RK4"/>
  <visual>
    <global offwidth="960" offheight="540"/>
  </visual>
  <asset>
    <mesh name="shell_main" file="shell_main.stl"/>
    <mesh name="shell_transparent" file="shell_transparent.stl"/>
    <mesh name="shell_perforated" file="shell_perforated.stl"/>
    <mesh name="shell_paddles" file="shell_paddles.stl"/>
    <mesh name="shell_hull" file="shell_collision_hull.stl"/>
    <mesh name="internal_frame" file="internal_frame.stl"/>
    <mesh name="counterweight" file="counterweight.stl"/>
  </asset>
  <worldbody>
    <light pos="1.5 -1.5 3.0" dir="-0.2 0.4 -1" diffuse="0.95 0.95 0.95" specular="0.25 0.25 0.25"/>
    <light pos="1.5 1.8 2.5" dir="0.0 -0.5 -1" diffuse="0.35 0.35 0.40"/>
    <!-- 2 m x 4 m 水槽底面（x: -0.5..3.5, y: -1.0..1.0） -->
    <geom name="floor" type="plane" pos="1.5 0 0" size="2.2 1.2 0.05"
          rgba="0.82 0.80 0.75 1" friction="0.65 0.01 0.005"/>
    <!-- 15 cm 浅水面（仅可视化，不碰撞） -->
    <geom name="water_surface" type="box" pos="1.5 0 0.075" size="2.0 1.0 0.075"
          contype="0" conaffinity="0" rgba="0.20 0.55 0.80 0.18"/>
    <!-- 路径起止线 -->
    <geom name="start_line" type="box" pos="0.0 0 0.002" size="0.01 0.8 0.002"
          contype="0" conaffinity="0" rgba="0.1 0.7 0.2 0.8"/>
    <geom name="end_line" type="box" pos="3.0 0 0.002" size="0.01 0.8 0.002"
          contype="0" conaffinity="0" rgba="0.8 0.1 0.1 0.8"/>
{obstacles}
    <!-- 机器人：SolidWorks CAD 装配体 (416 mm x 636 mm x 416 mm, 总质量 13 kg) -->
    <body name="internal_frame" pos="0 0 {SHELL_C:.3f}">
      <freejoint name="root"/>
      <inertial pos="0 0 -0.07" mass="6.0" diaginertia="0.18 0.08 0.18"/>
      <geom name="frame_vis" type="mesh" mesh="internal_frame"
            contype="0" conaffinity="0" rgba="0.20 0.22 0.26 0.98"/>
      <site name="imu_site" pos="0 0 0" size="0.01"/>

      <!-- 沿 y_b 滑动的步进配重组件 (3 kg, ±600 步 -> ±0.071 m) -->
      <body name="counterweight" pos="0 0 0">
        <joint name="cw_slide" type="slide" axis="0 1 0" range="-0.075 0.075" damping="8.0"/>
        <inertial pos="0 0 -0.02" mass="3.0" diaginertia="0.01 0.01 0.01"/>
        <geom name="cw_geom" type="mesh" mesh="counterweight"
              contype="0" conaffinity="0" rgba="0.92 0.52 0.10 1.0"/>
      </body>

      <!-- 绕 y_b 旋转的椭球外壳 (4 kg, CAD 外壳凸包碰撞 + 精细分色视觉网格) -->
      <body name="outer_shell" pos="0 0 0">
        <joint name="shell_hinge" type="hinge" axis="0 1 0" damping="0.15"/>
        <inertial pos="0 0 0" mass="4.0" diaginertia="0.28 0.116 0.28"/>
        <geom name="shell_geom" type="mesh" mesh="shell_hull"
              rgba="0.15 0.45 0.78 0.0" friction="0.65 0.01 0.005"
              solref="0.015 1.0"/>
        <geom name="shell_main_vis" type="mesh" mesh="shell_main"
              contype="0" conaffinity="0" rgba="0.16 0.48 0.82 0.38"/>
        <geom name="shell_trans_vis" type="mesh" mesh="shell_transparent"
              contype="0" conaffinity="0" rgba="0.78 0.92 0.99 0.30"/>
        <geom name="shell_perf_vis" type="mesh" mesh="shell_perforated"
              contype="0" conaffinity="0" rgba="0.28 0.58 0.84 0.75"/>
        <geom name="shell_pad_vis" type="mesh" mesh="shell_paddles"
              contype="0" conaffinity="0" rgba="0.10 0.30 0.58 0.88"/>
      </body>
    </body>
  </worldbody>

  <actuator>
    <motor name="dc_motor" joint="shell_hinge" gear="1" ctrllimited="true" ctrlrange="-25 25"/>
    <position name="cw_pos" joint="cw_slide" kp="1500" kv="80" ctrllimited="true" ctrlrange="-0.071 0.071"/>
  </actuator>

  <sensor>
    <gyro name="imu_gyro" site="imu_site"/>
    <accelerometer name="imu_acc" site="imu_site"/>
  </sensor>
</mujoco>
"""
    return xml


def quat_to_rpy(q):
    """MuJoCo 四元数 [w,x,y,z] -> ZYX 欧拉角 (roll, pitch, yaw) [rad]"""
    w, x, y, z = q
    sinr = 2.0 * (w * x + y * z)
    cosr = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr, cosr)
    sinp = 2.0 * (w * y - z * x)
    pitch = math.asin(max(-1.0, min(1.0, sinp)))
    siny = 2.0 * (w * z + x * y)
    cosy = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny, cosy)
    return roll, pitch, yaw


def apply_hydrodynamics(model, data, shell_id, frame_id, condition="no_obstacle"):
    """
    施加 15 cm 浅水浮力、水动力阻力、外壳波轮/桨叶推进力及水草柔性阻力。
    """
    water_z = 0.15
    pos = data.xpos[shell_id]
    Rmat = data.xmat[shell_id].reshape(3, 3)
    # 椭球底部高度 z_bot = pos_z - SHELL_C
    h_sub = max(0.0, min(2.0 * SHELL_C, water_z - (pos[2] - SHELL_C)))
    data.xfrc_applied[:] = 0.0
    if h_sub <= 0.0:
        return

    # 1. 椭球冠浸没体积近似：V = pi * a * b * h^2 * (3c - h) / (3 c^2)
    a, b, c = SHELL_A, SHELL_B, SHELL_C
    V_sub = math.pi * a * b * (h_sub ** 2) * (3 * c - h_sub) / (3 * c * c)
    # 浅水部分浮力（15 cm 水深时约承托 45% 体重，底面仍与水槽轻微接触，符合两栖浅水特征）
    F_buoy = min(0.55 * 13.0 * G, RHO_WATER * G * V_sub * 0.45)

    # 2. 水体平动与转动阻力（世界系）
    cvel = np.zeros(6)
    mujoco.mj_objectVelocity(model, data, mujoco.mjtObj.mjOBJ_BODY, frame_id, cvel, 0)
    w_world, v_world = cvel[:3], cvel[3:]
    sub_frac = h_sub / 0.15
    F_drag = np.array([
        -18.0 * sub_frac * v_world[0] * abs(v_world[0]) - 6.0 * sub_frac * v_world[0],
        -28.0 * sub_frac * v_world[1] * abs(v_world[1]) - 10.0 * sub_frac * v_world[1],
        -20.0 * sub_frac * v_world[2],
    ])
    T_drag = np.array([
        -2.2 * sub_frac * w_world[0],
        -1.2 * sub_frac * w_world[1],
        -3.5 * sub_frac * w_world[2],
    ])

    # 3. 外壳波轮/桨叶在水中旋转产生的推进力（沿机器人前进方向 x_b）
    qvel_shell = data.qvel[model.joint("shell_hinge").dofadr[0]]
    x_fwd = Rmat[:, 0]  # 世界系中机头方向
    v_blade = qvel_shell * SHELL_A - np.dot(v_world, x_fwd)
    F_paddle = 14.0 * sub_frac * v_blade * abs(v_blade) * x_fwd
    # 桨叶反作用在旋转轴上的水阻力矩
    T_paddle_react = -0.35 * sub_frac * qvel_shell * abs(qvel_shell) * Rmat[:, 1]

    # 4. 约 30% 水草区柔性拖曳阻力与轻微侧向扰动
    F_veg = np.zeros(3)
    T_veg = np.zeros(3)
    if condition == "vegetation":
        patches = [(0.70, 0.10, 0.22, 0.25, +1.0),
                   (1.55, -0.10, 0.25, 0.25, -1.0),
                   (2.35, 0.08, 0.24, 0.25, +1.0)]
        for px, py, hx, hy, sgn in patches:
            if abs(pos[0] - px) < hx + 0.18 and abs(pos[1] - py) < hy + 0.20:
                F_veg[0] += -12.0 * v_world[0] - 0.8 * math.tanh(v_world[0] / 0.05)
                F_veg[1] += -6.0 * v_world[1] + sgn * 0.45
                T_veg[0] += sgn * 0.55   # 侧向草丛引发轻微横滚扰动
                T_veg[2] += -sgn * 0.18  # 轻微偏航扰动

    # 施加到外壳与内部机架
    data.xfrc_applied[shell_id, :3] = np.array([0.0, 0.0, F_buoy]) + F_drag + F_paddle + F_veg
    data.xfrc_applied[shell_id, 3:] = T_drag + T_paddle_react + T_veg


def run_mujoco_trial(ctrl_cls, condition="no_obstacle", v_target=0.25, max_T=25.0,
                     seed=0, snapshot_times=None, **ctrl_kw):
    """
    在 MuJoCo 浅水环境中运行一次 3 m 直线穿越试验。
    返回轨迹、姿态、穿越时间、最大横向偏移 d_max (cm) 与归一化偏移 d_rel (%)。
    若提供 snapshot_times（秒列表），同步渲染对应时刻的 3D 快照。
    """
    xml = build_mjcf(condition)
    assets = load_cad_assets()
    model = mujoco.MjModel.from_xml_string(xml, assets=assets)
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)

    shell_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "outer_shell")
    frame_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "internal_frame")
    hinge_qpos = model.joint("shell_hinge").qposadr[0]
    hinge_dof = model.joint("shell_hinge").dofadr[0]
    gyro_adr = model.sensor("imu_gyro").adr[0]
    acc_adr = model.sensor("imu_acc").adr[0]

    # 参数（与 plant.py 一致）
    N_gear, w_nl, tau_stall, eta, enc_cpr = 10.0, 31.4, 2.0, 0.8, 1320.0
    cps_full = w_nl * enc_cpr / (2.0 * math.pi)
    pwm_sp = (N_gear * v_target / SHELL_A) / w_nl * 255.0
    mm_per_step = 0.118e-3

    ctrl = ctrl_cls(dcPid=1, stepPid=1, fuzzy=1, **ctrl_kw)
    ctrl.set("motorDir", 1)
    ctrl.set("targetSpeed", pwm_sp)
    ctrl.set("targetRoll", 0.0)

    rng = np.random.default_rng(seed)
    dt_phys = model.opt.timestep  # 0.0005 s
    sens_every = 5                # 2.5 ms
    ctrl_every = 10               # 5 ms
    enc_every = 100 if ctrl.name == "original" else 20  # 原版 50 ms；修复版 10 ms + EMA
    enc_dt = enc_every * dt_phys
    step_sub = 2                  # 0.25 ms

    steps = 0
    last_hinge = data.qpos[hinge_qpos]
    speed_meas_pwm = 0.0
    cps_meas = 0.0
    n_max = int(max_T / dt_phys)

    renderer = None
    cam = None
    snap_pending = sorted(list(snapshot_times)) if snapshot_times else []
    snapshots = []
    if snap_pending:
        renderer = mujoco.Renderer(model, height=540, width=960)
        cam = mujoco.MjvCamera()
        cam.distance = 1.45
        cam.azimuth = 128
        cam.elevation = -26

    traj_t, traj_x, traj_y, traj_roll, traj_pitch, traj_v, traj_steps = [], [], [], [], [], [], []
    reached_time = None

    for k in range(n_max):
        t = k * dt_phys
        # 1. 步进电机更新配重目标位置
        steps += ctrl.stepgen(step_sub, 0.00025)
        steps = max(-600, min(600, steps))
        data.ctrl[1] = steps * mm_per_step

        # 2. 直流减速电机力矩（PWM -> 电机模型 -> 1:10 齿轮 -> shell_hinge）
        pwm = ctrl.get("pwm")
        V = max(-1.0, min(1.0, pwm / 255.0))
        w_gm = N_gear * data.qvel[hinge_dof]
        tau_gm = tau_stall * V - (tau_stall / w_nl) * w_gm - 0.05 * math.tanh(w_gm / 0.5)
        data.ctrl[0] = N_gear * eta * tau_gm

        # 3. 水动力与水草力
        apply_hydrodynamics(model, data, shell_id, frame_id, condition)

        # 4. 推进物理
        mujoco.mj_step(model, data)

        # 5. 编码器测速
        if k > 0 and k % enc_every == 0:
            cur_h = data.qpos[hinge_qpos]
            d_rad = cur_h - last_hinge
            last_hinge = cur_h
            cps_meas = (N_gear * d_rad * enc_cpr / (2.0 * math.pi)) / enc_dt
            if ctrl.name == "original":
                speed_meas_pwm = cps_meas * 255.0 / cps_full
            else:
                speed_meas_pwm = 0.5 * speed_meas_pwm + 0.5 * (cps_meas * 255.0 / cps_full)

        # 6. IMU + Kalman
        if k % sens_every == 0:
            g = data.sensordata[gyro_adr:gyro_adr + 3] + rng.normal(0, 0.003, 3)
            a = data.sensordata[acc_adr:acc_adr + 3] + rng.normal(0, 0.04, 3)
            ctrl.sensor(g, a, 0.0025)

        # 7. PID 控制 & 记录
        if k % ctrl_every == 0:
            ctrl.control(speed_meas_pwm, cps_meas, 0.005)
            pos = data.xpos[frame_id]
            r, p, y = quat_to_rpy(data.qpos[3:7])
            roll_deg = math.degrees(r)
            traj_t.append(t)
            traj_x.append(pos[0])
            traj_y.append(pos[1])
            traj_roll.append(roll_deg)
            traj_pitch.append(math.degrees(p))
            traj_v.append(data.qvel[0])
            traj_steps.append(steps)

            if snap_pending and t >= snap_pending[0]:
                snap_pending.pop(0)
                cam.lookat[:] = [pos[0] + 0.15, pos[1], 0.16]
                renderer.update_scene(data, camera=cam)
                snapshots.append({
                    "t": t,
                    "x": float(pos[0]),
                    "y": float(pos[1]),
                    "roll": float(roll_deg),
                    "img": renderer.render().copy(),
                })

            if pos[0] >= 3.0 and reached_time is None:
                reached_time = t
                if not snap_pending:
                    break

    if renderer is not None:
        renderer.close()

    traj_x = np.array(traj_x)
    traj_y = np.array(traj_y)
    d_max_cm = float(np.max(np.abs(traj_y)) * 100.0) if len(traj_y) else float("nan")
    d_rel_pct = d_max_cm / 300.0 * 100.0
    return dict(
        condition=condition,
        controller=ctrl.name,
        reached=reached_time is not None,
        time_s=reached_time if reached_time is not None else max_T,
        final_x=float(traj_x[-1]) if len(traj_x) else 0.0,
        max_dev_cm=d_max_cm,
        d_rel_pct=d_rel_pct,
        roll_rms_deg=float(np.sqrt(np.mean(np.array(traj_roll) ** 2))),
        pitch_rms_deg=float(np.sqrt(np.mean(np.array(traj_pitch) ** 2))),
        t=np.array(traj_t), x=traj_x, y=traj_y,
        roll=np.array(traj_roll), pitch=np.array(traj_pitch),
        v=np.array(traj_v), steps=np.array(traj_steps),
        snapshots=snapshots,
    )


def save_3d_snapshots(stones_snaps, veg_snaps, out_path):
    """生成 2×3 MuJoCo 3D 快照对比图（5 cm 石块 & 30% 水草，CAD 实机装配体渲染）"""
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(2, 3, figsize=(15.0, 7.2), dpi=160)
    rows = [("5 cm Stones", stones_snaps), ("30% Vegetation", veg_snaps)]
    for ri, (label, snaps) in enumerate(rows):
        for ci in range(3):
            ax = axes[ri, ci]
            if ci < len(snaps):
                s = snaps[ci]
                ax.imshow(s["img"])
                ax.set_title(
                    f"{label} | t={s['t']:.1f}s, x={s['x']:.2f}m, roll={s['roll']:+.1f}°",
                    fontsize=10.5,
                )
            ax.axis("off")
    fig.suptitle(
        "WetlandSentinel (CAD Assembly) — MuJoCo 3D Shallow-Water (15 cm) Simulation Snapshots (Fixed SIL Controller)",
        fontsize=13,
        y=0.98,
    )
    plt.tight_layout(rect=[0, 0, 1, 0.95])
    plt.savefig(out_path)
    plt.close(fig)


if __name__ == "__main__":
    import json
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    out_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)), "results")
    os.makedirs(out_dir, exist_ok=True)

    conds = ["no_obstacle", "stones", "vegetation"]
    titles = {"no_obstacle": "No Obstacle (15 cm Water)",
              "stones": "Three 5 cm Stones",
              "vegetation": "Approx. 30% Vegetation"}
    snap_cfg = {
        "stones": [0.5, 4.5, 11.0],
        "vegetation": [0.5, 5.5, 11.0],
    }

    results = {}
    snaps_by_cond = {}
    fig, axes = plt.subplots(2, 3, figsize=(13.5, 6.8), dpi=160)

    print("MuJoCo 3 m 浅水穿越仿真（CAD 实机装配体，Original vs Fixed SIL 控制核）:")
    for ci, cond in enumerate(conds):
        r_old = run_mujoco_trial(LegacyController, condition=cond, seed=42)
        r_new = run_mujoco_trial(
            FirmwareController,
            condition=cond,
            seed=42,
            snapshot_times=snap_cfg.get(cond),
        )
        if cond in snap_cfg:
            snaps_by_cond[cond] = r_new["snapshots"]
        results[cond] = {
            "original": {k: r_old[k] for k in ["reached", "time_s", "final_x", "max_dev_cm", "d_rel_pct", "roll_rms_deg"]},
            "fixed":    {k: r_new[k] for k in ["reached", "time_s", "final_x", "max_dev_cm", "d_rel_pct", "roll_rms_deg"]},
        }
        print(f"\n[{cond}]")
        print(f"  Original: reached={r_old['reached']}  t={r_old['time_s']:.2f}s  "
              f"max_dev={r_old['max_dev_cm']:.2f}cm ({r_old['d_rel_pct']:.2f}%)  roll_rms={r_old['roll_rms_deg']:.2f}°")
        print(f"  Fixed   : reached={r_new['reached']}  t={r_new['time_s']:.2f}s  "
              f"max_dev={r_new['max_dev_cm']:.2f}cm ({r_new['d_rel_pct']:.2f}%)  roll_rms={r_new['roll_rms_deg']:.2f}°")

        ax_top = axes[0, ci]
        ax_top.plot(r_old["x"], r_old["y"] * 100.0, "--", color="#d62728", lw=1.4, label="Original")
        ax_top.plot(r_new["x"], r_new["y"] * 100.0, color="#1f77b4", lw=2.0, label="Fixed (SIL)")
        ax_top.axhline(0, color="k", ls=":", lw=0.8)
        ax_top.set_title(titles[cond])
        ax_top.set_xlabel("Forward X (m)"); ax_top.set_ylabel("Lateral Y (cm)")
        ax_top.grid(alpha=0.3); ax_top.legend(fontsize=8)

        ax_bot = axes[1, ci]
        ax_bot.plot(r_old["t"], r_old["roll"], "--", color="#d62728", lw=1.3, label="Original Roll")
        ax_bot.plot(r_new["t"], r_new["roll"], color="#1f77b4", lw=1.8, label="Fixed Roll")
        ax_bot.axhline(0, color="k", ls=":", lw=0.8)
        ax_bot.set_xlabel("Time (s)"); ax_bot.set_ylabel("Roll Angle (deg)")
        ax_bot.grid(alpha=0.3); ax_bot.legend(fontsize=8)

    plt.tight_layout()
    plt.savefig(os.path.join(out_dir, "mujoco_wetland_3m_trials.png"))
    plt.close(fig)

    save_3d_snapshots(
        snaps_by_cond["stones"],
        snaps_by_cond["vegetation"],
        os.path.join(out_dir, "mujoco_3d_snapshots.png"),
    )

    with open(os.path.join(out_dir, "mujoco_metrics.json"), "w") as f:
        json.dump(results, f, indent=2)
    print("\nSaved MuJoCo figures (trials + 3D CAD snapshots) and metrics to:", out_dir)
