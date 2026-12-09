"""
plant.py — WetlandSentinel 物理模型（解耦的两轴模型，用于 PID 快/准/稳评估）

坐标系与论文 Fig.1 一致：x_b 前进方向，y_b 沿椭球长轴，z_b 向上。
外壳绕 y_b 旋转实现滚动；内部机架（摆锤）绕 y_b 的偏角为 pitch θ；
配重沿 y_b 平移产生绕 x_b 的力矩，整机绕 x_b 的倾角为 roll φ。

(1) Pitch / 驱动轴：摆锤驱动滚动体（外壳截面为圆，半径 R = 0.21 m）
    拉格朗日方程（ψ 外壳转角，x = Rψ；θ 机架偏角，θ>0 机架顶部前倾）：
        A ψ'' - B cosθ θ'' + B sinθ θ'^2 = τ_s - τ_res(ψ') - τ_dist
        -B cosθ ψ'' + C θ''  + m_p g l sinθ = -τ_s
    A = (M_s+m_p)R^2 + I_s，B = m_p R l，C = m_p l^2 + I_p
    τ_s：电机经 1:10 三级齿轮作用在外壳上的力矩（反力矩作用在机架上）
    直流减速电机：τ_gm = τ_stall·V/V_nom − (τ_stall/ω_nl)·ω_gm，ω_gm = N(ψ'−θ')

(2) Roll 轴：配重转向（论文式 (1) |τ| = m_c g |y_c cosφ|）
        I_r φ'' = −K_r sinφ − c_r φ' + m_c g y_c cosφ + M g ρ sinα + τ_d(t)
    陆地：K_r = M g (ρ − h)，ρ = b²/c 为椭球在 y–z 截面底部曲率半径；α 为横向坡度
    水中：K_r = M g GM（静水恢复力矩），阻尼更大

传感器：MPU6050（DLPF 21 Hz 一阶近似 + 白噪声 + 残余零偏），比力含线加速度；
编码器：减速电机输出轴 CPR，50 ms 窗口测速（与固件一致）。

注意：论文未给出的机械参数（配重质量、齿条行程、质心高度、电机参数等）为
工程估计值，集中在 DEFAULTS 中，可按实物修改；run_pid_sim.py 还会对这些
参数做 ±范围的鲁棒性（蒙特卡洛）分析。
"""
import math
import numpy as np

G = 9.81

DEFAULTS = dict(
    # ---- 论文给出的参数 ----
    M=13.0,            # 整机质量 kg (Table I)
    R=0.21,            # 外壳截面半径 m（420 mm）
    b_major=0.32,      # 长轴半长 m（640 mm）
    N_gear=10.0,       # 输出/输入速比 1:10
    steps_per_rev=800, # 4 细分
    # ---- 估计参数（论文未给出）----
    m_p=9.0,           # 内部机架（摆锤）质量 kg
    l_p=0.07,          # 摆锤质心到转轴距离 m
    I_p=0.08,          # 摆锤绕自身质心转动惯量 kg m^2
    I_s=0.116,         # 外壳绕 y_b 转动惯量 kg m^2（薄壳 ~2/3 M_s R^2）
    tau_stall=2.0,     # 减速电机输出轴堵转力矩 N m @12 V
    w_nl=31.4,         # 减速电机输出轴空载转速 rad/s (300 rpm)
    eta=0.8,           # 齿轮效率
    gm_coulomb=0.05,   # 减速电机输出轴库仑摩擦 N m
    enc_cpr=1320,      # 编码器在减速电机输出轴的 counts/rev（11PPR×4×30）
    m_c=3.0,           # 配重（滑块+电池）质量 kg
    mm_per_step=0.118, # 齿条每步位移 mm（20T 模数1.5 齿轮 / 800 步）
    h_cg=0.12,         # 整机质心离地高度 m（陆地）
    GM_water=0.05,     # 水中横摇稳心高 m
    I_r_land=0.75, I_r_water=0.70,
    zeta_r_land=0.15, zeta_r_water=0.30,
    c_rr=0.02,         # 陆地滚动阻力系数
    b_roll_land=0.3,   # 陆地粘性滚动阻尼 N m s
    c_water=1.2,       # 水中桨叶二次阻力 N m s^2
    b_roll_water=1.0,  # 水中线性阻尼 N m s
    # ---- 传感器 ----
    acc_noise=0.04, gyro_noise=0.003, gyro_bias=0.002, dlpf_hz=21.0,
)


class Plant:
    def __init__(self, env="land", seed=0, **over):
        p = dict(DEFAULTS); p.update(over)
        self.p = p
        self.env = env
        self.rng = np.random.default_rng(seed)
        M, R = p["M"], p["R"]
        self.M_s = M - p["m_p"]
        self.A = M * R ** 2 + p["I_s"]
        self.B = p["m_p"] * R * p["l_p"]
        self.C = p["m_p"] * p["l_p"] ** 2 + p["I_p"]
        rho = p["b_major"] ** 2 / R           # 底部曲率半径 b^2/c
        self.rho = rho
        if env == "land":
            self.K_r = M * G * (rho - p["h_cg"])
            self.I_r = p["I_r_land"]; z = p["zeta_r_land"]
        else:
            self.K_r = M * G * p["GM_water"]
            self.I_r = p["I_r_water"]; z = p["zeta_r_water"]
        self.c_r = 2 * z * math.sqrt(self.K_r * self.I_r)
        # 状态：ψ, ψ', θ, θ', φ, φ'
        self.x = np.zeros(6)
        self.steps = 0
        self.pwm = 0.0
        self.slope = 0.0          # 横向坡度 α [rad]
        self.tau_roll_dist = 0.0  # 外部 roll 扰动力矩
        self.tau_drive_dist = 0.0 # 外部驱动轴扰动力矩（障碍）
        self.vib = 0.0            # 振动加速度幅值（越障）
        self.enc_count = 0.0
        self.bias = self.rng.normal(0, p["gyro_bias"], 3)
        self.flt = None
        self.last_acc_fwd = 0.0

    # ---------------------------------------------------------------- 动力学
    def motor_torque_shell(self, psid, thd):
        p = self.p
        V = np.clip(self.pwm, -255, 255) / 255.0
        w_gm = p["N_gear"] * (psid - thd)
        tau_gm = p["tau_stall"] * V - p["tau_stall"] / p["w_nl"] * w_gm
        tau_gm -= p["gm_coulomb"] * math.tanh(w_gm / 0.5)
        return p["N_gear"] * p["eta"] * tau_gm

    def resist(self, psid):
        p = self.p
        if self.env == "land":
            return p["c_rr"] * p["M"] * G * p["R"] * math.tanh(psid / 0.05) + p["b_roll_land"] * psid
        return p["c_water"] * psid * abs(psid) + p["b_roll_water"] * psid

    def deriv(self, x):
        p = self.p
        psi, psid, th, thd, ph, phd = x
        tau_s = self.motor_torque_shell(psid, thd)
        Qpsi = tau_s - self.resist(psid) - self.tau_drive_dist - self.B * math.sin(th) * thd ** 2
        Qth = -tau_s - p["m_p"] * G * p["l_p"] * math.sin(th)
        c = math.cos(th)
        Mm = np.array([[self.A, -self.B * c], [-self.B * c, self.C]])
        psidd, thdd = np.linalg.solve(Mm, [Qpsi, Qth])
        yc = self.steps * p["mm_per_step"] * 1e-3
        phdd = (-self.K_r * math.sin(ph) - self.c_r * phd + p["m_c"] * G * yc * math.cos(ph)
                + p["M"] * G * self.rho * math.sin(self.slope) + self.tau_roll_dist) / self.I_r
        return np.array([psid, psidd, thd, thdd, phd, phdd])

    def step(self, dt):
        x = self.x
        k1 = self.deriv(x); k2 = self.deriv(x + 0.5 * dt * k1)
        k3 = self.deriv(x + 0.5 * dt * k2); k4 = self.deriv(x + dt * k3)
        dx = (k1 + 2 * k2 + 2 * k3 + k4) / 6.0
        self.last_acc_fwd = dx[1] * self.p["R"]
        self.x = x + dt * dx
        # 编码器（减速电机输出轴相对转角）
        self.enc_count += self.p["N_gear"] * (self.x[1] - self.x[3]) * dt * self.p["enc_cpr"] / (2 * math.pi)

    # ---------------------------------------------------------------- 传感器
    def imu(self, dt):
        """返回 MPU6050 读数 (gx,gy,gz [rad/s], ax,ay,az [m/s^2])，含 DLPF、噪声、零偏残差"""
        p = self.p
        psi, psid, th, thd, ph, phd = self.x
        a = self.last_acc_fwd
        u = a * math.cos(th) - G * math.sin(th)
        v = a * math.sin(th) + G * math.cos(th)
        acc = np.array([u, v * math.sin(ph), v * math.cos(ph)])
        acc += self.vib * self.rng.normal(0, 1, 3)
        gyr = np.array([phd, thd, 0.0])
        raw = np.concatenate([gyr, acc])
        if self.flt is None:
            self.flt = raw.copy()
        alpha = 1 - math.exp(-2 * math.pi * p["dlpf_hz"] * dt)
        self.flt += alpha * (raw - self.flt)
        g = self.flt[:3] + self.bias + self.rng.normal(0, p["gyro_noise"], 3)
        ac = self.flt[3:] + self.rng.normal(0, p["acc_noise"], 3)
        return g, ac

    def encoder_count(self):
        return int(math.floor(self.enc_count))

    # ---------------------------------------------------------------- 便捷量
    @property
    def speed(self):        # m/s
        return self.x[1] * self.p["R"]

    @property
    def roll_deg(self):
        return math.degrees(self.x[4])

    @property
    def pitch_deg(self):
        return math.degrees(self.x[2])

    def pwm_equiv_speed_of(self, v_mps):
        """把线速度 (m/s) 换算成固件中的 PWM 当量速度"""
        w_gm = self.p["N_gear"] * v_mps / self.p["R"]
        return w_gm / self.p["w_nl"] * 255.0

    @property
    def cps_at_full_pwm(self):
        return self.p["w_nl"] * self.p["enc_cpr"] / (2 * math.pi)

    def roll_authority_deg(self):
        """配重移到极限 600 步时可产生的稳态 roll 角"""
        p = self.p
        m = p["m_c"] * G * 600 * p["mm_per_step"] * 1e-3
        return math.degrees(math.asin(min(1.0, m / self.K_r)))
