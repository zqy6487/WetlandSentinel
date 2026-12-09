"""
legacy.py — 原始固件 NEW_BALL_MAX_8.30.1.ino（修复前）控制逻辑的逐行 Python 移植，
仅用于"修复前 / 修复后"对比仿真。保留了原代码中的全部缺陷：
  L1 Kalman：陀螺 rad/s 直接积分进以 deg 为单位的状态，三角函数把 deg 当 rad，gz 未去零偏，roll 用 atan
  L2 PID 积分使用传感器循环 dt 而非控制周期
  L3 模糊隶属度覆盖不一致；有符号 f 直接缩放增益（e<0 时增益减小甚至为负）
  L4 pitch 环 e = pitch − ref 却用 edot = −ω_y（微分符号相反）；补偿按 pitch 正负分支二次取反
  L5 速度环 PWM 与 counts/s 量纲混用、abs(PID 输出)、后退时编码器方向翻转
  L6 步进每周期至少 1 步、单阈值死区
"""
import math

NB, NS, ZO, PS, PB = -2, -1, 0, 1, 2
RULE = [[NB, NB, NB, NS, ZO], [NB, NB, NS, ZO, PS], [NB, NS, ZO, PS, PB],
        [NS, ZO, PS, PB, PB], [ZO, PS, PB, PB, PB]]
R2D = 57.29578


def clamp(x, lo, hi):
    return lo if x < lo else hi if x > hi else x


def membership_legacy(x, rng):
    n = clamp(x / rng, -1.0, 1.0)
    m = [0.0] * 5
    if n <= -1.0: m[0] = 1.0
    elif -1.0 < n < -0.5: m[0] = (-0.5 - n) / 0.5
    if -0.75 < n < -0.25: m[1] = (n + 0.75) / 0.25 if n <= -0.5 else (-0.25 - n) / 0.25
    if -0.5 < n < 0.5: m[2] = (n + 0.5) / 0.5 if n <= 0 else (0.5 - n) / 0.5
    if 0.25 < n < 0.75: m[3] = (n - 0.25) / 0.25 if n <= 0.5 else (0.75 - n) / 0.25
    if 0.5 <= n < 1.0: m[4] = (n - 0.5) / 0.5
    elif n >= 1.0: m[4] = 1.0
    return m


def fuzzy_legacy(e, er, eR=8.0, rR=4.0):
    if abs(e) < eR * 0.3: e = e * (1.0 + (0.3 * eR - abs(e)) / (0.3 * eR) * 0.5)
    if abs(er) < rR * 0.3: er = er * (1.0 + (0.3 * rR - abs(er)) / (0.3 * rR) * 0.5)
    me, mr = membership_legacy(e, eR), membership_legacy(er, rR)
    out = [0.0] * 5
    for i in range(5):
        for j in range(5):
            w = me[i] * mr[j]
            o = RULE[i][j] + 2
            out[o] = max(out[o], w)
    c = [-1.0, -0.4, 0.0, 0.4, 1.0]
    s = sum(out)
    if s <= 0: return 0.0
    r = sum(ci * oi for ci, oi in zip(c, out)) / s
    if abs(r) < 0.2: r *= (1.0 + (0.2 - abs(r)) / 0.2 * 0.3)
    return r


class LegacyController:
    name = "original"

    def __init__(self, **params):
        self.KP_A, self.KI_A, self.KD_A = 1.0, 0.05, 0.0
        self.KP_T, self.KI_T, self.KD_T = 2.0, 0.2, 0.02
        self.KP_R, self.KI_R, self.KD_R = 10.0, 0.1, 4.0
        self.fuzzy = True
        self.k_roll = self.k_pitch = 0.0
        self.P = [1.0, 1.0]
        self.gx = self.gy = 0.0
        self.sensor_dt = 0.0025
        self.motorState = 0; self.targetSpeed = 0; self.dcPid = True; self.stepPid = False
        self.targetRoll = 0.0
        self.angleIntegral = self.angleDerivative = self.angleComp = 0.0
        self.integralA = self.derivA = self.lastErrA = self.pidA = 0.0
        self.motorSpeed = 0
        self.rollIntegral = self.rollDerivative = self.rollOut = 0.0
        self.pending_steps = 0
        self.pos = 0
        self.speedSetpoint = 0.0
        for k, v in params.items(): self.set(k, v)

    # ---- 参数接口（与 FirmwareController 对齐）----
    def set(self, k, v):
        if k == "motorDir": self.motorState = {0: 0, 1: 1, -1: 2}[int(v)]
        elif k == "targetSpeed": self.targetSpeed = v
        elif k == "targetRoll": self.targetRoll = v
        elif k == "fuzzy": self.fuzzy = bool(v)
        elif k == "dcPid": self.dcPid = bool(v)
        elif k == "stepPid": self.stepPid = bool(v)
        elif k in ("kpR", "kiR", "kdR", "kpT", "kiT", "kdT", "kpA", "kiA"):
            setattr(self, {"kpR": "KP_R", "kiR": "KI_R", "kdR": "KD_R", "kpT": "KP_T", "kiT": "KI_T",
                           "kdT": "KD_T", "kpA": "KP_A", "kiA": "KI_A"}[k], v)

    def get(self, k):
        if k == "roll": return self.k_roll
        if k == "pitch": return self.k_pitch
        if k == "pwm": return self.motorSpeed * (1 if self.motorState == 1 else -1 if self.motorState == 2 else 0)
        if k == "pos": return self.pos
        if k == "rollOut": return self.rollOut
        if k == "speedSetpoint": return self.speedSetpoint
        if k == "angleComp": return self.angleComp
        return 0.0

    # ---- L1：原 Kalman（单位混用）----
    def sensor(self, g, a, dt):
        gx, gy, gz = g
        ax, ay, az = a
        self.gx, self.gy, self.sensor_dt = gx, gy, dt
        roll_v = gx + (math.sin(self.k_pitch) * math.sin(self.k_roll) / math.cos(self.k_pitch)) * gy \
            + (math.sin(self.k_pitch) * math.cos(self.k_roll) / math.cos(self.k_pitch)) * gz
        pitch_v = math.cos(self.k_roll) * gy - math.sin(self.k_roll) * gz
        gr = self.k_roll + dt * roll_v
        gp = self.k_pitch + dt * pitch_v
        self.P[0] += 0.0025; self.P[1] += 0.0025
        k0 = self.P[0] / (self.P[0] + 0.3); k1 = self.P[1] / (self.P[1] + 0.3)
        acc_roll = math.atan(ay / az) * R2D
        acc_pitch = -math.atan(ax / math.sqrt(ay * ay + az * az)) * R2D
        self.k_roll = gr + k0 * (acc_roll - gr)
        self.k_pitch = gp + k1 * (acc_pitch - gp)
        self.P[0] *= (1 - k0); self.P[1] *= (1 - k1)

    def control(self, speed_meas_pwm, cps_legacy, dt_ctrl):
        dt = self.sensor_dt          # L2
        # ---------------- DC ----------------
        if self.dcPid and self.motorState != 0:
            pitch = self.k_pitch
            ae = pitch - 0.0
            if abs(ae) < 1.5:
                self.angleIntegral = 0; self.angleComp = 0
            else:
                er = -self.gy                                   # L4
                self.angleIntegral = clamp(self.angleIntegral + ae * dt, -30, 30)
                self.angleDerivative = 0.7 * self.angleDerivative + 0.3 * er
                if self.fuzzy:
                    f = fuzzy_legacy(ae, er)
                    out = self.KP_T * (1 + 1.2 * f) * ae + self.KI_T * (1 + 0.08 * f) * self.angleIntegral \
                        + self.KD_T * (1 + 0.15 * f) * self.angleDerivative
                else:
                    out = self.KP_T * ae + self.KI_T * self.angleIntegral + self.KD_T * self.angleDerivative
                self.angleComp = clamp(out, -80, 80)
            if self.motorState == 1:
                sp = self.targetSpeed + self.angleComp if pitch > 0 else self.targetSpeed - self.angleComp
                sp = clamp(int(sp), 0, 255)
            else:
                sp = -self.targetSpeed - self.angleComp if pitch > 0 else -self.targetSpeed + self.angleComp
                sp = clamp(int(sp), -255, 0)
            self.speedSetpoint = sp
            enc = cps_legacy                                     # L5（counts/s，后退时符号被翻转）
            e = sp - enc
            if abs(e) < 50:
                self.integralA = clamp(self.integralA + e * dt, -100, 100)
            else:
                self.integralA = 0
            self.derivA = 0.6 * self.derivA + 0.4 * (e - self.lastErrA) / dt
            self.pidA = self.KP_A * e + self.KI_A * self.integralA + self.KD_A * self.derivA
            self.lastErrA = e
            desired = int(clamp(abs(self.pidA), 0, 255))           # L5 abs()
            if desired > self.motorSpeed: self.motorSpeed = min(desired, self.motorSpeed + 20)
            else: self.motorSpeed = max(desired, self.motorSpeed - 20)
        elif self.motorState != 0:
            self.motorSpeed = int(self.targetSpeed)
        else:
            self.motorSpeed = 0
        # ---------------- Stepper ----------------
        if self.stepPid:
            e = self.targetRoll - self.k_roll
            if abs(e) < 1.5:
                self.rollIntegral = 0; self.rollOut = 0
            else:
                er = -self.gx
                self.rollIntegral = clamp(self.rollIntegral + e * dt, -30, 30)
                self.rollDerivative = 0.7 * self.rollDerivative + 0.3 * er
                if self.fuzzy:
                    f = fuzzy_legacy(e, er)
                    out = self.KP_R * (1 + 1.2 * f) * e + self.KI_R * (1 + 0.08 * f) * self.rollIntegral \
                        + self.KD_R * (1 + 0.15 * f) * self.rollDerivative
                else:
                    out = self.KP_R * e + self.KI_R * self.rollIntegral + self.KD_R * self.rollDerivative
                self.rollOut = clamp(out, -180, 180)
            if abs(self.rollOut) > 0.5:                            # L6
                d = 1 if self.rollOut > 0 else -1
                if not ((d > 0 and self.pos >= 600) or (d < 0 and self.pos <= -600)):
                    n = int(clamp(abs(self.rollOut) * 5 / 1000 * (800 / 360.0), 1, 20))
                    for _ in range(n):
                        if (d > 0 and self.pos >= 600) or (d < 0 and self.pos <= -600): break
                        self.pos = clamp(self.pos + d, -600, 600)
                        self.pending_steps += d

    def stepgen(self, n, tick):
        s = self.pending_steps; self.pending_steps = 0
        return s

    def setpos(self, pos):
        self.pos = pos
