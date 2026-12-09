/*
 * WetlandControl.h  —  WetlandSentinel 控制算法核心（与硬件无关）
 * ---------------------------------------------------------------------------
 * 本文件只包含纯 C++ 数学/控制代码，不依赖 Arduino API：
 *   - ESP32 主控固件 (NEW_BALL_MAX_8.30.1.ino) 直接 #include 本文件；
 *   - 上位机仿真 (simulation/) 将同一文件编译为动态库进行软件在环 (SIL) 仿真。
 * 因此仿真中运行的控制律与烧录到机器人上的控制律逐字一致。
 *
 * 对应论文 Sec. III-D (Edge Processing and Control)：
 *   - Kalman 姿态融合 [Welch & Bishop]
 *   - 5x5 模糊规则表 (Table II)，乘积推理、max 聚合、加权平均解模糊，
 *     输出中心 {-1,-0.4,0,0.4,1}；输入归一化尺度 8 deg 与 4 rad/s
 *   - 增益调度 Kp* = Kp(1+1.2f), Ki* = Ki(1+0.08f), Kd* = Kd(1+0.15f)
 *   - I_k = clip(I_{k-1} + e_k dt, -30, 30),  d_k = 0.7 d_{k-1} + 0.3 edot_k
 *   - u_k = Kp* e_k + Ki* I_k + Kd* d_k                       (论文式 (2))
 *
 * 单位约定（全部显式写出，修复原代码中 rad / deg 混用的问题）：
 *   角度 [deg]，陀螺角速度输入 [rad/s]（Adafruit_MPU6050 输出单位），
 *   加速度 [m/s^2]，时间 [s]。
 */
#ifndef WETLAND_CONTROL_H
#define WETLAND_CONTROL_H

#include <math.h>
#include <stdint.h>

namespace wsc {

static const float kRad2Deg = 57.29577951308232f;
static const float kDeg2Rad = 0.017453292519943295f;

inline float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }
inline float signf(float x) { return x >= 0.0f ? 1.0f : -1.0f; }

/* ===========================================================================
 * 1. 姿态 Kalman 滤波（每轴标量 KF：陀螺仪预测 + 加速度计观测）
 * ---------------------------------------------------------------------------
 * 状态 x = [roll, pitch] (deg)。
 * 预测：x^- = x + dt * EulerRate(gyro)，其中 ZYX 欧拉角速度运动学
 *        rollRate  = p + sin(r) tan(p) q + cos(r) tan(p) r_z
 *        pitchRate = cos(r) q - sin(r) r_z
 *       （三角函数使用弧度；结果再换算为 deg/s，修复原代码单位错误）
 * P^- = P + Qc*dt   （过程噪声按 dt 缩放，Qc 单位 deg^2/s）
 * K   = P^- / (P^- + R)
 * 观测 roll_acc = atan2(ay, az)，pitch_acc = atan2(-ax, sqrt(ay^2+az^2))
 * x^+ = x^- + K (z - x^-)，P^+ = (1-K) P^-
 * Qc = 1.0 deg^2/s 在 2.5 ms 采样时等价于原固件每步 Q = 0.0025 deg^2；R = 0.3 deg^2。
 * =========================================================================== */
struct AttitudeKF {
  float roll = 0.0f, pitch = 0.0f;   // 后验估计 [deg]
  float P_roll = 1.0f, P_pitch = 1.0f;
  float Qc = 1.0f;                   // [deg^2/s]
  float R = 0.3f;                    // [deg^2]
  float accRoll = 0.0f, accPitch = 0.0f;  // 最近一次观测 [deg]（调试用）

  void reset(float roll0 = 0.0f, float pitch0 = 0.0f) {
    roll = roll0; pitch = pitch0; P_roll = 1.0f; P_pitch = 1.0f;
  }

  // gx, gy, gz: 已去零偏角速度 [rad/s]；ax, ay, az: 加速度 [m/s^2]；dt [s]
  void update(float gx, float gy, float gz, float ax, float ay, float az, float dt) {
    if (!(dt > 0.0f) || dt > 0.1f) dt = 0.0025f;   // 防止异常 dt（例如校准后首帧）
    const float r = roll * kDeg2Rad, p = pitch * kDeg2Rad;
    float cp = cosf(p);
    if (fabsf(cp) < 0.05f) cp = (cp >= 0.0f ? 0.05f : -0.05f);   // 万向锁保护
    const float tp = sinf(p) / cp;
    const float rollRate  = (gx + sinf(r) * tp * gy + cosf(r) * tp * gz) * kRad2Deg;  // deg/s
    const float pitchRate = (cosf(r) * gy - sinf(r) * gz) * kRad2Deg;                // deg/s

    const float rollPred  = roll  + dt * rollRate;
    const float pitchPred = pitch + dt * pitchRate;
    P_roll  += Qc * dt;
    P_pitch += Qc * dt;

    // 自适应观测噪声：当合加速度 ||a|| 偏离重力 g（加减速或越障冲击）时增大 R_eff，
    // 自动降低加速度计权重、信赖陀螺仪短期积分，防止冲击污染姿态估计。
    const float aNorm = sqrtf(ax * ax + ay * ay + az * az);
    const float gDev  = (aNorm - 9.80665f) / 9.80665f;
    const float rEff  = R * (1.0f + 80.0f * gDev * gDev);

    const float kR = P_roll  / (P_roll  + rEff);
    const float kP = P_pitch / (P_pitch + rEff);

    accRoll  = atan2f(ay, az) * kRad2Deg;
    accPitch = atan2f(-ax, sqrtf(ay * ay + az * az)) * kRad2Deg;

    roll  = rollPred  + kR * (accRoll  - rollPred);
    pitch = pitchPred + kP * (accPitch - pitchPred);
    P_roll  *= (1.0f - kR);
    P_pitch *= (1.0f - kP);
  }
};

/* ===========================================================================
 * 2. 模糊增益调度器（论文 Table II）
 * ---------------------------------------------------------------------------
 * 修复点：
 *  (a) 隶属度函数改为均匀三角形划分（峰值 -1,-0.5,0,0.5,1，半宽 0.5，
 *      两端为肩形），任意输入的隶属度之和恒为 1（Ruspini 划分），
 *      原代码 NS/PS 半宽 0.25 而 ZO 半宽 0.5，覆盖不一致且存在平台区。
 *  (b) 对称调度：Table II 规则表关于原点反对称 R(-i,-j) = -R(i,j)。
 *      原代码直接用有符号输出 f 缩放增益，导致 e<0 时 Kp* 被削弱甚至变负
 *      （f=-1 时 Kp* = -0.2Kp，形成正反馈）。正确做法是以 (|e|, sgn(e)·edot)
 *      作为推理输入，使 f 成为 e 的偶函数：误差发散 (e·edot>0) 时增大增益，
 *      误差收敛时减小增益，且对正负误差完全对称。
 *  (c) 增益缩放因子下限 kMinGainFactor，保证 K* > 0（闭环符号永不翻转）。
 * 近零增强：|x| < 30% 量程时输入最多放大 50%；|f| < 0.2 时输出最多放大 30%
 * （两个增强函数均连续且单调，见 enhance()）。
 * =========================================================================== */
enum { NB = -2, NS = -1, ZO = 0, PS = 1, PB = 2 };

struct FuzzyScheduler {
  float errorRange = 8.0f;       // e 归一化尺度 [deg]
  float rateRange  = 4.0f;       // edot 归一化尺度 [rad/s]（与论文一致）
  float lastF = 0.0f;

  static int rule(int i, int j) {
    static const int8_t R[5][5] = {
      {NB, NB, NB, NS, ZO},
      {NB, NB, NS, ZO, PS},
      {NB, NS, ZO, PS, PB},
      {NS, ZO, PS, PB, PB},
      {ZO, PS, PB, PB, PB}};
    return R[i][j];
  }

  // 近零增强：连续、单调（导数在边界处为 0.5 > 0）
  static float enhance(float x, float range) {
    const float b = 0.3f * range;
    const float ax = fabsf(x);
    if (ax < b) return x * (1.0f + (b - ax) / b * 0.5f);
    return x;
  }

  // 均匀三角形划分，xn 已归一化到 [-1, 1]
  static void membership(float xn, float mu[5]) {
    xn = clampf(xn, -1.0f, 1.0f);
    for (int k = 0; k < 5; ++k) {
      const float c = -1.0f + 0.5f * k;
      float m = 1.0f - fabsf(xn - c) / 0.5f;
      mu[k] = m > 0.0f ? m : 0.0f;
    }
  }

  // 原始（有符号）推理 F(e, edot)，与论文描述的推理流程完全一致
  float inferSigned(float e, float edot) const {
    float muE[5], muR[5], outS[5] = {0, 0, 0, 0, 0};
    membership(enhance(e, errorRange) / errorRange, muE);
    membership(enhance(edot, rateRange) / rateRange, muR);
    for (int i = 0; i < 5; ++i)
      for (int j = 0; j < 5; ++j) {
        const float w = muE[i] * muR[j];                 // 乘积推理
        const int o = rule(i, j) + 2;
        if (w > outS[o]) outS[o] = w;                     // max 聚合
      }
    static const float centers[5] = {-1.0f, -0.4f, 0.0f, 0.4f, 1.0f};
    float num = 0.0f, den = 0.0f;
    for (int k = 0; k < 5; ++k) { num += centers[k] * outS[k]; den += outS[k]; }
    if (den <= 1e-9f) return 0.0f;
    float f = num / den;                                  // 加权平均解模糊
    const float af = fabsf(f);
    if (af < 0.2f) f *= (1.0f + (0.2f - af) / 0.2f * 0.3f);
    return f;
  }

  // 对称增益调度量 f(e, edot) = F(|e|, sgn(e)·edot)
  float infer(float e, float edot) {
    const float s = signf(e);
    lastF = inferSigned(s * e, s * edot);
    return lastF;
  }
};

/* ===========================================================================
 * 3. 模糊增益调度 PID（姿态环：pitch 与 roll 共用此结构）
 * ---------------------------------------------------------------------------
 * 误差统一定义 e = ref - y，edot(g) = -omega（陀螺仪角速度，rad/s），
 * 与论文 "edot = -omega_y (pitch), -omega_x (roll)" 一致。
 * 原代码 pitch 环定义 e = pitch - ref 却仍用 edot = -omega_y，微分项与模糊输入
 * 符号相反（负阻尼），此处修正。
 * 死区带滞回：|e| > dzEnter 才开始调节，|e| < dzExit 才停止（原代码仅单阈值
 * 1.5 deg，稳态误差恒停在死区边缘 ≈1.5 deg）。
 * 积分抗饱和：积分限幅 ±iLimit（论文 ±30），且输出饱和时停止同向积分。
 * =========================================================================== */
static const float kMinGainFactor = 0.1f;

struct FuzzyPID {
  float kp = 0, ki = 0, kd = 0;
  float iLimit = 30.0f;
  float outLimit = 1e9f;
  float dzEnter = 1.5f, dzExit = 0.5f;   // [deg]
  float dAlpha = 0.5f;                   // 微分低通系数（越大相位滞后越小）
  bool fuzzyEnabled = true;
  bool holdInDeadzone = false;           // 位置型执行器（步进配重）在死区内保持当前输出

  float integ = 0.0f, deriv = 0.0f;
  float out = 0.0f, f = 0.0f;
  float kpEff = 0, kiEff = 0, kdEff = 0;
  bool active = false;

  void reset() { integ = 0; deriv = 0; out = 0; f = 0; active = false; }

  // e [deg]，edotG = -omega [rad/s]，dt [s]
  float update(float e, float edotG, float dt, FuzzyScheduler& fz) {
    deriv = (1.0f - dAlpha) * deriv + dAlpha * edotG;  // 一阶低通（始终更新，避免重新进入时跳变）
    const float ae = fabsf(e);
    if (active) { if (ae < dzExit) active = false; }
    else        { if (ae > dzEnter) active = true; }
    if (!active) {
      f = 0.0f;
      if (!holdInDeadzone) { integ = 0.0f; out = 0.0f; }
      return out;
    }

    if (fuzzyEnabled) f = fz.infer(e, edotG); else f = 0.0f;
    float gp = 1.0f + 1.2f * f, gi = 1.0f + 0.08f * f, gd = 1.0f + 0.15f * f;
    if (gp < kMinGainFactor) gp = kMinGainFactor;
    if (gi < kMinGainFactor) gi = kMinGainFactor;
    if (gd < kMinGainFactor) gd = kMinGainFactor;
    kpEff = kp * gp; kiEff = ki * gi; kdEff = kd * gd;

    const float integNew = clampf(integ + e * dt, -iLimit, iLimit);
    const float uTry = kpEff * e + kiEff * integNew + kdEff * deriv;
    // 条件积分抗饱和：输出饱和且误差使其更饱和时冻结积分
    if (!((uTry > outLimit && e > 0) || (uTry < -outLimit && e < 0))) integ = integNew;
    out = clampf(kpEff * e + kiEff * integ + kdEff * deriv, -outLimit, outLimit);
    return out;
  }
};

/* ===========================================================================
 * 4. 直流电机速度环（PI，Kd = 0）
 * ---------------------------------------------------------------------------
 * 统一使用"PWM 当量速度" v = encoderCPS * 255 / cpsAtFullPwm（有符号），
 * 控制律  pwm = v_sp (前馈) + Kp e + Ki ∫e dt，再做 ±255 限幅和斜率限制。
 * 积分分离 |e| < 50 时积分（保留原设计），并带条件抗饱和。
 * =========================================================================== */
struct SpeedPI {
  float kp = 1.4f, ki = 8.0f;
  float iLimit = 2000.0f;          // [PWM·s]
  float separation = 50.0f;        // 积分分离阈值 [PWM 当量]
  float integ = 0.0f, err = 0.0f, out = 0.0f;
  void reset() { integ = 0; err = 0; out = 0; }
  float update(float sp, float meas, float dt) {
    err = sp - meas;
    const float uP = sp + kp * err;
    if (fabsf(err) < separation) {
      const float integNew = clampf(integ + err * dt, -iLimit, iLimit);
      const float uTry = uP + ki * integNew;
      if (!((uTry > 255.0f && err > 0) || (uTry < -255.0f && err < 0))) integ = integNew;
    }
    out = clampf(uP + ki * integ, -255.0f, 255.0f);
    return out;
  }
};

// PWM 斜率限制（每个控制周期最大变化 maxStep，作用于有符号 PWM，换向必经 0）
inline int slewPwm(int current, float desired, int maxStep) {
  int d = (int)lrintf(clampf(desired, -255.0f, 255.0f));
  if (d > current + maxStep) d = current + maxStep;
  if (d < current - maxStep) d = current - maxStep;
  return d;
}

/* ===========================================================================
 * 5. 步进电机脉冲发生器（DDS 相位累加 + 加速度限制）
 * ---------------------------------------------------------------------------
 * 由固定周期 tick（ESP32 上为 4 kHz esp_timer，仿真中为同频率循环）调用 tick()：
 *   - 位置模式：平滑梯形速度曲线跟踪 targetPos（PID 闭环配重定位 & 手动回零均使用）
 *   - 速度模式：按 rateCmd [steps/s] 匀速运动
 *   - 软限位：仅禁止向限位外继续运动，允许从上电 -650 向内回零
 * tick() 返回 +1/-1/0 表示本次是否输出一个 STEP 脉冲及方向。
 * =========================================================================== */
struct StepGen {
  volatile int32_t pos = 0;        // 当前步数（相对零点）
  float rate = 0.0f;               // 当前步频 [steps/s]（有符号）
  float rateCmd = 0.0f;            // 速度模式指令
  float phase = 0.0f;
  float accel = 15000.0f;          // [steps/s^2]
  float maxRate = 2500.0f;         // [steps/s]
  int32_t minPos = -600, maxPos = 600;
  bool posMode = false;
  int32_t targetPos = 0;
  float posModeRate = 2200.0f;

  void setRate(float r) { posMode = false; rateCmd = clampf(r, -maxRate, maxRate); }
  void moveTo(int32_t t, float r) { posMode = true; targetPos = t; posModeRate = clampf(fabsf(r), 1.0f, maxRate); }
  bool busy() const { return posMode && (pos != targetPos || fabsf(rate) > 1.0f); }
  void stop() { posMode = false; rateCmd = 0.0f; rate = 0.0f; phase = 0.0f; }

  int tick(float tickDt) {
    float want;
    if (posMode) {
      const float dist = (float)(targetPos - pos);
      const float vStop = sqrtf(2.0f * accel * fabsf(dist));
      float vmax = posModeRate < vStop ? posModeRate : vStop;
      want = (dist == 0.0f) ? 0.0f : signf(dist) * vmax;
    } else {
      want = rateCmd;
    }
    const float dv = accel * tickDt;
    if (want > rate + dv) rate += dv; else if (want < rate - dv) rate -= dv; else rate = want;

    if ((rate > 0 && pos >= maxPos && !(posMode && targetPos > pos)) ||
        (rate < 0 && pos <= minPos && !(posMode && targetPos < pos))) {
      rate = 0.0f; phase = 0.0f; return 0;
    }
    if (posMode && pos == targetPos && fabsf(rate) <= dv * 2.0f) { rate = 0.0f; phase = 0.0f; return 0; }

    phase += rate * tickDt;
    if (phase >= 1.0f) {
      phase -= 1.0f;
      if (posMode && pos >= targetPos) { phase = 0.0f; return 0; }
      pos = pos + 1; return +1;
    }
    if (phase <= -1.0f) {
      phase += 1.0f;
      if (posMode && pos <= targetPos) { phase = 0.0f; return 0; }
      pos = pos - 1; return -1;
    }
    return 0;
  }
};

/* ===========================================================================
 * 6. 组合控制器参数（v2 仿真优化默认增益；可通过 LoRa 在线修改并 save 保存）
 * =========================================================================== */
struct Gains {
  // pitch 环（模糊 PID + 0.2 s 洗出平衡点，主动阻尼摆动且不拖慢加速）
  float kpT = 1.0f, kiT = 0.1f, kdT = 2.0f;
  // roll 环（2-DOF 位置型步进配重模糊 PID，超调 < 1%，20/20 鲁棒收敛）
  float kpR = 5.2f, kiR = 22.0f, kdR = 98.0f;
  // 速度环（PI，Kd = 0，前/后向 < 1.7 s 稳定、0% 超调）
  float kpA = 1.4f, kiA = 8.0f;
};

/* ===========================================================================
 * 7. 控制器组合（论文 Fig. 4）：pitch→速度 串级 + 2-DOF roll→步进配重位置环
 * =========================================================================== */
struct ControlInputs {
  float roll = 0, pitch = 0;      // [deg]（Kalman 估计）
  float gx = 0, gy = 0;           // 去零偏角速度 [rad/s]
  float speedMeas = 0;            // 有符号 PWM 当量速度
  float dt = 0.005f;              // 实测控制周期 [s]
};

struct Controller {
  Gains g;
  FuzzyScheduler fzPitch, fzRoll;
  FuzzyPID pitchPid, rollPid;
  SpeedPI speedPi;

  // 指令/模式
  bool fuzzyEnabled = true;
  bool dcPidEnabled = true;
  bool stepperPidEnabled = false;
  int motorDir = 0;               // 0 停止, +1 前进, -1 后退
  float targetSpeed = 0;          // [PWM 当量] 幅值
  float targetPitch = 0.0f;       // [deg]
  float targetRoll = 0.0f;        // [deg]
  float pitchWashoutTau = 0.20f;  // [s]；<=0 表示固定参考
  float rollRefTau = 0.38f;       // [s]；2-DOF 设定值一阶平滑，抑制阶跃激励共振
  float stepsPerRev = 800.0f;
  float angleCompLimit = 80.0f;   // ANGLE_COMPENSATION_LIMIT
  float rollOutLimit = 270.0f;    // 步进轴目标角限幅 [deg]，±270° 对应 ±600 步
  int maxPwmStep = 20;            // MAX_ACCELERATION（每 5 ms）

  // 输出/状态
  float pitchEq = 0.0f;
  float rollRefFilt = 0.0f;
  float angleComp = 0.0f, speedSetpoint = 0.0f;
  int pwm = 0;
  float rollOut = 0.0f;           // 步进轴目标位置 [deg]
  int32_t stepTargetPos = 0;      // 步进目标步数 [-600, 600]

  Controller() {
    pitchPid.dzEnter = 0.5f;  pitchPid.dzExit = 0.15f; pitchPid.holdInDeadzone = false; pitchPid.dAlpha = 0.4f;
    rollPid.dzEnter  = 0.20f; rollPid.dzExit  = 0.06f; rollPid.holdInDeadzone  = true;  rollPid.dAlpha  = 0.5f;
    applyGains();
  }

  void applyGains() {
    pitchPid.kp = g.kpT; pitchPid.ki = g.kiT; pitchPid.kd = g.kdT;
    pitchPid.outLimit = angleCompLimit;
    rollPid.kp = g.kpR; rollPid.ki = g.kiR; rollPid.kd = g.kdR;
    rollPid.outLimit = rollOutLimit;
    speedPi.kp = g.kpA; speedPi.ki = g.kiA;
    pitchPid.fuzzyEnabled = fuzzyEnabled; rollPid.fuzzyEnabled = fuzzyEnabled;
  }

  void resetDrive() { pitchPid.reset(); speedPi.reset(); angleComp = 0; speedSetpoint = 0; pwm = 0; }

  void controlStep(const ControlInputs& in) {
    const float dt = (in.dt > 0.0f && in.dt < 0.1f) ? in.dt : 0.005f;
    pitchPid.fuzzyEnabled = fuzzyEnabled; rollPid.fuzzyEnabled = fuzzyEnabled;

    // ---------------- Pitch–速度串级 ----------------
    if (motorDir != 0) {
      if (pitchWashoutTau > 0.0f) pitchEq += (in.pitch - pitchEq) * (dt / (pitchWashoutTau + dt));
      else pitchEq = 0.0f;
      if (dcPidEnabled) {
        const float ref = targetPitch + pitchEq;
        angleComp = pitchPid.update(ref - in.pitch, -in.gy, dt, fzPitch);
        float sp = (float)motorDir * targetSpeed - angleComp;
        speedSetpoint = (motorDir > 0) ? clampf(sp, 0.0f, 255.0f) : clampf(sp, -255.0f, 0.0f);
        const float u = speedPi.update(speedSetpoint, in.speedMeas, dt);
        pwm = slewPwm(pwm, u, maxPwmStep);
      } else {
        angleComp = 0; speedSetpoint = (float)motorDir * targetSpeed;
        pwm = slewPwm(pwm, speedSetpoint, maxPwmStep);
      }
    } else {
      pitchEq = in.pitch;
      resetDrive();
    }

    // ---------------- 2-DOF Roll → 步进配重位置环 ----------------
    if (stepperPidEnabled) {
      if (rollRefTau > 0.0f) rollRefFilt += (targetRoll - rollRefFilt) * (dt / (rollRefTau + dt));
      else rollRefFilt = targetRoll;
      rollOut = rollPid.update(rollRefFilt - in.roll, -in.gx, dt, fzRoll);
      float st = rollOut * stepsPerRev / 360.0f;
      stepTargetPos = (int32_t)lrintf(clampf(st, -600.0f, 600.0f));
    } else {
      rollRefFilt = in.roll;
      rollPid.reset(); rollOut = 0;
    }
  }
};

}  // namespace wsc
#endif  // WETLAND_CONTROL_H
