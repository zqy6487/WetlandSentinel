/*
 * WetlandSentinel ESP32 主控固件（理论修正与仿真验证版）
 * ---------------------------------------------------------------------------
 * 对应论文：WetlandSentinel: An Ellipsoidal Amphibious Robot for Wetland
 *          Ecological Monitoring (IEEE ICDMW, Teen Research Track, 2026)
 *
 * 控制算法核心位于同目录 WetlandControl.h（与上位机 SIL / MuJoCo 仿真逐字共享）。
 * 主要修复（相对原版 NEW_BALL_MAX_8.30.1.ino）：
 *   1. 卡尔曼滤波：修复陀螺仪 rad/s 与角度 deg 混用、三角函数单位错误、gz 零偏未扣减、
 *      roll 象限截断（atan -> atan2）、过程噪声未按 dt 缩放以及校准后首帧 dt 尖峰。
 *   2. 模糊增益调度：均匀三角形 Ruspini 划分；采用对称输入 (|e|, sgn(e)·edot)，
 *      修复负误差时增益变负形成正反馈的致命缺陷；增益缩放设置正下限。
 *   3. 俯仰-速度串级：统一误差符号 e = ref - y 与 edot = -omega_y；移除 pitch 正负分支
 *      二次取反；引入俯仰平衡点低通（washout）避免恒速倾角压低速度；速度环统一 PWM
 *      当量量纲、去除 abs(PID 输出)、10 ms 编码器测速滤波、正交解码与 motorState 解耦。
 *   4. 步进控制：改为 esp_timer 4 kHz 非阻塞 DDS 脉冲发生器（带加减速与滞回死区），
 *      消除 1 步/周期下限与阻塞延时；修复 -650 回零时首步被 constrain 吃掉 49 步的问题。
 *   5. 硬件与指令修复：解除 PWMB(原19) 与 MPU6050 SDA(19) 引脚冲突（PWMB 迁至 GPIO18）；
 *      修复 'r' 单字符提前截获导致 "roll=xx" 失效；修复 stepmove=r/l 的 substring(9)->10
 *      及负向限位判断；解耦步进使能与直流电机控制；ESP32 中断使用 IRAM_ATTR 与自旋锁。
 */

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <HardwareSerial.h>
#include <Preferences.h>
#include <esp_timer.h>
#include "WetlandControl.h"

// ========================= 引脚定义 =========================
// 直流电机驱动（TB6612FNG）
#define AIN1 26
#define AIN2 25
#define PWMA 14
#define BIN1 23
#define BIN2 22
#define PWMB 18        // 修复：原 GPIO19 与 MPU6050 I2C SDA(19) 冲突，迁至 GPIO18
#define STBY 27

// 直流电机编码器（正交 A/B 相，GPIO34/35 为仅输入引脚，需外部上拉或编码器推挽输出）
#define ENC_A 34
#define ENC_B 35

// MPU6050 I2C 引脚
#define I2C_SDA 19
#define I2C_SCL 21

// 步进电机驱动（低电平使能）
#define STEP_EN  4
#define STEP_STP 2
#define STEP_DIR 15

// LoRa 模块（硬件串口 2）
#define LORA_RX_PIN 16
#define LORA_TX_PIN 17
#define LORA_BAUDRATE 9600

// ========================= 机械与标定常量 =========================
static const int   STEPS_PER_REV       = 800;    // 200 步 × 4 细分
static const int   MIN_STEP_POSITION   = -600;
static const int   MAX_STEP_POSITION   = 600;
static const int   INIT_STEP_POSITION  = -650;   // 上电初始机械止挡位置（见说明书）
static const int   SPEED_STEP          = 10;
static const float ENC_CPS_AT_FULL_PWM = 6600.0f; // 满 PWM 对应编码器脉冲率 (counts/s)，可按实机标定
static const uint32_t CTRL_PERIOD_US   = 5000;    // 200 Hz PID 控制周期
static const uint32_t ENC_PERIOD_US    = 10000;   // 100 Hz 编码器测速窗口（降低相位滞后）
static const uint32_t STEP_TICK_US     = 250;     // 4 kHz 步进 DDS 脉冲定时器

// ========================= 硬件与算法实例 =========================
Adafruit_MPU6050 mpu;
HardwareSerial LoRaSerial(2);
Preferences prefs;

wsc::AttitudeKF kf;
wsc::Controller ctrl;
wsc::StepGen    stepGen;

esp_timer_handle_t stepTimer = nullptr;
portMUX_TYPE encMux  = portMUX_INITIALIZER_UNLOCKED;
portMUX_TYPE stepMux = portMUX_INITIALIZER_UNLOCKED;

// 编码器状态（ISR 共享）
volatile int32_t encoderPos = 0;
volatile uint8_t lastEncAB  = 0;
int32_t lastEncoderPos = 0;
float   encoderSpeedCps = 0.0f;
float   encoderSpeedPwm = 0.0f;

// 传感器零偏与状态
float ax_offset = 0.0f, ay_offset = 0.0f, az_offset = 0.0f;
float gx_offset = 0.0f, gy_offset = 0.0f, gz_offset = 0.0f;
float lastGx = 0.0f, lastGy = 0.0f;

// 步进使能与系统标志
volatile bool stepperEnabled = true;
bool stepperManualMove = false;
bool systemReady   = false;
bool isCalibrating = false;
bool debugFuzzyPID = false;

// LoRa 失联保护（0 = 关闭；>0 表示超过指定秒数未收到命令时自动停车并归正横滚）
uint32_t failsafeTimeoutMs = 0;
uint32_t lastLoRaRxMs      = 0;
bool     failsafeTriggered = false;

// 定时时间戳（微秒）
uint32_t lastSensorUs = 0;
uint32_t lastCtrlUs   = 0;
uint32_t lastEncUs    = 0;
uint32_t lastPrintMs  = 0;

// LoRa 接收缓冲区
#define LORA_BUFFER_SIZE 64
char loraBuffer[LORA_BUFFER_SIZE];
size_t loraBufferIndex = 0;

// ========================= 正交编码器中断（IRAM_ATTR） =========================
// 4x 正交状态转移表：索引 = (prevAB << 2) | currAB
static const int8_t DRAM_ATTR kQuadTable[16] = {
   0, -1, +1,  0,
  +1,  0,  0, -1,
  -1,  0,  0, +1,
   0, +1, -1,  0
};

void IRAM_ATTR handleEncoderISR() {
  uint8_t ab = ((uint8_t)digitalRead(ENC_A) << 1) | (uint8_t)digitalRead(ENC_B);
  portENTER_CRITICAL_ISR(&encMux);
  encoderPos += kQuadTable[(lastEncAB << 2) | ab];
  lastEncAB = ab;
  portEXIT_CRITICAL_ISR(&encMux);
}

// ========================= 非阻塞步进脉冲定时器 (4 kHz) =========================
void IRAM_ATTR onStepTimer(void* /*arg*/) {
  if (!stepperEnabled) return;
  int dirStep = 0;
  portENTER_CRITICAL_ISR(&stepMux);
  dirStep = stepGen.tick((float)STEP_TICK_US * 1e-6f);
  portEXIT_CRITICAL_ISR(&stepMux);

  if (dirStep != 0) {
    digitalWrite(STEP_DIR, dirStep > 0 ? HIGH : LOW);
    digitalWrite(STEP_STP, HIGH);
    ets_delay_us(3);   // A4988/TMC/DRV8825 最小高电平脉宽 >= 2 us
    digitalWrite(STEP_STP, LOW);
  }
}

// ========================= 通信辅助 =========================
void sendLoRaData(const String& data) {
  if (data.length() > 0) {
    LoRaSerial.println(data);
    Serial.print("LoRa>> ");
    Serial.println(data);
  }
}

// ========================= 直流电机底层驱动 =========================
void driveDCMotorsSigned(int signedPwm) {
  int mag = abs(signedPwm);
  if (mag > 255) mag = 255;
  if (mag == 0) {
    digitalWrite(AIN1, LOW); digitalWrite(AIN2, LOW);
    digitalWrite(BIN1, LOW); digitalWrite(BIN2, LOW);
    analogWrite(PWMA, 0);    analogWrite(PWMB, 0);
    digitalWrite(STBY, LOW);
    return;
  }
  digitalWrite(STBY, HIGH);
  if (signedPwm > 0) {
    digitalWrite(AIN1, HIGH); digitalWrite(AIN2, LOW);
    digitalWrite(BIN1, HIGH); digitalWrite(BIN2, LOW);
  } else {
    digitalWrite(AIN1, LOW);  digitalWrite(AIN2, HIGH);
    digitalWrite(BIN1, LOW);  digitalWrite(BIN2, HIGH);
  }
  analogWrite(PWMA, mag);
  analogWrite(PWMB, mag);
}

void stopDCMotors() {
  driveDCMotorsSigned(0);
  ctrl.motorDir = 0;
  ctrl.targetSpeed = 0.0f;
  ctrl.resetDrive();
}

// ========================= 步进使能与定位 =========================
void setStepperEnabled(bool enable) {
  if (stepperEnabled == enable) return;
  stepperEnabled = enable;
  digitalWrite(STEP_EN, enable ? LOW : HIGH);
  if (!enable) {
    portENTER_CRITICAL(&stepMux);
    stepGen.stop();
    portEXIT_CRITICAL(&stepMux);
  }
  String status = enable ? "已使能" : "已禁用";
  sendLoRaData("步进电机" + status);
}

int32_t getStepperPos() {
  portENTER_CRITICAL(&stepMux);
  int32_t p = stepGen.pos;
  portEXIT_CRITICAL(&stepMux);
  return p;
}

bool isStepperManualBusy() {
  if (!stepperManualMove) return false;
  portENTER_CRITICAL(&stepMux);
  bool b = stepGen.busy();
  portEXIT_CRITICAL(&stepMux);
  if (!b) stepperManualMove = false;
  return b;
}

void startStepperMoveTo(int32_t targetPos, float rateStepsPerSec = 2000.0f) {
  if (isCalibrating) { sendLoRaData("正在校准中，无法执行手动控制"); return; }
  if (!stepperEnabled) { sendLoRaData("步进电机未使能，请先使能"); return; }
  targetPos = constrain(targetPos, (int32_t)MIN_STEP_POSITION, (int32_t)MAX_STEP_POSITION);
  ctrl.stepperPidEnabled = false;
  stepperManualMove = true;
  portENTER_CRITICAL(&stepMux);
  stepGen.moveTo(targetPos, rateStepsPerSec);
  portEXIT_CRITICAL(&stepMux);
  sendLoRaData("步进电机移动至位置 " + String(targetPos));
}

void startStepperMoveBy(int direction, int steps) {
  if (isCalibrating) { sendLoRaData("正在校准中，无法执行手动控制"); return; }
  if (!stepperEnabled) { sendLoRaData("步进电机未使能，请先使能"); return; }
  int32_t cur = getStepperPos();
  int32_t target = cur + (int32_t)direction * (int32_t)steps;
  if (target > MAX_STEP_POSITION || target < MIN_STEP_POSITION) {
    sendLoRaData("移动后将超出位置极限，无法执行");
    return;
  }
  startStepperMoveTo(target, 1000.0f);
}

// ========================= 传感器校准与更新 =========================
void calibrateSensors() {
  ax_offset = ay_offset = az_offset = 0.0f;
  gx_offset = gy_offset = gz_offset = 0.0f;

  sendLoRaData("正在校准传感器，请保持系统静止...");
  const int N = 1000;  // 约 2 s（2 ms/次）
  for (int i = 0; i < N; ++i) {
    sensors_event_t a, g, temp;
    mpu.getEvent(&a, &g, &temp);
    ax_offset += a.acceleration.x;
    ay_offset += a.acceleration.y;
    az_offset += a.acceleration.z;
    gx_offset += g.gyro.x;
    gy_offset += g.gyro.y;
    gz_offset += g.gyro.z;
    if (i % 250 == 0) {
      sendLoRaData("校准进度: " + String((i / 250 + 1) * 25) + "%");
    }
    delay(2);
  }
  ax_offset /= N;
  ay_offset /= N;
  az_offset = (az_offset / N) - 9.80665f;  // 保留重力分量 +g
  gx_offset /= N;
  gy_offset /= N;
  gz_offset /= N;
}

void fullCalibration() {
  isCalibrating = true;
  stopDCMotors();
  bool prevStepPid = ctrl.stepperPidEnabled;
  ctrl.stepperPidEnabled = false;
  portENTER_CRITICAL(&stepMux);
  stepGen.setRate(0.0f);
  portEXIT_CRITICAL(&stepMux);

  calibrateSensors();
  kf.reset(0.0f, 0.0f);
  ctrl.pitchPid.reset();
  ctrl.rollPid.reset();
  ctrl.pitchEq = 0.0f;

  // 重置时间戳，防止校准阻塞造成首帧 dt 尖峰
  uint32_t nowUs = micros();
  lastSensorUs = nowUs;
  lastCtrlUs   = nowUs;
  lastEncUs    = nowUs;

  ctrl.stepperPidEnabled = prevStepPid;
  isCalibrating = false;
  sendLoRaData("传感器校准完成");
}

void updateSensorAndEncoder() {
  uint32_t nowUs = micros();
  float dt = (nowUs - lastSensorUs) * 1e-6f;
  lastSensorUs = nowUs;

  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp);

  lastGx = g.gyro.x - gx_offset;
  lastGy = g.gyro.y - gy_offset;
  float gz = g.gyro.z - gz_offset;

  float ax = a.acceleration.x - ax_offset;
  float ay = a.acceleration.y - ay_offset;
  float az = a.acceleration.z - az_offset;

  kf.update(lastGx, lastGy, gz, ax, ay, az, dt);

  // 每 10 ms 更新一次编码器速度（带一阶平滑，降低相位滞后）
  uint32_t encDtUs = nowUs - lastEncUs;
  if (encDtUs >= ENC_PERIOD_US) {
    portENTER_CRITICAL(&encMux);
    int32_t cur = encoderPos;
    portEXIT_CRITICAL(&encMux);

    int32_t dPos = cur - lastEncoderPos;
    lastEncoderPos = cur;
    lastEncUs = nowUs;

    float cps = (float)dPos / ((float)encDtUs * 1e-6f);
    encoderSpeedCps = 0.5f * encoderSpeedCps + 0.5f * cps;
    encoderSpeedPwm = encoderSpeedCps * 255.0f / ENC_CPS_AT_FULL_PWM;
  }
}

// ========================= LoRa 命令解析 =========================
void executeCommand(String command) {
  command.trim();
  if (command.length() == 0) return;

  if (command == "stepen=on")  { setStepperEnabled(true);  return; }
  if (command == "stepen=off") { setStepperEnabled(false); return; }

  if (command == "fuzzypid=on")  { ctrl.fuzzyEnabled = true;  sendLoRaData("模糊PID已启用"); return; }
  if (command == "fuzzypid=off") { ctrl.fuzzyEnabled = false; sendLoRaData("模糊PID已禁用，使用传统PID"); return; }
  if (command == "debug=on")     { debugFuzzyPID = true;  sendLoRaData("调试输出已启用"); return; }
  if (command == "debug=off")    { debugFuzzyPID = false; sendLoRaData("调试输出已禁用"); return; }

  if (command == "r") { startStepperMoveTo(MAX_STEP_POSITION); return; }
  if (command == "l") { startStepperMoveTo(MIN_STEP_POSITION); return; }

  if (command == "f") {
    ctrl.motorDir = +1;
    if (ctrl.targetSpeed < 1.0f) ctrl.targetSpeed = 10.0f;
    sendLoRaData("前进. 目标速度: " + String((int)ctrl.targetSpeed) +
                 " 直流PID: " + (ctrl.dcPidEnabled ? "开启" : "关闭"));
  } else if (command == "b") {
    ctrl.motorDir = -1;
    if (ctrl.targetSpeed < 1.0f) ctrl.targetSpeed = 10.0f;
    sendLoRaData("后退. 目标速度: " + String((int)ctrl.targetSpeed) +
                 " 直流PID: " + (ctrl.dcPidEnabled ? "开启" : "关闭"));
  } else if (command == "s") {
    stopDCMotors();
    ctrl.stepperPidEnabled = false;
    startStepperMoveTo(0, 2000.0f);
    sendLoRaData("直流电机已停止，步进电机正在回零");
  } else if (command == "+") {
    if (ctrl.motorDir != 0) {
      ctrl.targetSpeed = constrain(ctrl.targetSpeed + SPEED_STEP, 0.0f, 255.0f);
      sendLoRaData("速度增加到: " + String((int)ctrl.targetSpeed));
    }
  } else if (command == "-") {
    if (ctrl.motorDir != 0) {
      ctrl.targetSpeed = constrain(ctrl.targetSpeed - SPEED_STEP, 0.0f, 255.0f);
      sendLoRaData("速度减少到: " + String((int)ctrl.targetSpeed));
    }
  } else if (command.startsWith("roll=")) {
    ctrl.targetRoll = constrain(command.substring(5).toFloat(), -45.0f, 45.0f);
    sendLoRaData("目标横滚角: " + String(ctrl.targetRoll, 1) + "°");
  } else if (command == "dcpid=on")  {
    ctrl.dcPidEnabled = true;  sendLoRaData("直流电机PID已开启");
  } else if (command == "dcpid=off") {
    ctrl.dcPidEnabled = false; sendLoRaData("直流电机PID已关闭");
  } else if (command == "stepid=on") {
    ctrl.stepperPidEnabled = true;  sendLoRaData("步进电机PID已开启");
  } else if (command == "stepid=off") {
    ctrl.stepperPidEnabled = false;
    portENTER_CRITICAL(&stepMux); stepGen.setRate(0.0f); portEXIT_CRITICAL(&stepMux);
    sendLoRaData("步进电机PID已关闭");
  } else if (command == "calibrate" || command == "calibrate_mpu") {
    if (!isCalibrating && !isStepperManualBusy()) fullCalibration();
    else sendLoRaData("系统忙，暂时无法校准");
  } else if (command.startsWith("kpA=")) {
    ctrl.g.kpA = constrain(command.substring(4).toFloat(), 0.0f, 10.0f); ctrl.applyGains();
    sendLoRaData("KP_A=" + String(ctrl.g.kpA, 2));
  } else if (command.startsWith("kiA=")) {
    ctrl.g.kiA = constrain(command.substring(4).toFloat(), 0.0f, 20.0f); ctrl.applyGains();
    sendLoRaData("KI_A=" + String(ctrl.g.kiA, 3));
  } else if (command.startsWith("kpT=")) {
    ctrl.g.kpT = constrain(command.substring(4).toFloat(), 0.0f, 20.0f); ctrl.applyGains();
    sendLoRaData("KP_T=" + String(ctrl.g.kpT, 2));
  } else if (command.startsWith("kiT=")) {
    ctrl.g.kiT = constrain(command.substring(4).toFloat(), 0.0f, 5.0f); ctrl.applyGains();
    sendLoRaData("KI_T=" + String(ctrl.g.kiT, 3));
  } else if (command.startsWith("kdT=")) {
    ctrl.g.kdT = constrain(command.substring(4).toFloat(), 0.0f, 20.0f); ctrl.applyGains();
    sendLoRaData("KD_T=" + String(ctrl.g.kdT, 2));
  } else if (command.startsWith("kpR=")) {
    ctrl.g.kpR = constrain(command.substring(4).toFloat(), 0.0f, 50.0f); ctrl.applyGains();
    sendLoRaData("KP_ROLL=" + String(ctrl.g.kpR, 2));
  } else if (command.startsWith("kiR=")) {
    ctrl.g.kiR = constrain(command.substring(4).toFloat(), 0.0f, 50.0f); ctrl.applyGains();
    sendLoRaData("KI_ROLL=" + String(ctrl.g.kiR, 3));
  } else if (command.startsWith("kdR=")) {
    ctrl.g.kdR = constrain(command.substring(4).toFloat(), 0.0f, 200.0f); ctrl.applyGains();
    sendLoRaData("KD_ROLL=" + String(ctrl.g.kdR, 2));
  } else if (command.startsWith("failsafe=")) {
    int sec = constrain(command.substring(9).toInt(), 0, 600);
    failsafeTimeoutMs = (uint32_t)sec * 1000UL;
    lastLoRaRxMs = millis();
    failsafeTriggered = false;
    sendLoRaData(sec > 0 ? ("失联保护已开启: " + String(sec) + "s") : "失联保护已关闭");
  } else if (command == "save") {
    prefs.begin("wetland", false);
    prefs.putFloat("kpA", ctrl.g.kpA); prefs.putFloat("kiA", ctrl.g.kiA);
    prefs.putFloat("kpT", ctrl.g.kpT); prefs.putFloat("kiT", ctrl.g.kiT); prefs.putFloat("kdT", ctrl.g.kdT);
    prefs.putFloat("kpR", ctrl.g.kpR); prefs.putFloat("kiR", ctrl.g.kiR); prefs.putFloat("kdR", ctrl.g.kdR);
    prefs.putFloat("wTau", ctrl.pitchWashoutTau); prefs.putFloat("rTau", ctrl.rollRefTau);
    prefs.putUInt("fsMs", failsafeTimeoutMs);
    prefs.end();
    sendLoRaData("参数已保存到 Flash (NVS)");
  } else if (command == "resetcfg") {
    prefs.begin("wetland", false);
    prefs.clear();
    prefs.end();
    ctrl.g = wsc::Gains();
    ctrl.pitchWashoutTau = 0.20f;
    ctrl.rollRefTau = 0.38f;
    failsafeTimeoutMs = 0;
    ctrl.applyGains();
    sendLoRaData("已恢复默认参数并清除 NVS");
  } else if (command.startsWith("stepmove=r")) {
    // 修复：原代码 substring(9) 包含了 'r' 字符导致 toInt() 恒为 0
    int steps = command.substring(10).toInt();
    if (steps <= 0) steps = 10;
    startStepperMoveBy(+1, steps);
  } else if (command.startsWith("stepmove=l")) {
    int steps = command.substring(10).toInt();
    if (steps <= 0) steps = 10;
    startStepperMoveBy(-1, steps);
  } else if (command == "help") {
    sendLoRaData("命令: f/b/s/+/-, r/l, stepmove=r<N>/l<N>, roll=<deg>");
    sendLoRaData("开关: dcpid/stepid/stepen/fuzzypid/debug=on|off, calibrate");
    sendLoRaData("参数: kpA/kiA, kpT/kiT/kdT, kpR/kiR/kdR, failsafe=<s|0>, save, resetcfg");
  } else {
    sendLoRaData("未知命令，发送 help 查看帮助");
  }
}

void loadConfigNVS() {
  prefs.begin("wetland", true);
  ctrl.g.kpA = prefs.getFloat("kpA", ctrl.g.kpA);
  ctrl.g.kiA = prefs.getFloat("kiA", ctrl.g.kiA);
  ctrl.g.kpT = prefs.getFloat("kpT", ctrl.g.kpT);
  ctrl.g.kiT = prefs.getFloat("kiT", ctrl.g.kiT);
  ctrl.g.kdT = prefs.getFloat("kdT", ctrl.g.kdT);
  ctrl.g.kpR = prefs.getFloat("kpR", ctrl.g.kpR);
  ctrl.g.kiR = prefs.getFloat("kiR", ctrl.g.kiR);
  ctrl.g.kdR = prefs.getFloat("kdR", ctrl.g.kdR);
  ctrl.pitchWashoutTau = prefs.getFloat("wTau", ctrl.pitchWashoutTau);
  ctrl.rollRefTau      = prefs.getFloat("rTau", ctrl.rollRefTau);
  failsafeTimeoutMs    = prefs.getUInt("fsMs", 0);
  prefs.end();
  ctrl.applyGains();
}

void processLoRaData() {
  while (LoRaSerial.available() > 0) {
    char c = (char)LoRaSerial.read();
    if (c == '\n' || c == '\r') {
      if (loraBufferIndex > 0) {
        loraBuffer[loraBufferIndex] = '\0';
        String cmd(loraBuffer);
        loraBufferIndex = 0;
        lastLoRaRxMs = millis();
        failsafeTriggered = false;
        Serial.println("收到LoRa命令: " + cmd);
        executeCommand(cmd);
      }
    } else if (c == '\b' && loraBufferIndex > 0) {
      loraBufferIndex--;
    } else if (loraBufferIndex < LORA_BUFFER_SIZE - 1) {
      loraBuffer[loraBufferIndex++] = c;
    }
  }
}

// ========================= 状态打印 =========================
void printSystemStatus() {
  if (millis() - lastPrintMs < 500) return;
  lastPrintMs = millis();
  int32_t pos = getStepperPos();
  Serial.printf("Pitch=%.1f°(eq=%.1f°) Comp=%.1f | DC=%d PWM=%d v=%.1f | Roll=%.1f°->%.1f° Out=%.1f Step=%ld\n",
                kf.pitch, ctrl.pitchEq, ctrl.angleComp,
                ctrl.motorDir, ctrl.pwm, encoderSpeedPwm,
                kf.roll, ctrl.targetRoll, ctrl.rollOut, (long)pos);
  if (debugFuzzyPID) {
    Serial.printf("  Fuzzy fRoll=%.2f KpEff=%.2f | fPitch=%.2f\n",
                  ctrl.rollPid.f, ctrl.rollPid.kpEff, ctrl.pitchPid.f);
  }
}

// ========================= setup & loop =========================
void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println("WetlandSentinel ESP32 主控初始化...");

  pinMode(AIN1, OUTPUT); pinMode(AIN2, OUTPUT); pinMode(PWMA, OUTPUT);
  pinMode(BIN1, OUTPUT); pinMode(BIN2, OUTPUT); pinMode(PWMB, OUTPUT);
  pinMode(STBY, OUTPUT);
  pinMode(ENC_A, INPUT);
  pinMode(ENC_B, INPUT);

  pinMode(STEP_EN, OUTPUT);
  pinMode(STEP_STP, OUTPUT);
  pinMode(STEP_DIR, OUTPUT);
  digitalWrite(STEP_EN, LOW);
  digitalWrite(STEP_STP, LOW);
  digitalWrite(STEP_DIR, LOW);

  stopDCMotors();

  lastEncAB = ((uint8_t)digitalRead(ENC_A) << 1) | (uint8_t)digitalRead(ENC_B);
  attachInterrupt(digitalPinToInterrupt(ENC_A), handleEncoderISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_B), handleEncoderISR, CHANGE);

  LoRaSerial.begin(LORA_BAUDRATE, SERIAL_8N1, LORA_RX_PIN, LORA_TX_PIN);

  Wire.begin(I2C_SDA, I2C_SCL);
  while (!mpu.begin()) {
    Serial.println("未检测到MPU6050，请检查接线！");
    delay(500);
  }
  mpu.setAccelerometerRange(MPU6050_RANGE_2_G);
  mpu.setGyroRange(MPU6050_RANGE_250_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);

  // 初始化控制器参数（优先从 Flash NVS 加载已保存参数）
  ctrl.stepsPerRev = (float)STEPS_PER_REV;
  loadConfigNVS();

  // 上电标定步进初始机械位置 -650（见说明书）
  stepGen.minPos = MIN_STEP_POSITION;
  stepGen.maxPos = MAX_STEP_POSITION;
  stepGen.pos    = INIT_STEP_POSITION;

  // 启动 4 kHz 硬件定时器驱动步进脉冲
  esp_timer_create_args_t tArgs = {};
  tArgs.callback = &onStepTimer;
  tArgs.name = "step_dds";
  ESP_ERROR_CHECK(esp_timer_create(&tArgs, &stepTimer));
  ESP_ERROR_CHECK(esp_timer_start_periodic(stepTimer, STEP_TICK_US));

  fullCalibration();
  lastLoRaRxMs = millis();
  systemReady = true;
  Serial.println("系统就绪，发送 's' 步进回零，发送 'help' 查看命令。");
}

void loop() {
  if (isCalibrating) { delay(1); return; }

  updateSensorAndEncoder();
  processLoRaData();

  // LoRa 失联保护（仅在 failsafeTimeoutMs > 0 且电机运行中时生效）
  if (failsafeTimeoutMs > 0 && !failsafeTriggered &&
      (millis() - lastLoRaRxMs > failsafeTimeoutMs)) {
    failsafeTriggered = true;
    stopDCMotors();
    ctrl.targetRoll = 0.0f;
    sendLoRaData("警告: LoRa 失联超时，已自动停车并归正横滚");
  }

  uint32_t nowUs = micros();
  if (systemReady && (nowUs - lastCtrlUs >= CTRL_PERIOD_US)) {
    float dtCtrl = (nowUs - lastCtrlUs) * 1e-6f;
    lastCtrlUs = nowUs;

    wsc::ControlInputs in;
    in.roll      = kf.roll;
    in.pitch     = kf.pitch;
    in.gx        = lastGx;
    in.gy        = lastGy;
    in.speedMeas = encoderSpeedPwm;
    in.dt        = dtCtrl;

    ctrl.controlStep(in);

    // 直流电机输出（与步进使能完全解耦）
    driveDCMotorsSigned(ctrl.pwm);

    // 步进电机输出（仅在未处于手动定位时由位置型 PID 接管）
    if (stepperEnabled && ctrl.stepperPidEnabled && !isStepperManualBusy()) {
      portENTER_CRITICAL(&stepMux);
      stepGen.moveTo(ctrl.stepTargetPos, 2200.0f);
      portEXIT_CRITICAL(&stepMux);
    }
  }

  printSystemStatus();
  delay(1);
}
