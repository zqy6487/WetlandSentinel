// sil_api.cpp — 软件在环 (SIL) 接口：把固件使用的 WetlandControl.h 原样编译为动态库，
// 供 Python 物理仿真调用。这里的调用顺序与 NEW_BALL_MAX_8.30.1.ino 中 loop() 完全一致：
//   传感器周期 (2.5 ms): 去零偏 -> AttitudeKF::update
//   控制周期   (5 ms)  : Controller::controlStep -> StepGen::setRate
//   步进定时器 (250 us): StepGen::tick
#include <string.h>
#include "../../firmware/ESP32主控代码/NEW_BALL_MAX_8.30.1/WetlandControl.h"

using namespace wsc;

struct Sil {
  AttitudeKF kf;
  Controller ctl;
  StepGen sg;
  float gx = 0, gy = 0, gz = 0;
  bool manual = false;
};

extern "C" {

void* sil_new() { Sil* s = new Sil(); s->ctl.applyGains(); return s; }
void sil_free(void* p) { delete (Sil*)p; }

void sil_kf_reset(void* p, float roll0, float pitch0) { ((Sil*)p)->kf.reset(roll0, pitch0); }

// 角速度 rad/s（已去零偏），加速度 m/s^2
void sil_sensor(void* p, float gx, float gy, float gz, float ax, float ay, float az, float dt) {
  Sil* s = (Sil*)p;
  s->gx = gx; s->gy = gy; s->gz = gz;
  s->kf.update(gx, gy, gz, ax, ay, az, dt);
}

void sil_control(void* p, float speedMeas, float dt) {
  Sil* s = (Sil*)p;
  ControlInputs in;
  in.roll = s->kf.roll; in.pitch = s->kf.pitch;
  in.gx = s->gx; in.gy = s->gy; in.speedMeas = speedMeas; in.dt = dt;
  s->ctl.controlStep(in);
  if (s->ctl.stepperPidEnabled && !s->manual) {
    s->sg.moveTo(s->ctl.stepTargetPos, 2200.0f);
  }
}

// 运行步进定时器 n 个 tick，返回净步数
int sil_stepgen(void* p, int nTicks, float tickDt) {
  Sil* s = (Sil*)p; int net = 0;
  for (int i = 0; i < nTicks; ++i) net += s->sg.tick(tickDt);
  if (s->manual && !s->sg.busy()) s->manual = false;
  return net;
}

void sil_stepgen_moveto(void* p, int target, float rate) {
  Sil* s = (Sil*)p; s->manual = true; s->sg.moveTo(target, rate);
}
void sil_stepgen_setpos(void* p, int pos) { ((Sil*)p)->sg.pos = pos; }

// 参数读写
void sil_set(void* p, const char* k, float v) {
  Sil* s = (Sil*)p; Controller& c = s->ctl;
  if (!strcmp(k, "motorDir")) c.motorDir = (int)v;
  else if (!strcmp(k, "targetSpeed")) c.targetSpeed = v;
  else if (!strcmp(k, "targetRoll")) c.targetRoll = v;
  else if (!strcmp(k, "targetPitch")) c.targetPitch = v;
  else if (!strcmp(k, "fuzzy")) c.fuzzyEnabled = v != 0;
  else if (!strcmp(k, "dcPid")) c.dcPidEnabled = v != 0;
  else if (!strcmp(k, "stepPid")) c.stepperPidEnabled = v != 0;
  else if (!strcmp(k, "washoutTau")) c.pitchWashoutTau = v;
  else if (!strcmp(k, "kpT")) { c.g.kpT = v; c.applyGains(); }
  else if (!strcmp(k, "kiT")) { c.g.kiT = v; c.applyGains(); }
  else if (!strcmp(k, "kdT")) { c.g.kdT = v; c.applyGains(); }
  else if (!strcmp(k, "kpR")) { c.g.kpR = v; c.applyGains(); }
  else if (!strcmp(k, "kiR")) { c.g.kiR = v; c.applyGains(); }
  else if (!strcmp(k, "kdR")) { c.g.kdR = v; c.applyGains(); }
  else if (!strcmp(k, "kpA")) { c.g.kpA = v; c.applyGains(); }
  else if (!strcmp(k, "kiA")) { c.g.kiA = v; c.applyGains(); }
  else if (!strcmp(k, "dzEnterR")) c.rollPid.dzEnter = v;
  else if (!strcmp(k, "dzExitR")) c.rollPid.dzExit = v;
  else if (!strcmp(k, "dzEnterT")) c.pitchPid.dzEnter = v;
  else if (!strcmp(k, "dzExitT")) c.pitchPid.dzExit = v;
  else if (!strcmp(k, "sgAccel")) s->sg.accel = v;
  else if (!strcmp(k, "sgMaxRate")) s->sg.maxRate = v;
}

float sil_get(void* p, const char* k) {
  Sil* s = (Sil*)p; Controller& c = s->ctl;
  if (!strcmp(k, "roll")) return s->kf.roll;
  if (!strcmp(k, "pitch")) return s->kf.pitch;
  if (!strcmp(k, "pwm")) return (float)c.pwm;
  if (!strcmp(k, "speedSetpoint")) return c.speedSetpoint;
  if (!strcmp(k, "angleComp")) return c.angleComp;
  if (!strcmp(k, "rollOut")) return c.rollOut;
  if (!strcmp(k, "stepTargetPos")) return (float)c.stepTargetPos;
  if (!strcmp(k, "pos")) return (float)s->sg.pos;
  if (!strcmp(k, "fRoll")) return c.rollPid.f;
  if (!strcmp(k, "fPitch")) return c.pitchPid.f;
  if (!strcmp(k, "kpEffRoll")) return c.rollPid.kpEff;
  if (!strcmp(k, "pitchEq")) return c.pitchEq;
  if (!strcmp(k, "busy")) return s->sg.busy() ? 1.f : 0.f;
  return 0.0f;
}

// 单独暴露模糊推理，供单元测试/作图
float sil_fuzzy(float e, float edot, int symmetric) {
  FuzzyScheduler fz;
  return symmetric ? fz.infer(e, edot) : fz.inferSigned(e, edot);
}

}  // extern "C"
