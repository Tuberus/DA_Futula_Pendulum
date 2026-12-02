#pragma once
#include "ControlBasics.h"
#include "TimerHL.h"
#include "Features.h"
#include <cmath>

#define PWM_LEGACY_1K 0 // 1 kHz, 1000 Stufen
#define PWM_HIGH_RES  1 // 20 kHz, 1000 Stufen
#define SLOW_DECAY    1 // Bremsen in der PWM-Pause

#if PWM_LEGACY_1K + PWM_HIGH_RES != 1
#error "Genau einen von PWM_LEGACY_1K und PWM_HIGH_RES auf 1 setzen"
#endif
#if PWM_LEGACY_1K && SLOW_DECAY
#error "PWM_LEGACY_1K ist die alte Einstellung mit Fast Decay: SLOW_DECAY 0 setzen"
#endif

class MotorDRV8833 {
public:
  float pow = 0.0f;
  bool inv = false;

  MotorDRV8833(int aIn1, int aIn2) : _in1(aIn1), _in2(aIn2) {}

  static void InitTimer() {
    ChkFeature2(FEAT_SEM);
#if PWM_LEGACY_1K
    tim = InitPwmTimer(0, 1000000, 1000);  // 1 MHz / 1000 = 1 kHz PWM
#else
    tim = InitPwmTimer(0, 20000000, 1000); // 20 MHz / 1000 = 20 kHz PWM
#endif
  }

  static void StartTimer() {
    ChkFeature2(FEAT_SEM);
    ::StartPwmTimer(tim);
  }

  void Init() {
    ChkFeature2(FEAT_SEM);
    hpwm1 = InitPwm(tim, _in1);
    hpwm2 = InitPwm(tim, _in2);
    SetPwPercent(hpwm1, 0.0f);
    SetPwPercent(hpwm2, 0.0f);
  }

  void setPow(float aPow) {
    setPow2(aPow);
  }

  void setPow2(float aPow) {
    if (aPow > 0.95f) aPow = 0.95f;
    if (aPow < -0.95f) aPow = -0.95f;
    pow = aPow;

    float cmd = inv ? -aPow : aPow;

    if (cmd > 0.001f) {
#if SLOW_DECAY
      SetPwPercent(hpwm1, 1.0f);
      SetPwPercent(hpwm2, 1.0f - cmd);
#else
      SetPwPercent(hpwm1, cmd);
      SetPwPercent(hpwm2, 0.0f);
#endif
    } else if (cmd < -0.001f) {
#if SLOW_DECAY
      SetPwPercent(hpwm1, 1.0f + cmd);
      SetPwPercent(hpwm2, 1.0f);
#else
      SetPwPercent(hpwm1, 0.0f);
      SetPwPercent(hpwm2, -cmd);
#endif
    } else {
      SetPwPercent(hpwm1, 0.0f);
      SetPwPercent(hpwm2, 0.0f);
    }
  }

private:
  int _in1, _in2;
  PwmHL hpwm1, hpwm2;
  inline static PwmTim tim;
};

class FurutaController : public PIDParam {

public:
  FurutaController(float aKP, float aKD, float aKI, float aKS, const char* aName)
    : PIDParam(aKP, aKD, aKI, aKS, aName)
  {
    pow = 0; on = 0; ang_1 = 0; diff = 0;
    angleOffs = 0; demPos = 0;
    satCnt = 0; diffF = 0;
  }

  void CalcOneStep(float aAngle, float arate, float aSpeed, int actPos)
  {
    const float F_SAMP = 1000.0f;
    aAngle += angleOffs;
    diff = (aAngle - ang_1) * F_SAMP;
    diffF += 0.4f * (diff - diffF);
    ang_1 = aAngle;

    float posVal = 0.0f;
    if (actPos > 20 || actPos < -20)
      posVal = ClipHL(KI * (actPos - demPos), 0.7f);

   // pow = KP * aAngle + KD * diffF + KS * aSpeed + posVal;
    pow = KP * aAngle + KD * arate + KS * aSpeed + posVal;
    if (std::fabs(pow) > 0.95f && satCnt < 32767)
      satCnt = satCnt + 1;
    pow = ClipHL(pow, 0.95f);
  }
public:
  int demPos;
  float angleOffs;
  volatile int satCnt;
public:
  float diff;
  float diffF;
  float ang_1;
  float pow;
};

extern MPU6050 mpu;
ImuChan imuAcc(mpu.acc, ImuChan::Type::Acc);
ImuChan imuGyro(mpu.gyro, ImuChan::Type::Gyro);
KalmSimple kalm;
int dispMode = 1;
bool calFlag = false;

MotorDRV8833 motL(26, 27);
Encoder2 encL(32, 33);

inline void InitMotors()
{
  MotorDRV8833::InitTimer();
  motL.Init();
  MotorDRV8833::StartTimer();
  motL.setPow(0.0f);
  encL.Init();
  encL.InitPcnt();
  printf("Motors finished\n");
}