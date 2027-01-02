#include <Arduino.h>
#include <Wire.h>
#include <MadgwickAHRS.h>
#include <hardware/gpio.h>
#include <hardware/pwm.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "config.h"
#include "protocol.h"

// ============================================================================
// グローバル状態
// ============================================================================
Madgwick madgwickFilter;

// 生値・補正済みセンサ値
float gxRaw = 0.0f, gyRaw = 0.0f, gzRaw = 0.0f;
float axRaw = 0.0f, ayRaw = 0.0f, azRaw = 1.0f;
float mxRaw = 0.0f, myRaw = 0.0f, mzRaw = 0.0f;

float gxCal = 0.0f, gyCal = 0.0f, gzCal = 0.0f;
float axCal = 0.0f, ayCal = 0.0f, azCal = 1.0f;

// 姿勢角 (deg)
float rollDeg  = 0.0f;
float pitchDeg = 0.0f;
float yawDeg   = 0.0f;

// Step 1: 静止オフセット
float gyroBiasX = 0.0f, gyroBiasY = 0.0f, gyroBiasZ = 0.0f;
float rollOffsetDeg  = 0.0f;
float pitchOffsetDeg = 0.0f;
bool  calStaticDone  = false;
bool  calMotorDone   = false;

// 動作モード & 安全制御
FlightMode currentMode = MODE_DISARM;
uint16_t pwmSafeMax    = DEFAULT_PWM_SAFE_MAX;
float    maxTiltDeg    = DEFAULT_MAX_TILT_DEG;
uint32_t lastCmdMs     = 0;

// PWM ハードウェア設定 (Processing UI から動的変更可能)
uint32_t pwmFreqHz     = PWM_FREQ;
uint8_t  pwmDriveMa    = DEFAULT_PWM_DRIVE_MA;
bool     pwmFastSlew   = DEFAULT_PWM_FAST_SLEW;
bool     pwmPhaseShift = DEFAULT_PWM_STAGGER;

// バッテリー電圧監視 & 保護制御 (A0 / GPIO29)
float    battVolt         = 0.0f;
float    battMinVolt      = 0.0f;
uint16_t battRawAdc       = 0;
float    battDivRatio     = DEFAULT_BATT_DIV;
float    battWarnVolt     = DEFAULT_BATT_WARN_V;
float    battHighWarnVolt = DEFAULT_BATT_WARN_HIGH;
bool     battProtEnabled  = DEFAULT_BATT_PROT_EN;
float    battCutLowVolt   = DEFAULT_BATT_CUT_LOW;
float    battCutHighVolt  = DEFAULT_BATT_CUT_HIGH;
uint32_t battLowStartMs   = 0;
uint32_t battHighStartMs  = 0;
bool     battInitialized  = false;

// モーター出力 & 指令
uint16_t manualPwm[4] = {0, 0, 0, 0};
uint16_t actualPwm[4] = {0, 0, 0, 0};
float    baseThrottle = 0.0f;

// 自動上昇 (Auto-Climb) 状態
bool  climbActive     = false;
float climbTargetThr  = 0.0f;
float climbRatePerSec = 0.0f;

// PID 制御パラメータ & 状態
float kpRoll  = DEFAULT_KP_ROLL,  kiRoll  = DEFAULT_KI_ROLL,  kdRoll  = DEFAULT_KD_ROLL;
float kpPitch = DEFAULT_KP_PITCH, kiPitch = DEFAULT_KI_PITCH, kdPitch = DEFAULT_KD_PITCH;
float integralRoll  = 0.0f;
float integralPitch = 0.0f;

// Step 2 & Step 3: ミキシング行列と機械学習トリム係数 (trim_i(T) = trimA[i] + trimB[i] * T)
// デフォルトは標準 X 配置想定 (M1=FR, M2=FL, M3=RL, M4=RR)。Step 2 または POS コマンドで更新される。
float mixRoll[4]  = {-1.0f, +1.0f, +1.0f, -1.0f};
float mixPitch[4] = {+1.0f, +1.0f, -1.0f, -1.0f};
float mixYaw[4]   = {+1.0f, -1.0f, +1.0f, -1.0f};
float trimA[4]    = {0.0f, 0.0f, 0.0f, 0.0f};
float trimB[4]    = {0.0f, 0.0f, 0.0f, 0.0f};
uint8_t motorPos[4] = {POS_FR, POS_FL, POS_RL, POS_RR};

// Step 1 静止キャリブレーション用アキュムレータ
uint16_t calStaticCount = 0;
double sumGx = 0.0, sumGy = 0.0, sumGz = 0.0;
double sumAx = 0.0, sumAy = 0.0, sumAz = 0.0;

// Step 2 モーター配置自動同定ステートマシン
enum MotorIdPhase : uint8_t {
  MID_BASELINE = 0,
  MID_PULSE    = 1,
  MID_SETTLE   = 2
};
uint8_t      calMotorIdx       = 0;
MotorIdPhase calMotorPhase     = MID_BASELINE;
uint32_t     calMotorPhaseMs   = 0;
uint16_t     calMotorTestPwm   = DEFAULT_CAL_MOTOR_PWM;
uint16_t     calMotorBiasPwm   = DEFAULT_CAL_MOTOR_BIAS;
uint16_t     midBaseSamples    = 0;
uint16_t     midPulseSamples   = 0;
double midBaseRoll = 0.0, midBasePitch = 0.0, midBaseGx = 0.0, midBaseGy = 0.0, midBaseGz = 0.0;
double midPulseRoll = 0.0, midPulsePitch = 0.0, midPulseGx = 0.0, midPulseGy = 0.0, midPulseGz = 0.0;
float  midRespRoll[4]  = {0, 0, 0, 0};
float  midRespPitch[4] = {0, 0, 0, 0};
float  midRespYaw[4]   = {0, 0, 0, 0};

// シリアル受信バッファ
char   cmdBuf[160];
size_t cmdLen = 0;

// ループ制御
uint32_t loopCounter   = 0;
uint32_t lastLoopUs    = 0;

// ============================================================================
// 関数プロトタイプ
// ============================================================================
void setupMotorPWM();
void applyPwmHardwareConfig();
void setMotorPWM(uint16_t m1, uint16_t m2, uint16_t m3, uint16_t m4);
void stopAllMotors(const char* reason);
void updateBatteryVoltage();
void checkBatteryProtection(bool motorActiveMode);
bool isBatteryVoltageBlocked(const char** reasonOut);
void sendBatteryTelemetry();
void BMX055_Init();
void BMX055_Accl();
void BMX055_Gyro();
void BMX055_Mag();
void startStaticCalibration();
void updateStaticCalibration();
void startMotorIdCalibration(uint16_t testPwm, uint16_t biasPwm = DEFAULT_CAL_MOTOR_BIAS);
void updateMotorIdCalibration();
void finalizeMotorIdCalibration();
void updateAutoLevelControl(float dt);
void pollSerialCommands();
void handleCommand(char* line);
void sendTelemetry();
void sendParams();

// ============================================================================
// 安全・モーター制御
// ============================================================================
static uint8_t normalizeDriveMa(int ma) {
  if (ma >= 12) return 12;
  if (ma >= 8)  return 8;
  if (ma >= 4)  return 4;
  return 2;
}

static gpio_drive_strength toGpioDriveStrength(uint8_t ma) {
  if (ma >= 12) return GPIO_DRIVE_STRENGTH_12MA;
  if (ma >= 8)  return GPIO_DRIVE_STRENGTH_8MA;
  if (ma >= 4)  return GPIO_DRIVE_STRENGTH_4MA;
  return GPIO_DRIVE_STRENGTH_2MA;
}

void applyPwmHardwareConfig() {
  // 1. PWM 周波数・分解能を再設定し、全4chに現在出力を再適用してスライス初期化を確定
  analogWriteFreq(pwmFreqHz);
  analogWriteRange(PWM_MAX);
  uint16_t cap = (pwmSafeMax <= PWM_MAX) ? pwmSafeMax : PWM_MAX;
  for (int i = 0; i < 4; i++) {
    if (actualPwm[i] > cap) actualPwm[i] = cap;
    analogWrite(MOTOR_PINS[i], actualPwm[i]);
  }

  // 2. GPIO ドライブ強度 & スルーレート適用 (analogWrite 後に設定して上書きを防止)
  gpio_drive_strength drv = toGpioDriveStrength(pwmDriveMa);
  gpio_slew_rate slew     = pwmFastSlew ? GPIO_SLEW_RATE_FAST : GPIO_SLEW_RATE_SLOW;
  for (int i = 0; i < 4; i++) {
    gpio_set_drive_strength(MOTOR_PINS[i], drv);
    gpio_set_slew_rate(MOTOR_PINS[i], slew);
  }

  // 3. 使用中のユニークな PWM スライスを列挙し、位相を SYNC / STAGGER で同時再起動
  uint8_t slices[4];
  uint8_t sliceCount = 0;
  uint32_t sliceMask = 0;
  for (int i = 0; i < 4; i++) {
    uint8_t s = (uint8_t)pwm_gpio_to_slice_num(MOTOR_PINS[i]);
    bool exists = false;
    for (uint8_t j = 0; j < sliceCount; j++) {
      if (slices[j] == s) {
        exists = true;
        break;
      }
    }
    if (!exists) {
      slices[sliceCount++] = s;
      sliceMask |= (1u << s);
    }
  }

  hw_clear_bits(&pwm_hw->en, sliceMask);
  for (uint8_t k = 0; k < sliceCount; k++) {
    uint8_t s    = slices[k];
    uint16_t top = (uint16_t)pwm_hw->slice[s].top;
    uint16_t cnt = 0;
    if (pwmPhaseShift && sliceCount > 1) {
      cnt = (uint16_t)(((uint32_t)(top + 1u) * k) / sliceCount);
      if (cnt > top) cnt = top;
    }
    pwm_set_counter(s, cnt);
  }
  hw_set_bits(&pwm_hw->en, sliceMask);
}

void setupMotorPWM() {
  for (int i = 0; i < 4; i++) {
    pinMode(MOTOR_PINS[i], OUTPUT);
    digitalWrite(MOTOR_PINS[i], LOW);
    actualPwm[i] = 0;
  }
  applyPwmHardwareConfig();
}

void setMotorPWM(uint16_t m1, uint16_t m2, uint16_t m3, uint16_t m4) {
  uint16_t vals[4] = {m1, m2, m3, m4};
  uint16_t cap = (pwmSafeMax <= PWM_MAX) ? pwmSafeMax : PWM_MAX;
  for (int i = 0; i < 4; i++) {
    if (vals[i] > cap) vals[i] = cap;
    actualPwm[i] = vals[i];
    analogWrite(MOTOR_PINS[i], vals[i]);
  }
}

void stopAllMotors(const char* reason) {
  currentMode   = MODE_DISARM;
  climbActive   = false;
  baseThrottle  = 0.0f;
  integralRoll  = 0.0f;
  integralPitch = 0.0f;
  for (int i = 0; i < 4; i++) {
    manualPwm[i] = 0;
  }
  setMotorPWM(0, 0, 0, 0);
  if (reason != nullptr) {
    Serial.print("#INFO,STOP:");
    Serial.println(reason);
  }
}

void updateBatteryVoltage() {
  uint32_t sum = 0;
  for (uint8_t i = 0; i < BATT_ADC_SAMPLES; i++) {
    sum += (uint32_t)analogRead(BATT_ADC_PIN);
  }
  battRawAdc = (uint16_t)(sum / BATT_ADC_SAMPLES);
  float pinV  = ((float)battRawAdc * ADC_REF_VOLT) / (float)ADC_MAX_COUNT;
  float measV = pinV * battDivRatio;

  if (!battInitialized) {
    battVolt        = measV;
    battMinVolt     = (measV >= BATT_NC_THRESHOLD_V) ? measV : 0.0f;
    battInitialized = true;
  } else {
    battVolt = battVolt + BATT_EMA_ALPHA * (measV - battVolt);
    if (battVolt >= BATT_NC_THRESHOLD_V) {
      if (battMinVolt < BATT_NC_THRESHOLD_V || battVolt < battMinVolt) {
        battMinVolt = battVolt;
      }
    } else {
      battMinVolt = 0.0f;
    }
  }
}

void sendBatteryTelemetry() {
  Serial.print(PKT_BATT); Serial.print(",");
  Serial.print(battVolt, 3); Serial.print(",");
  Serial.print(battMinVolt, 3); Serial.print(",");
  Serial.print(battRawAdc); Serial.print(",");
  Serial.print(battDivRatio, 3); Serial.print(",");
  Serial.print(battWarnVolt, 2); Serial.print(",");
  Serial.print(battProtEnabled ? 1 : 0); Serial.print(",");
  Serial.print(battCutLowVolt, 2); Serial.print(",");
  Serial.print(battCutHighVolt, 2); Serial.print(",");
  Serial.println(battHighWarnVolt, 2);
}

bool isBatteryVoltageBlocked(const char** reasonOut) {
  if (!battProtEnabled || !battInitialized || battVolt < BATT_NC_THRESHOLD_V) {
    return false;
  }
  if (battVolt >= battCutHighVolt) {
    if (reasonOut != nullptr) *reasonOut = "BATT_HIGH_CUTOFF";
    return true;
  }
  if (battVolt <= battCutLowVolt) {
    if (reasonOut != nullptr) *reasonOut = "BATT_LOW_CUTOFF";
    return true;
  }
  return false;
}

void checkBatteryProtection(bool motorActiveMode) {
  // 保護OFF / 未接続 (N/C) / モーター非駆動時はタイマーをリセット
  if (!battProtEnabled || !battInitialized || battVolt < BATT_NC_THRESHOLD_V || !motorActiveMode) {
    battLowStartMs  = 0;
    battHighStartMs = 0;
    return;
  }

  uint32_t nowMs = millis();

  // 高電圧保護 (過電圧焼損防止)
  if (battVolt >= battCutHighVolt) {
    if (battHighStartMs == 0) {
      battHighStartMs = nowMs;
    } else if (nowMs - battHighStartMs >= BATT_HIGH_DEBOUNCE_MS) {
      battHighStartMs = 0;
      battLowStartMs  = 0;
      stopAllMotors("BATT_HIGH_CUTOFF");
      return;
    }
  } else {
    battHighStartMs = 0;
  }

  // 低電圧保護 (過放電防止)
  if (battVolt <= battCutLowVolt) {
    if (battLowStartMs == 0) {
      battLowStartMs = nowMs;
    } else if (nowMs - battLowStartMs >= BATT_LOW_DEBOUNCE_MS) {
      battLowStartMs  = 0;
      battHighStartMs = 0;
      stopAllMotors("BATT_LOW_CUTOFF");
      return;
    }
  } else {
    battLowStartMs = 0;
  }
}

// ============================================================================
// BMX055 初期化・読み出し (RP2040 での Mag 安定動作のため STOP あり・1バイト読み出し)
// ============================================================================
static void writeReg(uint8_t devAddr, uint8_t reg, uint8_t val) {
  BMX_WIRE.beginTransmission(devAddr);
  BMX_WIRE.write(reg);
  BMX_WIRE.write(val);
  BMX_WIRE.endTransmission();
}

static bool readRegsByteByByte(uint8_t devAddr, uint8_t startReg, uint8_t* buf, uint8_t len) {
  for (uint8_t i = 0; i < len; i++) {
    BMX_WIRE.beginTransmission(devAddr);
    BMX_WIRE.write((uint8_t)(startReg + i));
    if (BMX_WIRE.endTransmission() != 0) {
      return false;
    }
    if (BMX_WIRE.requestFrom(devAddr, (uint8_t)1) != 1) {
      return false;
    }
    buf[i] = BMX_WIRE.read();
  }
  return true;
}

void BMX055_Init() {
  // --- 加速度センサ初期化 ---
  writeReg(ADDR_ACCL, 0x0F, 0x03);        // +/- 2g
  delay(10);
  writeReg(ADDR_ACCL, 0x10, ACCL_BW_REG); // BW = 31.25 Hz (プロペラ振動除去)
  delay(10);
  writeReg(ADDR_ACCL, 0x11, 0x00);        // Normal mode
  delay(10);

  // --- ジャイロスコープ初期化 ---
  writeReg(ADDR_GYRO, 0x0F, 0x04);        // +/- 125 deg/s
  delay(10);
  writeReg(ADDR_GYRO, 0x10, GYRO_BW_REG); // ODR = 200 Hz, BW = 23 Hz
  delay(10);
  writeReg(ADDR_GYRO, 0x11, 0x00);        // Normal mode
  delay(10);

  // --- 地磁気センサ初期化 (実機確認済み手順) ---
  writeReg(ADDR_MAG, 0x4B, 0x83); // Soft reset + Power Control = 1
  delay(100);
  writeReg(ADDR_MAG, 0x4B, 0x01); // Sleep mode 確定
  delay(100);
  writeReg(ADDR_MAG, 0x4C, 0x00); // Normal Mode, ODR = 10 Hz
  delay(10);
  writeReg(ADDR_MAG, 0x4E, 0x84); // X/Y/Z 軸有効
  delay(10);
  writeReg(ADDR_MAG, 0x51, 0x04); // REPXY = 9
  delay(10);
  writeReg(ADDR_MAG, 0x52, 0x16); // REPZ
  delay(10);
}

void BMX055_Accl() {
  uint8_t data[6] = {0};
  if (!readRegsByteByByte(ADDR_ACCL, 0x02, data, 6)) return;

  int rawX = (((int)data[1] << 8) | (data[0] & 0xF0)) >> 4;
  if (rawX > 2047) rawX -= 4096;
  int rawY = (((int)data[3] << 8) | (data[2] & 0xF0)) >> 4;
  if (rawY > 2047) rawY -= 4096;
  int rawZ = (((int)data[5] << 8) | (data[4] & 0xF0)) >> 4;
  if (rawZ > 2047) rawZ -= 4096;

  axRaw = rawX / 1024.0f;
  ayRaw = rawY / 1024.0f;
  azRaw = rawZ / 1024.0f;

  axCal = axRaw;
  ayCal = ayRaw;
  azCal = azRaw;
}

void BMX055_Gyro() {
  uint8_t data[6] = {0};
  if (!readRegsByteByByte(ADDR_GYRO, 0x02, data, 6)) return;

  int rawX = ((int)data[1] << 8) | data[0];
  if (rawX > 32767) rawX -= 65536;
  int rawY = ((int)data[3] << 8) | data[2];
  if (rawY > 32767) rawY -= 65536;
  int rawZ = ((int)data[5] << 8) | data[4];
  if (rawZ > 32767) rawZ -= 65536;

  gxRaw = rawX / 262.4f;
  gyRaw = rawY / 262.4f;
  gzRaw = rawZ / 262.4f;

  gxCal = gxRaw - gyroBiasX;
  gyCal = gyRaw - gyroBiasY;
  gzCal = gzRaw - gyroBiasZ;
}

void BMX055_Mag() {
  uint8_t data[8] = {0};
  if (!readRegsByteByByte(ADDR_MAG, 0x42, data, 8)) return;

  int rawX = ((int)data[1] << 5) | (data[0] >> 3);
  if (rawX > 4095) rawX -= 8192;
  int rawY = ((int)data[3] << 5) | (data[2] >> 3);
  if (rawY > 4095) rawY -= 8192;
  int rawZ = ((int)data[5] << 7) | (data[4] >> 1);
  if (rawZ > 16383) rawZ -= 32768;

  mxRaw = (float)rawX;
  myRaw = (float)rawY;
  mzRaw = (float)rawZ;
}

// ============================================================================
// Step 1: 静止オフセット自動キャリブレーション
// ============================================================================
void startStaticCalibration() {
  stopAllMotors(nullptr);
  currentMode    = MODE_CAL_STATIC;
  calStaticCount = 0;
  sumGx = sumGy = sumGz = 0.0;
  sumAx = sumAy = sumAz = 0.0;
  Serial.println("#INFO,CAL_STATIC_START");
}

void updateStaticCalibration() {
  setMotorPWM(0, 0, 0, 0);
  sumGx += gxRaw;
  sumGy += gyRaw;
  sumGz += gzRaw;
  sumAx += axRaw;
  sumAy += ayRaw;
  sumAz += azRaw;
  calStaticCount++;

  if (calStaticCount >= CAL_STATIC_SAMPLES) {
    gyroBiasX = (float)(sumGx / calStaticCount);
    gyroBiasY = (float)(sumGy / calStaticCount);
    gyroBiasZ = (float)(sumGz / calStaticCount);

    float avgAx = (float)(sumAx / calStaticCount);
    float avgAy = (float)(sumAy / calStaticCount);
    float avgAz = (float)(sumAz / calStaticCount);

    // 静止時の加速度重力ベクトルから水平オフセットを算出
    rollOffsetDeg  = atan2f(avgAy, avgAz) * 180.0f / PI;
    pitchOffsetDeg = atan2f(-avgAx, sqrtf(avgAy * avgAy + avgAz * avgAz)) * 180.0f / PI;

    calStaticDone = true;
    currentMode   = MODE_DISARM;
    Serial.print("#INFO,CAL_STATIC_DONE,gBias=");
    Serial.print(gyroBiasX, 3); Serial.print("/");
    Serial.print(gyroBiasY, 3); Serial.print("/");
    Serial.print(gyroBiasZ, 3); Serial.print(",levelOff=");
    Serial.print(rollOffsetDeg, 2); Serial.print("/");
    Serial.println(pitchOffsetDeg, 2);
  }
}

// ============================================================================
// Step 2: 単独モーター駆動による配置・ミキシング自動同定
// ============================================================================
void startMotorIdCalibration(uint16_t testPwm, uint16_t biasPwm) {
  stopAllMotors(nullptr);
  if (testPwm < 80)  testPwm = DEFAULT_CAL_MOTOR_PWM;
  if (testPwm > pwmSafeMax) testPwm = pwmSafeMax;
  if (biasPwm > testPwm / 2) biasPwm = testPwm / 2;

  calMotorTestPwm = testPwm;
  calMotorBiasPwm = biasPwm;
  calMotorIdx     = 0;
  calMotorPhase   = MID_BASELINE;
  calMotorPhaseMs = millis();
  midBaseSamples  = 0;
  midPulseSamples = 0;
  midBaseRoll = midBasePitch = midBaseGx = midBaseGy = midBaseGz = 0.0;
  midPulseRoll = midPulsePitch = midPulseGx = midPulseGy = midPulseGz = 0.0;
  currentMode     = MODE_CAL_MOTOR_ID;
  lastCmdMs       = millis();

  Serial.print("#INFO,CAL_MOTOR_START,pwm=");
  Serial.print(calMotorTestPwm);
  Serial.print(",bias=");
  Serial.println(calMotorBiasPwm);
}

void updateMotorIdCalibration() {
  uint32_t elapsed = millis() - calMotorPhaseMs;

  if (calMotorPhase == MID_BASELINE) {
    setMotorPWM(calMotorBiasPwm, calMotorBiasPwm, calMotorBiasPwm, calMotorBiasPwm);
    midBaseRoll  += rollDeg;
    midBasePitch += pitchDeg;
    midBaseGx    += gxCal;
    midBaseGy    += gyCal;
    midBaseGz    += gzCal;
    midBaseSamples++;

    if (elapsed >= CAL_MOTOR_BASE_MS && midBaseSamples > 0) {
      calMotorPhase   = MID_PULSE;
      calMotorPhaseMs = millis();
      midPulseSamples = 0;
      midPulseRoll = midPulsePitch = midPulseGx = midPulseGy = midPulseGz = 0.0;
    }
  } else if (calMotorPhase == MID_PULSE) {
    uint16_t p[4] = {calMotorBiasPwm, calMotorBiasPwm, calMotorBiasPwm, calMotorBiasPwm};
    p[calMotorIdx] = calMotorTestPwm;
    setMotorPWM(p[0], p[1], p[2], p[3]);

    // 過大傾斜があれば安全のため即停止
    if (fabsf(rollDeg) > maxTiltDeg || fabsf(pitchDeg) > maxTiltDeg) {
      stopAllMotors("CAL_MOTOR_TILT_LIMIT");
      return;
    }

    midPulseRoll  += rollDeg;
    midPulsePitch += pitchDeg;
    midPulseGx    += gxCal;
    midPulseGy    += gyCal;
    midPulseGz    += gzCal;
    midPulseSamples++;

    if (elapsed >= CAL_MOTOR_PULSE_MS && midPulseSamples > 0) {
      setMotorPWM(0, 0, 0, 0);
      float dRoll  = (float)(midPulseRoll  / midPulseSamples - midBaseRoll  / midBaseSamples);
      float dPitch = (float)(midPulsePitch / midPulseSamples - midBasePitch / midBaseSamples);
      float dGx    = (float)(midPulseGx    / midPulseSamples - midBaseGx    / midBaseSamples);
      float dGy    = (float)(midPulseGy    / midPulseSamples - midBaseGy    / midBaseSamples);
      float dGz    = (float)(midPulseGz    / midPulseSamples - midBaseGz    / midBaseSamples);

      // 傾き応答と角速度応答を合成して各軸への効き具合を評価
      midRespRoll[calMotorIdx]  = dRoll  + 0.15f * dGx;
      midRespPitch[calMotorIdx] = dPitch + 0.15f * dGy;
      midRespYaw[calMotorIdx]   = dGz;

      Serial.print("#MOTOR_ID,");
      Serial.print(calMotorIdx); Serial.print(",");
      Serial.print(calMotorTestPwm); Serial.print(",");
      Serial.print(dRoll, 3); Serial.print(",");
      Serial.print(dPitch, 3); Serial.print(",");
      Serial.print(dGx, 3); Serial.print(",");
      Serial.print(dGy, 3); Serial.print(",");
      Serial.println(dGz, 3);

      calMotorPhase   = MID_SETTLE;
      calMotorPhaseMs = millis();
    }
  } else {
    setMotorPWM(0, 0, 0, 0);
    if (elapsed >= CAL_MOTOR_SETTLE_MS) {
      calMotorIdx++;
      if (calMotorIdx >= 4) {
        finalizeMotorIdCalibration();
      } else {
        calMotorPhase   = MID_BASELINE;
        calMotorPhaseMs = millis();
        midBaseSamples  = 0;
        midBaseRoll = midBasePitch = midBaseGx = midBaseGy = midBaseGz = 0.0;
      }
    }
  }
}

void finalizeMotorIdCalibration() {
  // 最大応答で正規化し、水平回復に使う負帰還ミキシング係数へ変換
  // 例: モーター i を増やすと +Roll に傾くなら、Roll誤差 (target=0 - roll) に対して同じ符号で効かせる
  float maxR = 0.5f, maxP = 0.5f, maxY = 1.0f;
  for (int i = 0; i < 4; i++) {
    if (fabsf(midRespRoll[i])  > maxR) maxR = fabsf(midRespRoll[i]);
    if (fabsf(midRespPitch[i]) > maxP) maxP = fabsf(midRespPitch[i]);
    if (fabsf(midRespYaw[i])   > maxY) maxY = fabsf(midRespYaw[i]);
  }

  for (int i = 0; i < 4; i++) {
    // モーター i の出力増加が +Roll を生む => Roll角を戻す u_roll = kp*(0 - roll) に正の係数で乗算
    mixRoll[i]  = constrain(midRespRoll[i]  / maxR, -1.0f, 1.0f);
    mixPitch[i] = constrain(midRespPitch[i] / maxP, -1.0f, 1.0f);
    mixYaw[i]   = constrain(midRespYaw[i]   / maxY, -1.0f, 1.0f);

    // 推定配置ラベル (直感的な象限分類)
    if (fabsf(midRespRoll[i]) < 0.25f && fabsf(midRespPitch[i]) < 0.25f) {
      motorPos[i] = POS_UNKNOWN;
    } else if (mixPitch[i] >= 0.0f && mixRoll[i] < 0.0f) {
      motorPos[i] = POS_FR;
    } else if (mixPitch[i] >= 0.0f && mixRoll[i] >= 0.0f) {
      motorPos[i] = POS_FL;
    } else if (mixPitch[i] < 0.0f && mixRoll[i] >= 0.0f) {
      motorPos[i] = POS_RL;
    } else {
      motorPos[i] = POS_RR;
    }
  }

  calMotorDone = true;
  currentMode  = MODE_DISARM;
  setMotorPWM(0, 0, 0, 0);
  Serial.println("#INFO,CAL_MOTOR_DONE");
  sendParams();
}

// ============================================================================
// Step 3: 水平姿勢維持 + 学習済みトリム + 自動上昇制御
// ============================================================================
void updateAutoLevelControl(float dt) {
  // 過大傾斜フェイルセーフ
  if (fabsf(rollDeg) > maxTiltDeg || fabsf(pitchDeg) > maxTiltDeg) {
    stopAllMotors("TILT_CUTOFF");
    return;
  }

  // 自動上昇ランプ: 傾きが許容範囲内のときのみベーススロットルを緩やかに上昇
  if (climbActive) {
    float maxErr = fmaxf(fabsf(rollDeg), fabsf(pitchDeg));
    if (maxErr <= CLIMB_HOLD_TILT_DEG) {
      if (baseThrottle < climbTargetThr) {
        baseThrottle += climbRatePerSec * dt;
        if (baseThrottle >= climbTargetThr) {
          baseThrottle = climbTargetThr;
          climbActive  = false;
          Serial.println("#INFO,CLIMB_REACHED");
        }
      } else {
        climbActive = false;
      }
    }
  }

  if (baseThrottle < 20.0f) {
    integralRoll  = 0.0f;
    integralPitch = 0.0f;
    setMotorPWM(0, 0, 0, 0);
    return;
  }

  // 目標角 (0 deg, 0 deg) に対する誤差
  float errRoll  = 0.0f - rollDeg;
  float errPitch = 0.0f - pitchDeg;

  // テストベイ接地中の低スロットル域では積分項をリセットし、離陸時のワインドアップを防止
  if (baseThrottle >= PID_I_ACTIVE_THR) {
    integralRoll  = constrain(integralRoll  + errRoll  * dt, -PID_I_LIMIT, PID_I_LIMIT);
    integralPitch = constrain(integralPitch + errPitch * dt, -PID_I_LIMIT, PID_I_LIMIT);
  } else {
    integralRoll  = 0.0f;
    integralPitch = 0.0f;
  }

  // 微分項はジャイロ角速度を使用し微分キックを防止
  float uRoll  = kpRoll  * errRoll  + kiRoll  * integralRoll  - kdRoll  * gxCal;
  float uPitch = kpPitch * errPitch + kiPitch * integralPitch - kdPitch * gyCal;
  uRoll  = constrain(uRoll,  -PID_OUT_LIMIT, PID_OUT_LIMIT);
  uPitch = constrain(uPitch, -PID_OUT_LIMIT, PID_OUT_LIMIT);

  uint16_t out[4];
  for (int i = 0; i < 4; i++) {
    float ffTrim = trimA[i] + trimB[i] * baseThrottle;
    float cmd    = baseThrottle + ffTrim + mixRoll[i] * uRoll + mixPitch[i] * uPitch;
    if (cmd < 0.0f) cmd = 0.0f;
    if (cmd > (float)pwmSafeMax) cmd = (float)pwmSafeMax;
    out[i] = (uint16_t)lroundf(cmd);
  }
  setMotorPWM(out[0], out[1], out[2], out[3]);
}

// ============================================================================
// シリアルコマンド処理 (PC -> RP2040)
// ============================================================================
void pollSerialCommands() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      cmdBuf[cmdLen] = '\0';
      if (cmdLen > 0) {
        handleCommand(cmdBuf);
      }
      cmdLen = 0;
    } else if (cmdLen < sizeof(cmdBuf) - 1) {
      cmdBuf[cmdLen++] = c;
    }
  }
}

void handleCommand(char* line) {
  lastCmdMs = millis();

  if (strcmp(line, "STOP") == 0) {
    stopAllMotors("CMD_STOP");
    return;
  }
  if (strcmp(line, "PING") == 0) {
    return;
  }
  if (strcmp(line, "CAL_STATIC") == 0) {
    startStaticCalibration();
    return;
  }
  if (strcmp(line, "GET_PARAMS") == 0) {
    sendParams();
    return;
  }
  if (strcmp(line, "BATT_RESET_MIN") == 0) {
    battMinVolt = (battVolt >= BATT_NC_THRESHOLD_V) ? battVolt : 0.0f;
    Serial.println("#INFO,BATT_MIN_RESET");
    sendBatteryTelemetry();
    return;
  }

  char* token = strtok(line, ",");
  if (token == nullptr) return;

  if (strcmp(token, "MODE") == 0) {
    char* mStr = strtok(nullptr, ",");
    if (mStr != nullptr) {
      int m = atoi(mStr);
      if (m == MODE_DISARM) {
        stopAllMotors("MODE_DISARM");
      } else if (m == MODE_MANUAL) {
        const char* blockReason = nullptr;
        if (isBatteryVoltageBlocked(&blockReason)) {
          stopAllMotors(blockReason);
        } else {
          climbActive = false;
          currentMode = MODE_MANUAL;
          Serial.println("#INFO,MODE_MANUAL");
        }
      } else if (m == MODE_AUTO_LEVEL) {
        const char* blockReason = nullptr;
        if (isBatteryVoltageBlocked(&blockReason)) {
          stopAllMotors(blockReason);
        } else {
          integralRoll  = 0.0f;
          integralPitch = 0.0f;
          climbActive   = false;
          currentMode   = MODE_AUTO_LEVEL;
          Serial.println("#INFO,MODE_AUTO_LEVEL");
        }
      }
    }
  } else if (strcmp(token, "PWM") == 0) {
    uint16_t vals[4];
    for (int i = 0; i < 4; i++) {
      char* s = strtok(nullptr, ",");
      if (s == nullptr) return;
      int v = atoi(s);
      if (v < 0) v = 0;
      if (v > (int)pwmSafeMax) v = pwmSafeMax;
      vals[i] = (uint16_t)v;
    }
    for (int i = 0; i < 4; i++) manualPwm[i] = vals[i];
  } else if (strcmp(token, "THR") == 0) {
    char* s = strtok(nullptr, ",");
    if (s != nullptr) {
      climbActive  = false;
      baseThrottle = constrain((float)atof(s), 0.0f, (float)pwmSafeMax);
    }
  } else if (strcmp(token, "CLIMB") == 0) {
    char* tStr = strtok(nullptr, ",");
    char* rStr = strtok(nullptr, ",");
    if (tStr != nullptr && rStr != nullptr) {
      const char* blockReason = nullptr;
      if (isBatteryVoltageBlocked(&blockReason)) {
        stopAllMotors(blockReason);
        return;
      }
      climbTargetThr  = constrain((float)atof(tStr), 0.0f, (float)pwmSafeMax);
      climbRatePerSec = constrain((float)atof(rStr), 5.0f, 400.0f);
      if (currentMode != MODE_AUTO_LEVEL) {
        integralRoll  = 0.0f;
        integralPitch = 0.0f;
        currentMode   = MODE_AUTO_LEVEL;
      }
      climbActive = true;
      Serial.print("#INFO,CLIMB_START,target=");
      Serial.print(climbTargetThr, 1);
      Serial.print(",rate=");
      Serial.println(climbRatePerSec, 1);
    }
  } else if (strcmp(token, "CAL_MOTOR") == 0) {
    const char* blockReason = nullptr;
    if (isBatteryVoltageBlocked(&blockReason)) {
      stopAllMotors(blockReason);
      return;
    }
    char* pStr = strtok(nullptr, ",");
    char* bStr = strtok(nullptr, ",");
    uint16_t testPwm = (pStr != nullptr) ? (uint16_t)atoi(pStr) : DEFAULT_CAL_MOTOR_PWM;
    uint16_t biasPwm = (bStr != nullptr) ? (uint16_t)atoi(bStr) : DEFAULT_CAL_MOTOR_BIAS;
    startMotorIdCalibration(testPwm, biasPwm);
  } else if (strcmp(token, "PID") == 0) {
    char* s[6];
    for (int i = 0; i < 6; i++) {
      s[i] = strtok(nullptr, ",");
      if (s[i] == nullptr) return;
    }
    kpRoll  = atof(s[0]); kiRoll  = atof(s[1]); kdRoll  = atof(s[2]);
    kpPitch = atof(s[3]); kiPitch = atof(s[4]); kdPitch = atof(s[5]);
    Serial.println("#INFO,PID_UPDATED");
    sendParams();
  } else if (strcmp(token, "POS") == 0) {
    char* idxStr = strtok(nullptr, ",");
    char* posStr = strtok(nullptr, ",");
    if (idxStr == nullptr || posStr == nullptr) return;
    int idx = atoi(idxStr);
    int pos = atoi(posStr);
    if (idx >= 0 && idx < 4 && pos >= POS_FR && pos <= POS_RR) {
      motorPos[idx] = (uint8_t)pos;
      // 選択された配置象限に応じて標準 X 配置のミキシング符号を更新
      switch (pos) {
        case POS_FR: mixRoll[idx] = -1.0f; mixPitch[idx] = +1.0f; mixYaw[idx] = +1.0f; break;
        case POS_FL: mixRoll[idx] = +1.0f; mixPitch[idx] = +1.0f; mixYaw[idx] = -1.0f; break;
        case POS_RL: mixRoll[idx] = +1.0f; mixPitch[idx] = -1.0f; mixYaw[idx] = +1.0f; break;
        case POS_RR: mixRoll[idx] = -1.0f; mixPitch[idx] = -1.0f; mixYaw[idx] = -1.0f; break;
      }
      // 4 モーターすべて重複なく FR/FL/RL/RR が割り当てられていれば設定完了フラグを ON
      uint8_t mask = 0;
      for (int i = 0; i < 4; i++) {
        if (motorPos[i] >= POS_FR && motorPos[i] <= POS_RR) {
          mask |= (uint8_t)(1u << (motorPos[i] - 1));
        }
      }
      calMotorDone = (mask == 0x0F);
      Serial.print("#INFO,POS_UPDATED,");
      Serial.print(idx); Serial.print(",");
      Serial.println(pos);
      sendParams();
    }
  } else if (strcmp(token, "MIX") == 0) {
    char* s[4];
    for (int i = 0; i < 4; i++) {
      s[i] = strtok(nullptr, ",");
      if (s[i] == nullptr) return;
    }
    char* posStr = strtok(nullptr, ",");
    int idx = atoi(s[0]);
    if (idx >= 0 && idx < 4) {
      mixRoll[idx]  = constrain((float)atof(s[1]), -1.0f, 1.0f);
      mixPitch[idx] = constrain((float)atof(s[2]), -1.0f, 1.0f);
      mixYaw[idx]   = constrain((float)atof(s[3]), -1.0f, 1.0f);
      if (posStr != nullptr) {
        int p = atoi(posStr);
        if (p >= POS_UNKNOWN && p <= POS_RR) motorPos[idx] = (uint8_t)p;
      } else {
        if (mixPitch[idx] >= 0.0f && mixRoll[idx] < 0.0f)       motorPos[idx] = POS_FR;
        else if (mixPitch[idx] >= 0.0f && mixRoll[idx] >= 0.0f) motorPos[idx] = POS_FL;
        else if (mixPitch[idx] < 0.0f && mixRoll[idx] >= 0.0f)  motorPos[idx] = POS_RL;
        else                                                     motorPos[idx] = POS_RR;
      }
      calMotorDone  = true;
      Serial.print("#INFO,MIX_UPDATED,");
      Serial.println(idx);
      sendParams();
    }
  } else if (strcmp(token, "TRIM") == 0) {
    char* s[3];
    for (int i = 0; i < 3; i++) {
      s[i] = strtok(nullptr, ",");
      if (s[i] == nullptr) return;
    }
    int idx = atoi(s[0]);
    if (idx >= 0 && idx < 4) {
      trimA[idx] = constrain((float)atof(s[1]), -300.0f, 300.0f);
      trimB[idx] = constrain((float)atof(s[2]), -0.5f, 0.5f);
      Serial.print("#INFO,TRIM_UPDATED,");
      Serial.println(idx);
      sendParams();
    }
  } else if (strcmp(token, "LIMIT") == 0) {
    char* pStr = strtok(nullptr, ",");
    char* tStr = strtok(nullptr, ",");
    if (pStr != nullptr) {
      int p = atoi(pStr);
      pwmSafeMax = (uint16_t)constrain(p, 100, (int)PWM_MAX);
      for (int i = 0; i < 4; i++) {
        if (manualPwm[i] > pwmSafeMax) manualPwm[i] = pwmSafeMax;
      }
      if (baseThrottle > (float)pwmSafeMax) baseThrottle = (float)pwmSafeMax;
      if (climbTargetThr > (float)pwmSafeMax) climbTargetThr = (float)pwmSafeMax;
    }
    if (tStr != nullptr) {
      maxTiltDeg = constrain((float)atof(tStr), 10.0f, 80.0f);
    }
    Serial.print("#INFO,LIMIT_UPDATED,pwmMax=");
    Serial.print(pwmSafeMax);
    Serial.print(",tilt=");
    Serial.println(maxTiltDeg, 1);
    sendParams();
  } else if (strcmp(token, "PWMCFG") == 0) {
    char* fStr = strtok(nullptr, ",");
    char* dStr = strtok(nullptr, ",");
    char* sStr = strtok(nullptr, ",");
    char* pStr = strtok(nullptr, ",");
    if (fStr != nullptr) {
      long f = atol(fStr);
      if (f < (long)PWM_FREQ_MIN) f = PWM_FREQ_MIN;
      if (f > (long)PWM_FREQ_MAX) f = PWM_FREQ_MAX;
      pwmFreqHz = (uint32_t)f;
    }
    if (dStr != nullptr) {
      pwmDriveMa = normalizeDriveMa(atoi(dStr));
    }
    if (sStr != nullptr) {
      pwmFastSlew = (atoi(sStr) != 0);
    }
    if (pStr != nullptr) {
      pwmPhaseShift = (atoi(pStr) != 0);
    }
    applyPwmHardwareConfig();
    Serial.print("#INFO,PWMCFG_UPDATED,freq=");
    Serial.print(pwmFreqHz);
    Serial.print(",drv=");
    Serial.print(pwmDriveMa);
    Serial.print("mA,slew=");
    Serial.print(pwmFastSlew ? "FAST" : "SLOW");
    Serial.print(",phase=");
    Serial.println(pwmPhaseShift ? "STAGGER" : "SYNC");
    sendParams();
  } else if (strcmp(token, "BATTCAL") == 0) {
    char* rStr = strtok(nullptr, ",");
    char* wStr = strtok(nullptr, ",");
    if (rStr != nullptr) {
      battDivRatio = constrain((float)atof(rStr), 1.0f, 10.0f);
    }
    if (wStr != nullptr) {
      battWarnVolt = constrain((float)atof(wStr), 2.5f, 10.0f);
    }
    battInitialized = false;
    updateBatteryVoltage();
    Serial.print("#INFO,BATT_CAL_UPDATED,div=");
    Serial.print(battDivRatio, 3);
    Serial.print(",warn=");
    Serial.println(battWarnVolt, 2);
    sendBatteryTelemetry();
  } else if (strcmp(token, "BATTPROT") == 0) {
    char* eStr = strtok(nullptr, ",");
    char* lStr = strtok(nullptr, ",");
    char* hStr = strtok(nullptr, ",");
    char* hwStr = strtok(nullptr, ",");
    if (eStr != nullptr) {
      battProtEnabled = (atoi(eStr) != 0);
    }
    if (lStr != nullptr) {
      battCutLowVolt = constrain((float)atof(lStr), 2.50f, 10.00f);
    }
    if (hStr != nullptr) {
      battCutHighVolt = constrain((float)atof(hStr), 3.50f, 12.00f);
    }
    if (battCutHighVolt < battCutLowVolt + 0.30f) {
      battCutHighVolt = battCutLowVolt + 0.30f;
    }
    // コーション閾値をカットオフ値に連動 (明示指定があれば優先)
    battWarnVolt = battCutLowVolt + 0.20f;
    if (hwStr != nullptr) {
      battHighWarnVolt = constrain((float)atof(hwStr), battCutLowVolt + 0.20f, battCutHighVolt);
    } else {
      battHighWarnVolt = battCutHighVolt - 0.25f;
      if (battHighWarnVolt < battCutLowVolt + 0.20f) {
        battHighWarnVolt = battCutLowVolt + 0.20f;
      }
    }
    battLowStartMs  = 0;
    battHighStartMs = 0;
    Serial.print("#INFO,BATT_PROT_UPDATED,en=");
    Serial.print(battProtEnabled ? 1 : 0);
    Serial.print(",low=");
    Serial.print(battCutLowVolt, 2);
    Serial.print(",hiWarn=");
    Serial.print(battHighWarnVolt, 2);
    Serial.print(",high=");
    Serial.println(battCutHighVolt, 2);
    sendBatteryTelemetry();
  }
}

// ============================================================================
// テレメトリ送信 (RP2040 -> PC)
// ============================================================================
void sendTelemetry() {
  Serial.print(PKT_GYRO); Serial.print(",");
  Serial.print(gxCal, 2); Serial.print(",");
  Serial.print(gyCal, 2); Serial.print(",");
  Serial.println(gzCal, 2);

  Serial.print(PKT_ACCL); Serial.print(",");
  Serial.print(axCal, 3); Serial.print(",");
  Serial.print(ayCal, 3); Serial.print(",");
  Serial.println(azCal, 3);

  Serial.print(PKT_MAG); Serial.print(",");
  Serial.print(mxRaw, 1); Serial.print(",");
  Serial.print(myRaw, 1); Serial.print(",");
  Serial.println(mzRaw, 1);

  Serial.print(PKT_ROT); Serial.print(",");
  Serial.print(rollDeg, 2); Serial.print(",");
  Serial.print(pitchDeg, 2); Serial.print(",");
  Serial.println(yawDeg, 2);

  Serial.print(PKT_PWM); Serial.print(",");
  Serial.print(actualPwm[0]); Serial.print(",");
  Serial.print(actualPwm[1]); Serial.print(",");
  Serial.print(actualPwm[2]); Serial.print(",");
  Serial.print(actualPwm[3]); Serial.print(",");
  Serial.println(baseThrottle, 1);

  uint8_t armed = (currentMode == MODE_MANUAL || currentMode == MODE_AUTO_LEVEL || currentMode == MODE_CAL_MOTOR_ID) ? 1 : 0;
  Serial.print(PKT_STATUS); Serial.print(",");
  Serial.print((int)currentMode); Serial.print(",");
  Serial.print((int)armed); Serial.print(",");
  Serial.print(calStaticDone ? 1 : 0); Serial.print(",");
  Serial.print(calMotorDone ? 1 : 0); Serial.print(",");
  Serial.print(pwmSafeMax); Serial.print(",");
  Serial.println(climbActive ? 1 : 0);

  if (((loopCounter / TELEMETRY_DIVIDER) % 2) == 0) {
    sendBatteryTelemetry();
  }
}

void sendParams() {
  Serial.print(PKT_PID); Serial.print(",");
  Serial.print(kpRoll, 3); Serial.print(",");
  Serial.print(kiRoll, 3); Serial.print(",");
  Serial.print(kdRoll, 3); Serial.print(",");
  Serial.print(kpPitch, 3); Serial.print(",");
  Serial.print(kiPitch, 3); Serial.print(",");
  Serial.println(kdPitch, 3);

  for (int i = 0; i < 4; i++) {
    Serial.print(PKT_MOTOR); Serial.print(",");
    Serial.print(i); Serial.print(",");
    Serial.print(mixRoll[i], 3); Serial.print(",");
    Serial.print(mixPitch[i], 3); Serial.print(",");
    Serial.print(mixYaw[i], 3); Serial.print(",");
    Serial.print(trimA[i], 2); Serial.print(",");
    Serial.print(trimB[i], 4); Serial.print(",");
    Serial.println((int)motorPos[i]);
  }

  Serial.print(PKT_PWM_CFG); Serial.print(",");
  Serial.print(pwmFreqHz); Serial.print(",");
  Serial.print(pwmDriveMa); Serial.print(",");
  Serial.print(pwmFastSlew ? 1 : 0); Serial.print(",");
  Serial.print(pwmPhaseShift ? 1 : 0); Serial.print(",");
  Serial.println(maxTiltDeg, 1);

  sendBatteryTelemetry();
}

// ============================================================================
// setup / loop
// ============================================================================
void setup() {
  // 1. 起動直後に必ず全モーター停止 & ADC 初期化
  setupMotorPWM();
  analogReadResolution(12);
  pinMode(BATT_ADC_PIN, INPUT);
  updateBatteryVoltage();

  // 2. I2C & シリアル初期化
  BMX_WIRE.begin();
  Serial.begin(SERIAL_BAUD);
  while (!Serial && millis() < 3000) {
    delay(10);
  }

  // 3. BMX055 & Madgwick 初期化
  BMX055_Init();
  delay(200);
  madgwickFilter.begin(CONTROL_LOOP_HZ);

  lastCmdMs  = millis();
  lastLoopUs = micros();

  Serial.println("#INFO,BOOT_OK,MODE_DISARM");
  sendParams();
}

void loop() {
  // シリアルコマンドを逐次処理
  pollSerialCommands();

  // 100 Hz 固定周期制御
  uint32_t nowUs = micros();
  if ((uint32_t)(nowUs - lastLoopUs) < CONTROL_PERIOD_US) {
    return;
  }
  float dt = (nowUs - lastLoopUs) * 1e-6f;
  if (dt <= 0.0f || dt > 0.1f) dt = 1.0f / CONTROL_LOOP_HZ;
  lastLoopUs = nowUs;

  // 1. センサ読み取り (Gyro/Accl: 100 Hz, Mag & Batt: 20 Hz)
  BMX055_Gyro();
  BMX055_Accl();
  if (loopCounter % MAG_READ_DIVIDER == 0) {
    BMX055_Mag();
  }
  if (loopCounter % BATT_READ_DIVIDER == 0) {
    updateBatteryVoltage();
  }

  // 2. Madgwick 姿勢推定
  madgwickFilter.update(gxCal, gyCal, gzCal, axCal, ayCal, azCal, mxRaw, myRaw, mzRaw);
  rollDeg  = madgwickFilter.getRoll()  - rollOffsetDeg;
  pitchDeg = madgwickFilter.getPitch() - pitchOffsetDeg;
  yawDeg   = madgwickFilter.getYaw();

  // 3. 通信途絶ウォッチドッグ & バッテリー電圧保護 (モーター駆動モード時のみ監視)
  bool motorActiveMode = (currentMode == MODE_MANUAL ||
                          currentMode == MODE_AUTO_LEVEL ||
                          currentMode == MODE_CAL_MOTOR_ID);
  if (motorActiveMode && (millis() - lastCmdMs > WATCHDOG_TIMEOUT_MS)) {
    stopAllMotors("WATCHDOG_TIMEOUT");
    motorActiveMode = false;
  }
  checkBatteryProtection(motorActiveMode);

  // 4. モード別制御実行
  switch (currentMode) {
    case MODE_DISARM:
      setMotorPWM(0, 0, 0, 0);
      break;

    case MODE_MANUAL:
      setMotorPWM(manualPwm[0], manualPwm[1], manualPwm[2], manualPwm[3]);
      break;

    case MODE_CAL_STATIC:
      updateStaticCalibration();
      break;

    case MODE_CAL_MOTOR_ID:
      updateMotorIdCalibration();
      break;

    case MODE_AUTO_LEVEL:
      updateAutoLevelControl(dt);
      break;
  }

  // 5. テレメトリ送信 (50 Hz)
  if (loopCounter % TELEMETRY_DIVIDER == 0) {
    sendTelemetry();
  }

  loopCounter++;
}
