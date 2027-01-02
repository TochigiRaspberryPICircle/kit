#pragma once

#include <Arduino.h>

// テレメトリパケット ID (既存 graph_UI_1280x832.pde 互換 + 拡張)
constexpr uint8_t PKT_GYRO   = 1;  // 1,gx,gy,gz
constexpr uint8_t PKT_ACCL   = 2;  // 2,ax,ay,az
constexpr uint8_t PKT_MAG    = 3;  // 3,mx,my,mz
constexpr uint8_t PKT_ROT    = 4;  // 4,roll,pitch,yaw
constexpr uint8_t PKT_PWM    = 5;  // 5,m1,m2,m3,m4,throttle
constexpr uint8_t PKT_STATUS = 6;  // 6,mode,armed,calStaticDone,calMotorDone,pwmSafeMax,climbing
constexpr uint8_t PKT_PID     = 7;  // 7,kpR,kiR,kdR,kpP,kiP,kdP
constexpr uint8_t PKT_MOTOR   = 8;  // 8,idx,mixR,mixP,mixY,trimA,trimB,posCode
constexpr uint8_t PKT_PWM_CFG = 9;  // 9,freqHz,driveMa,fastSlew,phaseShift,maxTiltDeg
constexpr uint8_t PKT_BATT    = 10; // 10,volt,minVolt,rawAdc,divRatio,lowWarnVolt,protEn,cutLowV,cutHighV,highWarnVolt

enum FlightMode : uint8_t {
  MODE_DISARM       = 0,
  MODE_MANUAL       = 1,
  MODE_CAL_STATIC   = 2,
  MODE_CAL_MOTOR_ID = 3,
  MODE_AUTO_LEVEL   = 4
};

enum MotorPosCode : uint8_t {
  POS_UNKNOWN = 0,
  POS_FR      = 1,  // Front-Right (+Pitch, -Roll)
  POS_FL      = 2,  // Front-Left  (+Pitch, +Roll)
  POS_RL      = 3,  // Rear-Left   (-Pitch, +Roll)
  POS_RR      = 4   // Rear-Right  (-Pitch, -Roll)
};
