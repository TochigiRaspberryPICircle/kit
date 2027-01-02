#pragma once

#include <Arduino.h>

// ============================================================================
// ハードウェア設定 (Adafruit QT Py RP2040 + BOSCH BMX055)
// ============================================================================

// I2C バス選択 (Earle Philhower コア)
// 端面スルーホールパッド (GPIO24: SDA / GPIO25: SCL, I2C0) -> Wire
// STEMMA QT コネクタ     (GPIO22: SDA1 / GPIO23: SCL1, I2C1) -> Wire1
#define BMX_WIRE Wire

// BMX055 I2C アドレス (JP1, JP2, JP3 = Open)
constexpr uint8_t ADDR_ACCL = 0x19;
constexpr uint8_t ADDR_GYRO = 0x69;
constexpr uint8_t ADDR_MAG  = 0x13;

// モーター PWM ピン (GPIO番号)
// A1=28, A2=27, A3=26, SCK=6
constexpr uint8_t MOTOR_PINS[4] = {28, 27, 26, 6};

// バッテリー電圧監視 ADC ピン (A0 = GPIO29 / ADC3)
// ※ RP2040 ADC 最大入力は 3.3V のため、必ず分圧抵抗 (例: 10kΩ + 10kΩ で分圧比 2.0) 経由で入力すること
constexpr uint8_t  BATT_ADC_PIN        = 29;     // QT Py RP2040 A0 (GPIO29 / ADC3)
constexpr float    ADC_REF_VOLT        = 3.3f;   // RP2040 ADC リファレンス電圧 (V)
constexpr uint16_t ADC_MAX_COUNT       = 4095;   // 12-bit ADC 最大値
constexpr float    DEFAULT_BATT_DIV       = 2.0f;   // 分圧比 (R_top + R_bot) / R_bot (10k+10k = 2.0)
constexpr float    DEFAULT_BATT_WARN_V    = 3.40f;  // 低電圧コーション閾値 (V)
constexpr float    DEFAULT_BATT_WARN_HIGH = 5.50f;  // 高電圧コーション閾値 (V) (警告表示のみ・使用可能)
constexpr bool     DEFAULT_BATT_PROT_EN   = true;   // バッテリー低電圧・高電圧自動停止保護 (初期ON)
constexpr float    DEFAULT_BATT_CUT_LOW   = 3.20f;  // 低電圧自動停止閾値 (V) (PWM=0)
constexpr float    DEFAULT_BATT_CUT_HIGH  = 5.75f;  // 高電圧自動停止閾値 (V) (PWM=0)
constexpr uint32_t BATT_LOW_DEBOUNCE_MS  = 400;    // 低電圧連続検知時間 (ms) (瞬間サグ誤検知防止)
constexpr uint32_t BATT_HIGH_DEBOUNCE_MS = 150;    // 高電圧連続検知時間 (ms) (過電圧焼損防止のため短め)
constexpr float    BATT_NC_THRESHOLD_V   = 0.50f;  // 未接続 (N/C) 判定閾値 (V)
constexpr uint8_t  BATT_READ_DIVIDER   = 5;      // 100 Hz / 5 = 20 Hz 計測
constexpr uint8_t  BATT_ADC_SAMPLES    = 8;      // 1回あたりのマルチサンプリング数
constexpr float    BATT_EMA_ALPHA      = 0.30f;  // 電圧平滑化係数 (0..1)

// ハードウェア PWM 設定 (Processing UI から動的変更可能)
constexpr uint32_t PWM_FREQ              = 24000;  // 初期 PWM 周波数 (Hz)
constexpr uint32_t PWM_FREQ_MIN          = 500;    // 最小 PWM 周波数 (Hz)
constexpr uint32_t PWM_FREQ_MAX          = 50000;  // 最大 PWM 周波数 (Hz)
constexpr uint16_t PWM_MAX               = 2000;   // PWM 分解能 (0..2000)
constexpr uint8_t  DEFAULT_PWM_DRIVE_MA  = 4;      // 初期 GPIO ドライブ強度 (2/4/8/12 mA)
constexpr bool     DEFAULT_PWM_FAST_SLEW = false;  // 初期 GPIO スルーレート (false=SLOW, true=FAST)
constexpr bool     DEFAULT_PWM_STAGGER   = false;  // 初期 PWM 位相分散 (false=SYNC, true=STAGGER)

// ============================================================================
// 制御周期・通信設定
// ============================================================================
constexpr uint32_t SERIAL_BAUD          = 115200;
constexpr float    CONTROL_LOOP_HZ      = 100.0f;   // 100 Hz (10 ms)
constexpr uint32_t CONTROL_PERIOD_US    = 10000;    // 10,000 us
constexpr uint8_t  MAG_READ_DIVIDER     = 5;        // 100 Hz / 5 = 20 Hz
constexpr uint8_t  TELEMETRY_DIVIDER    = 2;        // 100 Hz / 2 = 50 Hz

// BMX055 ハードウェア LPF 設定 (コアレスモーター＋プロペラ振動対策)
constexpr uint8_t  ACCL_BW_REG          = 0x0A;     // Accel BW = 31.25 Hz (振動除去)
constexpr uint8_t  GYRO_BW_REG          = 0x04;     // Gyro ODR = 200 Hz / BW = 23 Hz

// ============================================================================
// 安全リミット定数 (Type C テストベイ向け初期設定)
// ============================================================================
constexpr uint16_t DEFAULT_PWM_SAFE_MAX   = 1000;   // 初期上限 50% (テストベイ安全設定)
constexpr float    DEFAULT_MAX_TILT_DEG   = 30.0f;  // 過大傾斜カットオフ (deg)
constexpr uint32_t WATCHDOG_TIMEOUT_MS    = 1500;   // PC通信途絶フェイルセーフ (ms)
constexpr float    CLIMB_HOLD_TILT_DEG    = 8.0f;   // 自動上昇を一時保留する傾き閾値 (deg)
constexpr float    PID_I_ACTIVE_THR       = 250.0f; // プレート接地時の積分ワインドアップ防止閾値

// ============================================================================
// 自動キャリブレーション設定
// ============================================================================
constexpr uint16_t CAL_STATIC_SAMPLES     = 200;    // 約 2.0 秒 @ 100 Hz
constexpr uint16_t DEFAULT_CAL_MOTOR_PWM  = 350;    // Step 2 単独駆動の標準テスト PWM
constexpr uint16_t DEFAULT_CAL_MOTOR_BIAS = 0;      // Step 2 予圧バイアス PWM (必要時のみ >0)
constexpr uint32_t CAL_MOTOR_BASE_MS      = 350;    // 駆動前ベースライン計測時間
constexpr uint32_t CAL_MOTOR_PULSE_MS     = 500;    // 1モーター単独駆動時間
constexpr uint32_t CAL_MOTOR_SETTLE_MS    = 650;    // 駆動後の静止待機時間

// PID 初期ゲイン (テストベイで微調整前提の保守的な値)
constexpr float DEFAULT_KP_ROLL  = 4.0f;
constexpr float DEFAULT_KI_ROLL  = 0.25f;
constexpr float DEFAULT_KD_ROLL  = 0.80f;
constexpr float DEFAULT_KP_PITCH = 4.0f;
constexpr float DEFAULT_KI_PITCH = 0.25f;
constexpr float DEFAULT_KD_PITCH = 0.80f;
constexpr float PID_I_LIMIT      = 150.0f;
constexpr float PID_OUT_LIMIT    = 350.0f;
