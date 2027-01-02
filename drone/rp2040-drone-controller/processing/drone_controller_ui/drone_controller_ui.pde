import processing.serial.*;
import processing.opengl.*;
import javax.swing.JOptionPane;
import java.io.BufferedReader;
import java.io.File;
import java.io.InputStreamReader;
import java.io.PrintWriter;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Date;

// ============================================================================
// プロトコル定数 (firmware/include/protocol.h と一致)
// ============================================================================
static final int PKT_GYRO   = 1;
static final int PKT_ACCL   = 2;
static final int PKT_MAG    = 3;
static final int PKT_ROT    = 4;
static final int PKT_PWM    = 5;
static final int PKT_STATUS = 6;
static final int PKT_PID     = 7;
static final int PKT_MOTOR   = 8;
static final int PKT_PWM_CFG = 9;
static final int PKT_BATT    = 10;

static final int PWM_ABS_MAX  = 2000;
static final int PWM_FREQ_MIN = 500;
static final int PWM_FREQ_MAX = 50000;
static final int[]    FREQ_PRESETS  = {1000, 4000, 8000, 12000, 16000, 24000};
static final String[] FREQ_LABELS   = {"1k", "4k", "8k", "12k", "16k", "24k"};
static final int[]    LIMIT_PRESETS = {1000, 1400, 1600, 1800, 2000};
static final String[] LIMIT_LABELS  = {"50%", "70%", "80%", "90%", "100%"};
static final int[]    DRIVE_OPTIONS = {2, 4, 8, 12};
static final float[]  BATT_LOW_PRESETS  = {3.00, 3.10, 3.20, 3.30, 3.40, 6.40};
static final float[]  BATT_HIGH_PRESETS = {4.30, 4.50, 5.25, 5.75, 8.60};

static final int MODE_DISARM       = 0;
static final int MODE_MANUAL       = 1;
static final int MODE_CAL_STATIC   = 2;
static final int MODE_CAL_MOTOR_ID = 3;
static final int MODE_AUTO_LEVEL   = 4;

static final String[] MODE_NAMES = {
  "DISARM", "MANUAL", "CAL_STATIC", "CAL_MOTOR_ID", "AUTO_LEVEL"
};
static final String[] POS_NAMES = {
  "UNK", "FR", "FL", "RL", "RR"
};

static final int[][] AXIS_COLOR = {
  {220, 70, 70},   // X / Roll (Red)
  {70, 150, 230},  // Y / Pitch (Blue)
  {220, 210, 80}   // Z / Yaw (Yellow)
};

// ============================================================================
// シリアル・テレメトリ状態
// ============================================================================
Serial myPort;
String selectedPortName = null;

float gx = 0, gy = 0, gz = 0;
float ax = 0, ay = 0, az = 1;
float mx = 0, my = 0, mz = 0;
float roll = 0, pitch = 0, yaw = 0;

int[]   actualPwm    = {0, 0, 0, 0};
float   baseThrottle = 0;
int     currentMode  = MODE_DISARM;
boolean isArmed      = false;
boolean calStaticOk  = false;
boolean calMotorOk   = false;
int     pwmSafeMax   = 1000;
boolean isClimbing   = false;

int     pwmFreqHz     = 24000;
int     pwmDriveMa    = 4;
boolean pwmFastSlew   = false;
boolean pwmPhaseShift = false;
float   maxTiltDeg    = 30.0;

// バッテリー電圧監視 & 保護 (A0 / GPIO29)
float   battVolt         = 0.0;
float   battMinVolt      = 0.0;
int     battRawAdc       = 0;
float   battDivRatio     = 2.0;
float   battWarnVolt     = 3.40;
float   battHighWarnVolt = 5.50;
boolean battProtEnabled  = true;
float   battCutLowVolt   = 3.20;
float   battCutHighVolt  = 5.75;
boolean battReceived    = false;
float[] battHist        = new float[196];
int     lastBattHistMs  = 0;

float[] mixR  = {-1, 1, 1, -1};
float[] mixP  = {1, 1, -1, -1};
float[] mixY  = {1, -1, 1, -1};
float[] trimA = {0, 0, 0, 0};
float[] trimB = {0, 0, 0, 0};
int[]   motorPosCode = {1, 2, 3, 4}; // 初期値: M1=FR, M2=FL, M3=RL, M4=RR

String lastEventMsg = "Ready (SPACE = EMERGENCY STOP)";
int    lastPingMs   = 0;

// CSV ロガー (Python ML 連携用)
boolean     logging     = false;
PrintWriter logWriter   = null;
String      logFilePath = "";
int         logSamples  = 0;
int         logStartMs  = 0;

// UI 設定ファイル永続化 (processing/drone_controller_ui/ui_settings.json)
static final String SETTINGS_FILENAME = "ui_settings.json";
boolean settingsLoaded       = false;
boolean pendingApplySettings = false;
int     applySettingsAtMs    = 0;
int     ignoreSyncUntilMs    = 0;
boolean saveAfterMotorId     = false;

// ============================================================================
// 可視化コンポーネント & UI コントロール
// ============================================================================
GraphMonitor gGx, gGy, gGz;
GraphMonitor gAx, gAy, gAz;
GraphMonitor gRoll, gPitch, gYaw;
CircleMonitor cRoll, cPitch;

Slider[] motorSliders = new Slider[4];
Button[] posButtons   = new Button[4]; // M1〜M4 手動位置切替ボタン (FR/FL/RL/RR)
Slider   masterSlider;
float[]  manualBase   = {0, 0, 0, 0}; // M1〜M4 のマニュアル基準値
int      draggingSlider = -1; // 0..3: motor, 4: master, -1: none

Button btnStop;
Button btnDisarm, btnManual, btnAutoLevel;
Button btnZeroAll;
Button[] freqButtons  = new Button[FREQ_PRESETS.length];
Button   btnFreqDown, btnFreqUp;
Button[] limitButtons = new Button[LIMIT_PRESETS.length];
Button   btnDriveMa, btnSlewRate, btnPhaseShift;
Button btnCalStatic, btnCalMotor, btnAutoClimb;
Button btnLogToggle;
Button btnBattRstMin, btnBattDivDown, btnBattDivUp;
Button btnBattProtEn, btnBattCutLow, btnBattCutHigh;

// ============================================================================
// settings / setup / exit
// ============================================================================
void settings() {
  selectedPortName = selectSerialPort();
  if (selectedPortName == null) {
    println("シリアルポートが選択されなかったため終了します。");
    System.exit(0);
  }
  size(1280, 748, P3D);
  smooth();
}

void setup() {
  try {
    myPort = new Serial(this, selectedPortName, 115200);
  } catch (Exception e) {
    showErrorDialog("シリアルポートを開けませんでした:\n" + selectedPortName + "\n" + e.getMessage());
    exit();
    return;
  }
  surface.setTitle("RP2040 Drone Attitude & PWM Controller - " + selectedPortName);
  frameRate(50);
  myPort.bufferUntil('\n');

  // 保存済み設定ファイルがあれば起動時に読み込み (UI生成前に反映)
  settingsLoaded = loadUiSettings();

  // グラフ配置 (左〜中央上部: 3列 x 3行, コンパクト高さ)
  int gw = 200, gd = 80;
  gGx    = new GraphMonitor("gyro X (deg/s)", 58,  24, gw, gd, 0);
  gGy    = new GraphMonitor("gyro Y (deg/s)", 58, 132, gw, gd, 1);
  gGz    = new GraphMonitor("gyro Z (deg/s)", 58, 240, gw, gd, 2);

  gAx    = new GraphMonitor("accel X (g)",   338,  24, gw, gd, 0);
  gAy    = new GraphMonitor("accel Y (g)",   338, 132, gw, gd, 1);
  gAz    = new GraphMonitor("accel Z (g)",   338, 240, gw, gd, 2);

  gRoll  = new GraphMonitor("roll (deg)",    618,  24, gw, gd, 0);
  gPitch = new GraphMonitor("pitch (deg)",   618, 132, gw, gd, 1);
  gYaw   = new GraphMonitor("yaw (deg)",     618, 240, gw, gd, 2);

  // 下部左側: 姿勢ゲージ
  cRoll  = new CircleMonitor("ROLL",  130, 465, 132, 0);
  cPitch = new CircleMonitor("PITCH", 330, 465, 132, 1);

  // 右側コントロールパネル (x = 890..1260)
  int px = 895;
  int pw = 360;

  btnStop = new Button(px, 14, pw, 38, "EMERGENCY STOP  [SPACE]", color(195, 35, 35), color(245, 65, 65));

  int mw = (pw - 16) / 3;
  btnDisarm    = new Button(px,              58, mw, 28, "DISARM",     color(70, 75, 85),  color(110, 115, 130), 12);
  btnManual    = new Button(px + mw + 8,     58, mw, 28, "MANUAL",     color(45, 115, 175), color(75, 150, 220), 12);
  btnAutoLevel = new Button(px + (mw + 8)*2, 58, mw, 28, "AUTO LEVEL", color(45, 145, 90),  color(65, 190, 120), 12);

  // マニュアル PWM スライダー (M1〜M4 + 手動配置切替ボタン + ALL/THR)
  String[] mLabels = {"M1 (A1/GP28)", "M2 (A2/GP27)", "M3 (A3/GP26)", "M4 (SCK/GP6)"};
  int sliderW = pw - 72;
  for (int i = 0; i < 4; i++) {
    int sy = 120 + i * 42;
    motorSliders[i] = new Slider(px, sy, sliderW, 20, mLabels[i], 0, pwmSafeMax);
    posButtons[i]   = new Button(px + sliderW + 8, sy, 64, 20, POS_NAMES[motorPosCode[i]], color(65, 85, 115), color(185, 115, 40), 11);
  }
  masterSlider = new Slider(px, 290, pw, 20, "ALL / BASE THROTTLE", 0, pwmSafeMax);
  btnZeroAll   = new Button(px, 316, pw, 24, "ZERO ALL PWM (0)", color(75, 80, 92), color(110, 118, 135), 11);

  // PWM パワーチューニング (周波数 / 安全上限 / GPIO ドライブ・スルー・位相)
  int fw = 42;
  int fg = 3;
  for (int i = 0; i < FREQ_PRESETS.length; i++) {
    freqButtons[i] = new Button(px + i * (fw + fg), 378, fw, 22, FREQ_LABELS[i], color(58, 70, 92), color(55, 145, 210), 11);
  }
  int stepX = px + FREQ_PRESETS.length * (fw + fg);
  btnFreqDown = new Button(stepX,           378, 42, 22, "-", color(70, 75, 88), color(110, 120, 140), 13);
  btnFreqUp   = new Button(stepX + 42 + fg, 378, 45, 22, "+", color(70, 75, 88), color(110, 120, 140), 13);

  int lw = 68;
  int lg = 5;
  for (int i = 0; i < LIMIT_PRESETS.length; i++) {
    limitButtons[i] = new Button(px + i * (lw + lg), 419, lw, 22, LIMIT_LABELS[i], color(68, 65, 88), color(195, 120, 45), 11);
  }

  btnDriveMa    = new Button(px,            460, 116, 22, "DRV: 4mA",    color(58, 78, 86), color(55, 155, 130), 11);
  btnSlewRate   = new Button(px + 116 + 5,  460, 116, 22, "SLEW: SLOW",  color(58, 78, 86), color(55, 155, 130), 11);
  btnPhaseShift = new Button(px + 232 + 10, 460, 118, 22, "PHASE: SYNC", color(58, 78, 86), color(55, 155, 130), 11);

  // 3段階 自動キャリブレーション & 自動上昇
  btnCalStatic = new Button(px, 508, pw, 28, "1. STATIC CAL (Gyro & Level Offset)", color(60, 100, 150), color(85, 135, 200), 12);
  btnCalMotor  = new Button(px, 541, pw, 28, "2. MOTOR ID (M1-M4 Auto Position)",   color(150, 105, 45), color(200, 145, 65), 12);
  btnAutoClimb = new Button(px, 574, pw, 28, "3. AUTO CLIMB (Keep Level & Lift)",   color(50, 135, 125), color(70, 180, 165), 12);

  // ML 用 CSV ロガー
  btnLogToggle = new Button(px, 609, pw, 30, "ML CSV LOG : START", color(95, 70, 155), color(135, 100, 210), 12);

  // バッテリーモニター操作ボタン (下部ステータスバー右枠内)
  btnBattRstMin  = new Button(748, 673, 36, 19, "RST",      color(65, 78, 100), color(105, 130, 165), 10);
  btnBattDivDown = new Button(787, 673, 26, 19, "-",        color(65, 72, 86),  color(105, 115, 135), 11);
  btnBattDivUp   = new Button(816, 673, 28, 19, "+",        color(65, 72, 86),  color(105, 115, 135), 11);
  btnBattProtEn  = new Button(646, 697, 64, 23, "PROT:ON",  color(70, 74, 84),  color(45, 145, 110),  10);
  btnBattCutLow  = new Button(714, 697, 63, 23, "L:3.2V",   color(72, 62, 74),  color(185, 75, 75),   10);
  btnBattCutHigh = new Button(781, 697, 63, 23, "H:5.75V",  color(72, 62, 74),  color(185, 75, 145),  10);

  // 初期パラメータ同期 (設定ファイルがある場合は RP2040 へ自動反映)
  if (settingsLoaded) {
    pendingApplySettings = true;
    applySettingsAtMs    = millis() + 350;
    ignoreSyncUntilMs    = millis() + 1000;
  } else {
    sendCommand("GET_PARAMS");
  }
}

void exit() {
  stopCsvLogging();
  if (myPort != null) {
    try {
      myPort.write("STOP\n");
      delay(30);
      myPort.stop();
    } catch (Exception e) {
      // ignore
    }
  }
  super.exit();
}

// ============================================================================
// draw ループ
// ============================================================================
void draw() {
  if (myPort == null) return;

  // 保存済み設定ファイルの RP2040 への遅延自動適用 (起動・再起動時)
  if (pendingApplySettings && millis() >= applySettingsAtMs) {
    applySavedSettingsToRP2040();
    pendingApplySettings = false;
    ignoreSyncUntilMs    = millis() + 250;
  }

  // ウォッチドッグ維持用ハートビート (300 ms 毎)
  if (millis() - lastPingMs >= 300) {
    sendCommand("PING");
    lastPingMs = millis();
  }

  // スライダー上限を最新の安全上限に同期
  int mCap = getManualCap();
  for (int i = 0; i < 4; i++) {
    motorSliders[i].maxVal = mCap;
    if (motorSliders[i].value > mCap) motorSliders[i].value = mCap;
    if (manualBase[i] > mCap) manualBase[i] = mCap;
  }
  masterSlider.maxVal = (currentMode == MODE_AUTO_LEVEL) ? pwmSafeMax : mCap;
  if (masterSlider.value > masterSlider.maxVal) masterSlider.value = masterSlider.maxVal;

  background(22, 24, 30);

  // --- 2D グラフ & ゲージ ---
  hint(DISABLE_DEPTH_TEST);
  noLights();

  gGx.draw(gx);       gGy.draw(gy);       gGz.draw(gz);
  gAx.draw(ax);       gAy.draw(ay);       gAz.draw(az);
  gRoll.draw(roll);   gPitch.draw(pitch); gYaw.draw(yaw);

  cRoll.draw(roll);
  cPitch.draw(pitch);
  drawYawGauge(520, 465, 132, yaw);

  // 下部ステータスバー (左: モード・モーター状態 / 右: バッテリー電圧モニター)
  if (millis() - lastBattHistMs >= 40) {
    for (int i = 0; i < battHist.length - 1; i++) battHist[i] = battHist[i + 1];
    battHist[battHist.length - 1] = battVolt;
    lastBattHistMs = millis();
  }
  drawStatusPanel(20, 592, 840, 144);

  // 右側操作パネル背景
  fill(32, 35, 44);
  stroke(75, 82, 98);
  strokeWeight(1);
  rect(880, 8, 390, 732, 8);

  // ボタン描画
  btnStop.draw(false);
  btnDisarm.draw(currentMode == MODE_DISARM);
  btnManual.draw(currentMode == MODE_MANUAL);
  btnAutoLevel.draw(currentMode == MODE_AUTO_LEVEL);

  fill(170, 210, 230);
  textAlign(LEFT, BOTTOM);
  textSize(13);
  text("MANUAL MOTOR PWM (0 - " + mCap + " / " + round(mCap * 100.0 / PWM_ABS_MAX) + "%)", 895, 104);
  textSize(11);
  fill(hasDuplicateMotorPos() ? color(250, 150, 70) : color(160, 195, 210));
  textAlign(RIGHT, BOTTOM);
  text(hasDuplicateMotorPos() ? "POS [DUP!]" : "POS (Click)", 895 + 360, 104);

  for (int i = 0; i < 4; i++) {
    int pCode = constrain(motorPosCode[i], 0, 4);
    String posTag = POS_NAMES[pCode];
    motorSliders[i].draw(actualPwm[i], "[" + posTag + "]");
    posButtons[i].label = posTag;
    posButtons[i].draw(isPosDuplicated(i));
  }
  if (currentMode == MODE_AUTO_LEVEL) {
    masterSlider.label = "BASE THROTTLE (AUTO)";
    masterSlider.draw((int)baseThrottle, isClimbing ? "[CLIMB]" : "");
  } else {
    int maxOff = getMaxAllOffset();
    String capTag = isAnyMotorAtCap() ? ("[LIMIT " + getManualCap() + "]") : ("(up to +" + maxOff + ")");
    masterSlider.label = "ALL OFFSET (+M1..M4)";
    masterSlider.drawOffset(maxOff, capTag);
  }
  btnZeroAll.draw(false);

  // PWM パワーチューニングパネル
  fill(170, 210, 230);
  textAlign(LEFT, BOTTOM);
  textSize(13);
  text("PWM POWER TUNING (RP2040)", 895, 358);

  fill(26, 30, 39);
  stroke(68, 76, 94);
  strokeWeight(1);
  rect(888, 361, 374, 126, 6);

  fill(195, 215, 230);
  textSize(11);
  textAlign(LEFT, BOTTOM);
  text("PWM FREQ: " + pwmFreqHz + " Hz (" + nf(pwmFreqHz / 1000.0, 0, 1) + " kHz)", 895, 376);
  textAlign(RIGHT, BOTTOM);
  fill(145, 165, 185);
  text("500 - 50k Hz", 895 + 360, 376);
  for (int i = 0; i < FREQ_PRESETS.length; i++) {
    freqButtons[i].draw(pwmFreqHz == FREQ_PRESETS[i]);
  }
  btnFreqDown.draw(false);
  btnFreqUp.draw(false);

  fill(195, 215, 230);
  textSize(11);
  textAlign(LEFT, BOTTOM);
  text("PWM SAFE LIMIT: " + pwmSafeMax + " / " + PWM_ABS_MAX + " (" + round(pwmSafeMax * 100.0 / PWM_ABS_MAX) + "%)", 895, 417);
  for (int i = 0; i < LIMIT_PRESETS.length; i++) {
    limitButtons[i].draw(pwmSafeMax == LIMIT_PRESETS[i]);
  }

  fill(195, 215, 230);
  textSize(11);
  textAlign(LEFT, BOTTOM);
  text("MOSFET DRIVE / SLEW / PWM PHASE", 895, 458);
  btnDriveMa.label    = "DRV: " + pwmDriveMa + "mA";
  btnSlewRate.label   = "SLEW: " + (pwmFastSlew ? "FAST" : "SLOW");
  btnPhaseShift.label = "PHASE: " + (pwmPhaseShift ? "STAGGER" : "SYNC");
  btnDriveMa.draw(pwmDriveMa >= 12);
  btnSlewRate.draw(pwmFastSlew);
  btnPhaseShift.draw(pwmPhaseShift);

  fill(170, 210, 230);
  textAlign(LEFT, BOTTOM);
  textSize(13);
  text("AUTO CALIBRATION & LEVEL CLIMB", 895, 504);

  btnCalStatic.draw(currentMode == MODE_CAL_STATIC);
  btnCalMotor.draw(currentMode == MODE_CAL_MOTOR_ID);
  btnAutoClimb.draw(isClimbing);

  btnLogToggle.label = logging ? ("ML CSV LOG : STOP (" + logSamples + " rows)") : "ML CSV LOG : START";
  btnLogToggle.draw(logging);

  // 右下クイック操作ガイド
  fill(180);
  textSize(11);
  textAlign(LEFT, TOP);
  text("Shortcuts: [SPACE] Emergency STOP | [0] Zero PWM", 895, 647);
  text("Safety: Auto-DISARM on 1.5s link loss or >" + nf(maxTiltDeg, 0, 0) + " deg tilt", 895, 662);
  fill(140, 205, 235);
  text("PWM: " + pwmFreqHz + "Hz | Lim " + pwmSafeMax + " | " + pwmDriveMa + "mA | " +
       (pwmFastSlew ? "FAST" : "SLOW") + " | " + (pwmPhaseShift ? "STAGGER" : "SYNC"), 895, 677);
  fill(180);
  text("Log dir: ml/data/flight_log_*.csv", 895, 692);
  if (logging) {
    fill(130, 240, 170);
    text("Recording: " + new File(logFilePath).getName(), 895, 707);
  }

  // --- 3D クアッドドローン姿勢ビュー ---
  hint(ENABLE_DEPTH_TEST);
  drawDrone3D(725, 460, roll, pitch, yaw);
  noLights();
}

// ============================================================================
// ステータス・3D 描画
// ============================================================================
void drawStatusPanel(float x, float y, float w, float h) {
  fill(30, 33, 42);
  stroke(75, 82, 98);
  strokeWeight(1);
  rect(x, y, w, h, 6);

  String modeStr = (currentMode >= 0 && currentMode < MODE_NAMES.length) ? MODE_NAMES[currentMode] : "UNKNOWN";
  textAlign(LEFT, TOP);
  textSize(15);
  fill(isArmed ? color(255, 110, 90) : color(110, 220, 150));
  text("MODE: " + modeStr + (isArmed ? " [ARMED]" : " [SAFE]"), x + 14, y + 12);

  textSize(12);
  fill(calStaticOk ? color(110, 230, 150) : color(200, 170, 90));
  text("Step1 Cal: " + (calStaticOk ? "DONE" : "PENDING"), x + 295, y + 14);
  fill(calMotorOk ? color(110, 230, 150) : color(200, 170, 90));
  text("Step2 ID: " + (calMotorOk ? "DONE" : "PENDING"), x + 460, y + 14);

  // モーター実出力 & ミキシング表示 (左側 615px エリアに 4 列配置)
  for (int i = 0; i < 4; i++) {
    String posTag = POS_NAMES[constrain(motorPosCode[i], 0, 4)];
    float mxPos = x + 14 + i * 150;
    fill(225);
    textSize(12);
    text("M" + (i + 1) + "(" + posTag + "): " + actualPwm[i], mxPos, y + 44);
    fill(165);
    textSize(11);
    text("R:" + nf(mixR[i], 1, 2) + " P:" + nf(mixP[i], 1, 2), mxPos, y + 63);
    text("A:" + nf(trimA[i], 1, 1) + " B:" + nf(trimB[i], 1, 3), mxPos, y + 79);
  }

  String ev = lastEventMsg;
  if (ev.length() > 74) ev = ev.substring(0, 71) + "...";
  fill(140, 210, 240);
  textSize(12);
  text("Event: " + ev, x + 14, y + 114);

  // 右側エリア: バッテリー電圧モニター (A0 / GPIO29)
  drawBatteryPanel(640, 600, 212, 129);
}

void drawBatteryPanel(float bx, float by, float bw, float bh) {
  boolean connected  = battReceived && (battVolt >= 0.5);
  boolean isHigh     = connected && (battVolt >= battCutHighVolt);
  boolean isLow      = connected && (battVolt <= battCutLowVolt);
  boolean isHighCaut = connected && !isHigh && (battVolt >= battHighWarnVolt);
  boolean isLowCaut  = connected && !isHigh && !isLow && !isHighCaut && (battVolt <= battWarnVolt);
  boolean isAlert    = isHigh || isLow;

  int vColor = color(150, 160, 175);
  String badge = "N/C";
  if (connected) {
    if (isHigh) {
      vColor = ((millis() / 300) % 2 == 0) ? color(255, 75, 175) : color(255, 165, 220);
      badge  = "HIGH!";
    } else if (isLow) {
      vColor = ((millis() / 300) % 2 == 0) ? color(255, 75, 75) : color(255, 165, 110);
      badge  = "LOW!";
    } else if (isHighCaut) {
      vColor = color(255, 185, 55);
      badge  = "CAUTION";
    } else if (isLowCaut) {
      vColor = color(245, 200, 70);
      badge  = "WARN";
    } else {
      vColor = color(105, 235, 145);
      badge  = "OK";
    }
  }

  fill(24, 27, 35);
  stroke(isHigh ? color(245, 75, 175) : (isLow ? color(235, 70, 70) : (isHighCaut ? color(250, 175, 50) : color(72, 82, 102))));
  strokeWeight((isAlert || isHighCaut) ? 2 : 1);
  rect(bx, by, bw, bh, 6);

  // ヘッダ
  textSize(10);
  textAlign(LEFT, TOP);
  fill(170, 210, 230);
  text("BATT (A0/GP29)", bx + 7, by + 4);
  textAlign(RIGHT, TOP);
  fill(vColor);
  text("[" + badge + "]", bx + bw - 7, by + 4);

  // 現在電圧数値
  textAlign(LEFT, TOP);
  textSize(18);
  fill(vColor);
  text(connected ? (nf(battVolt, 0, 2) + " V") : "--.-- V", bx + 7, by + 18);

  // 残量バー (1S・5V評価 / 2S 自動判別)
  float gx = bx + 106;
  float gy = by + 21;
  float gw = 99;
  float gh = 15;
  boolean is2sRange = (battVolt >= 6.2) || (battCutLowVolt >= 5.0);
  float vEmpty = is2sRange ? 6.60 : 3.30;
  float vFull  = is2sRange ? 8.40 : 4.20;
  float pct    = connected ? constrain((battVolt - vEmpty) / (vFull - vEmpty), 0.0, 1.0) : 0.0;

  fill(42, 47, 58);
  stroke(95);
  strokeWeight(1);
  rect(gx, gy, gw, gh, 3);
  if (pct > 0.0) {
    noStroke();
    fill(vColor);
    rect(gx + 1, gy + 1, max(2, (gw - 2) * pct), gh - 2, 2);
  }
  fill(245);
  textSize(10);
  textAlign(CENTER, CENTER);
  text(connected ? (round(pct * 100) + "%") : "N/C", gx + gw / 2.0, gy + gh / 2.0);

  // リアルタイム電圧波形スパークライン (低電圧カット・高電圧コーション・高電圧カット線付き)
  float sx = bx + 7;
  float sy = by + 41;
  float sw = bw - 14;
  float sh = 28;
  float yMin = is2sRange ? 5.8 : 2.8;
  float yMax = is2sRange ? 9.0 : max(6.0, battCutHighVolt + 0.25);

  fill(18, 21, 28);
  stroke(65);
  strokeWeight(1);
  rect(sx, sy, sw, sh, 3);

  // 低電圧カットオフ線 (赤) / 高電圧コーション線 (オレンジ) / 高電圧カットオフ線 (マゼンタ)
  if (battCutLowVolt >= yMin && battCutLowVolt <= yMax) {
    float ly = map(battCutLowVolt, yMin, yMax, sy + sh - 2, sy + 2);
    stroke(battProtEnabled ? color(235, 75, 75, 175) : color(150, 90, 90, 80));
    line(sx + 1, ly, sx + sw - 1, ly);
  }
  if (battHighWarnVolt >= yMin && battHighWarnVolt <= yMax) {
    float hwy = map(battHighWarnVolt, yMin, yMax, sy + sh - 2, sy + 2);
    stroke(color(250, 180, 55, 165));
    line(sx + 1, hwy, sx + sw - 1, hwy);
  }
  if (battCutHighVolt >= yMin && battCutHighVolt <= yMax) {
    float hy = map(battCutHighVolt, yMin, yMax, sy + sh - 2, sy + 2);
    stroke(battProtEnabled ? color(235, 85, 185, 185) : color(150, 90, 130, 80));
    line(sx + 1, hy, sx + sw - 1, hy);
  }

  // 波形描画
  stroke(connected ? vColor : color(110));
  strokeWeight(1.5);
  for (int i = 0; i < battHist.length - 1; i++) {
    float v0 = constrain(battHist[i],     yMin, yMax);
    float v1 = constrain(battHist[i + 1], yMin, yMax);
    float px0 = sx + map(i,     0, battHist.length - 1, 1, sw - 1);
    float px1 = sx + map(i + 1, 0, battHist.length - 1, 1, sw - 1);
    float py0 = map(v0, yMin, yMax, sy + sh - 2, sy + 2);
    float py1 = map(v1, yMin, yMax, sy + sh - 2, sy + 2);
    line(px0, py0, px1, py1);
  }

  // 中段: Min 電圧 / 分圧比 & RST / Div調整ボタン
  textAlign(LEFT, TOP);
  textSize(10);
  fill(215);
  text("Min:" + (connected && battMinVolt >= 0.5 ? (nf(battMinVolt, 0, 2) + "V") : "--"), bx + 7, by + 72);
  fill(165);
  text("Div:" + nf(battDivRatio, 0, 2) + "x", bx + 7, by + 83);

  btnBattRstMin.draw(false);
  btnBattDivDown.draw(false);
  btnBattDivUp.draw(false);

  // 下段: 低電圧・高電圧自動停止保護コントロール
  btnBattProtEn.label  = battProtEnabled ? "PROT:ON" : "PROT:OFF";
  btnBattCutLow.label  = "L:" + nf(battCutLowVolt, 0, 1) + "V";
  btnBattCutHigh.label = "H:" + nf(battCutHighVolt, 0, 2) + "V";
  btnBattProtEn.draw(battProtEnabled);
  btnBattCutLow.draw(battProtEnabled && isLow);
  btnBattCutHigh.draw(battProtEnabled && (isHigh || isHighCaut));
}

void drawDrone3D(float cx, float cy, float r, float p, float y) {
  pushMatrix();
  translate(cx, cy, 0);

  ambientLight(150, 150, 150);
  directionalLight(220, 220, 220, -0.4, 0.7, -0.8);

  // 見やすい俯瞰角 + 姿勢回転
  rotateX(radians(-22));
  rotateY(radians(y * 0.25));
  rotateZ(radians(r));
  rotateX(radians(p));

  // 中央フレーム
  fill(70, 175, 225);
  stroke(210, 245, 255);
  strokeWeight(1);
  box(52, 16, 68);

  // 機首 (FRONT = -Z) インジケータ (赤色三角)
  fill(235, 70, 70);
  noStroke();
  beginShape(TRIANGLES);
  vertex(0, -9, -48);
  vertex(-12, -9, -30);
  vertex(12, -9, -30);
  endShape();

  // 4本のアームとモーター推力バー (motorPosCode に応じた位置に描画)
  float armLen = 68;
  float[][] armDirs = {
    { 1, -1}, // 1: FR (右前)
    {-1, -1}, // 2: FL (左前)
    {-1,  1}, // 3: RL (左後)
    { 1,  1}  // 4: RR (右後)
  };
  int[] mColors = {
    color(240, 100, 100), // M1
    color(100, 190, 255), // M2
    color(240, 215, 90),  // M3
    color(120, 235, 150)  // M4
  };
  int[] usedCount = {0, 0, 0, 0};
  for (int i = 0; i < 4; i++) {
    int pCode = constrain(motorPosCode[i], 0, 4);
    int dirIdx = (pCode >= 1 && pCode <= 4) ? (pCode - 1) : i;
    int dupStack = usedCount[dirIdx]++;
    float axPos = armDirs[dirIdx][0] * armLen;
    float azPos = armDirs[dirIdx][1] * armLen;

    stroke(200);
    strokeWeight(4);
    line(0, 0, 0, axPos, 0, azPos);

    // モーターハブ
    pushMatrix();
    translate(axPos, -dupStack * 14, azPos);
    fill(mColors[i]);
    stroke(255);
    strokeWeight(1);
    box(18, 10, 18);
    popMatrix();

    // モーター推力に応じたバー
    float barH = map(actualPwm[i], 0, max(1, pwmSafeMax), 4, 70);
    pushMatrix();
    translate(axPos, -barH / 2.0 - 6 - dupStack * 14, azPos);
    noStroke();
    fill(mColors[i], 210);
    box(12, barH, 12);
    popMatrix();

    // 3D 空間上に M1〜M4 と配置ラベルを表示
    pushMatrix();
    translate(axPos, -barH - 16 - dupStack * 16, azPos);
    fill(255);
    textAlign(CENTER, CENTER);
    textSize(12);
    text("M" + (i + 1) + "(" + POS_NAMES[pCode] + ")", 0, 0);
    popMatrix();
  }

  // 座標軸
  strokeWeight(2);
  stroke(220, 70, 70);  line(0, 0, 0, 0, 0, -95);   // Front (Roll axis)
  stroke(70, 150, 230); line(0, 0, 0, 95, 0, 0);    // Right (Pitch axis)
  stroke(220, 210, 80); line(0, 0, 0, 0, -85, 0);   // Up (Yaw axis)
  popMatrix();
}

void drawYawGauge(float cx, float cy, float diam, float ang) {
  pushMatrix();
  translate(cx, cy);
  textSize(14);
  fill(120, 210, 220);
  textAlign(CENTER, BOTTOM);
  text("YAW  " + nf(ang, 0, 1) + " deg", 0, -diam / 2 - 8);

  strokeWeight(1);
  stroke(220);
  fill(28, 31, 38);
  ellipse(0, 0, diam, diam);
  line(-diam / 2, 0, diam / 2, 0);
  line(0, -diam / 2, 0, diam / 2);

  rotate(radians(-ang));
  fill(220, 210, 80);
  noStroke();
  beginShape();
  vertex(0, -diam * 0.38);
  vertex(diam * 0.12, 0);
  vertex(0, diam * 0.25);
  vertex(-diam * 0.12, 0);
  endShape(CLOSE);
  popMatrix();
}

// ============================================================================
// マウス & キーボード操作
// ============================================================================
void keyPressed() {
  if (key == ' ') {
    triggerEmergencyStop();
  } else if (key == '0') {
    zeroAllSlidersAndSend();
  }
}

void mousePressed() {
  if (btnStop.hit(mouseX, mouseY)) {
    triggerEmergencyStop();
    return;
  }
  if (btnDisarm.hit(mouseX, mouseY)) {
    sendCommand("MODE," + MODE_DISARM);
    return;
  }
  if (btnManual.hit(mouseX, mouseY)) {
    for (int i = 0; i < 4; i++) manualBase[i] = motorSliders[i].value;
    masterSlider.value = 0;
    sendCommand("MODE," + MODE_MANUAL);
    sendManualPwm();
    return;
  }
  if (btnAutoLevel.hit(mouseX, mouseY)) {
    masterSlider.value = constrain(baseThrottle, 0, pwmSafeMax);
    sendCommand("MODE," + MODE_AUTO_LEVEL);
    sendCommand("THR," + (int)masterSlider.value);
    return;
  }
  if (btnZeroAll.hit(mouseX, mouseY)) {
    zeroAllSlidersAndSend();
    return;
  }
  if (btnCalStatic.hit(mouseX, mouseY)) {
    sendCommand("CAL_STATIC");
    return;
  }
  if (btnCalMotor.hit(mouseX, mouseY)) {
    int testPwm = min(pwmSafeMax, 350);
    sendCommand("CAL_MOTOR," + testPwm);
    return;
  }
  if (btnAutoClimb.hit(mouseX, mouseY)) {
    int targetThr = constrain(round(pwmSafeMax * 0.75), 200, pwmSafeMax);
    sendCommand("CLIMB," + targetThr + ",40");
    return;
  }
  if (btnLogToggle.hit(mouseX, mouseY)) {
    if (logging) stopCsvLogging();
    else startCsvLogging();
    return;
  }

  // PWM パワーチューニングボタン操作
  for (int i = 0; i < FREQ_PRESETS.length; i++) {
    if (freqButtons[i].hit(mouseX, mouseY)) {
      pwmFreqHz = FREQ_PRESETS[i];
      sendPwmConfig();
      return;
    }
  }
  if (btnFreqDown.hit(mouseX, mouseY)) {
    int step = (pwmFreqHz > 2000) ? 1000 : 500;
    pwmFreqHz = constrain(pwmFreqHz - step, PWM_FREQ_MIN, PWM_FREQ_MAX);
    sendPwmConfig();
    return;
  }
  if (btnFreqUp.hit(mouseX, mouseY)) {
    int step = (pwmFreqHz < 2000) ? 500 : 1000;
    pwmFreqHz = constrain(pwmFreqHz + step, PWM_FREQ_MIN, PWM_FREQ_MAX);
    sendPwmConfig();
    return;
  }
  for (int i = 0; i < LIMIT_PRESETS.length; i++) {
    if (limitButtons[i].hit(mouseX, mouseY)) {
      applyPwmLimit(LIMIT_PRESETS[i]);
      return;
    }
  }
  if (btnDriveMa.hit(mouseX, mouseY)) {
    int nextIdx = 0;
    for (int i = 0; i < DRIVE_OPTIONS.length; i++) {
      if (DRIVE_OPTIONS[i] == pwmDriveMa) {
        nextIdx = (i + 1) % DRIVE_OPTIONS.length;
        break;
      }
    }
    pwmDriveMa = DRIVE_OPTIONS[nextIdx];
    sendPwmConfig();
    return;
  }
  if (btnSlewRate.hit(mouseX, mouseY)) {
    pwmFastSlew = !pwmFastSlew;
    sendPwmConfig();
    return;
  }
  if (btnPhaseShift.hit(mouseX, mouseY)) {
    pwmPhaseShift = !pwmPhaseShift;
    sendPwmConfig();
    return;
  }

  // バッテリーモニターボタン操作
  if (btnBattRstMin.hit(mouseX, mouseY)) {
    sendCommand("BATT_RESET_MIN");
    battMinVolt = battVolt;
    lastEventMsg = "Battery Min Voltage Reset";
    return;
  }
  if (btnBattDivDown.hit(mouseX, mouseY)) {
    battDivRatio = constrain(round((battDivRatio - 0.05) * 100.0) / 100.0, 1.0, 10.0);
    sendBattCal();
    return;
  }
  if (btnBattDivUp.hit(mouseX, mouseY)) {
    battDivRatio = constrain(round((battDivRatio + 0.05) * 100.0) / 100.0, 1.0, 10.0);
    sendBattCal();
    return;
  }
  if (btnBattProtEn.hit(mouseX, mouseY)) {
    battProtEnabled = !battProtEnabled;
    sendBattProt();
    return;
  }
  if (btnBattCutLow.hit(mouseX, mouseY)) {
    int nextIdx = 0;
    for (int i = 0; i < BATT_LOW_PRESETS.length; i++) {
      if (abs(BATT_LOW_PRESETS[i] - battCutLowVolt) < 0.05) {
        nextIdx = (i + 1) % BATT_LOW_PRESETS.length;
        break;
      }
    }
    battCutLowVolt = BATT_LOW_PRESETS[nextIdx];
    if (battCutHighVolt < battCutLowVolt + 0.30) {
      battCutHighVolt = (battCutLowVolt >= 5.0) ? 8.60 : 5.75;
    }
    battHighWarnVolt = max(battCutLowVolt + 0.20, battCutHighVolt - 0.25);
    sendBattProt();
    return;
  }
  if (btnBattCutHigh.hit(mouseX, mouseY)) {
    int nextIdx = 0;
    for (int i = 0; i < BATT_HIGH_PRESETS.length; i++) {
      if (abs(BATT_HIGH_PRESETS[i] - battCutHighVolt) < 0.03) {
        nextIdx = (i + 1) % BATT_HIGH_PRESETS.length;
        break;
      }
    }
    battCutHighVolt = BATT_HIGH_PRESETS[nextIdx];
    if (battCutHighVolt < battCutLowVolt + 0.30) {
      battCutLowVolt = 3.20;
    }
    battHighWarnVolt = max(battCutLowVolt + 0.20, battCutHighVolt - 0.25);
    sendBattProt();
    return;
  }

  for (int i = 0; i < 4; i++) {
    if (posButtons[i].hit(mouseX, mouseY)) {
      cycleMotorPosition(i);
      return;
    }
  }
  for (int i = 0; i < 4; i++) {
    if (motorSliders[i].hit(mouseX, mouseY)) {
      draggingSlider = i;
      motorSliders[i].updateFromMouse(mouseX);
      onMotorSliderChanged(i);
      return;
    }
  }
  if (masterSlider.hit(mouseX, mouseY)) {
    draggingSlider = 4;
    masterSlider.updateFromMouse(mouseX);
    applyMasterSlider();
  }
}

void mouseDragged() {
  if (draggingSlider >= 0 && draggingSlider < 4) {
    motorSliders[draggingSlider].updateFromMouse(mouseX);
    onMotorSliderChanged(draggingSlider);
  } else if (draggingSlider == 4) {
    masterSlider.updateFromMouse(mouseX);
    applyMasterSlider();
  }
}

void mouseReleased() {
  draggingSlider = -1;
}

boolean isPosDuplicated(int idx) {
  int p = motorPosCode[idx];
  if (p < 1 || p > 4) return false;
  for (int i = 0; i < 4; i++) {
    if (i != idx && motorPosCode[i] == p) return true;
  }
  return false;
}

boolean hasDuplicateMotorPos() {
  for (int i = 0; i < 4; i++) {
    if (isPosDuplicated(i)) return true;
  }
  return false;
}

void cycleMotorPosition(int idx) {
  int cur = motorPosCode[idx];
  int nextPos = (cur >= 1 && cur <= 4) ? ((cur % 4) + 1) : 1; // FR(1)->FL(2)->RL(3)->RR(4)->FR(1)
  motorPosCode[idx] = nextPos;
  // ローカル表示のミキシング値も即時反映 (RP2040 からの送り返しで確定)
  switch (nextPos) {
    case 1: mixR[idx] = -1; mixP[idx] =  1; mixY[idx] =  1; break; // FR
    case 2: mixR[idx] =  1; mixP[idx] =  1; mixY[idx] = -1; break; // FL
    case 3: mixR[idx] =  1; mixP[idx] = -1; mixY[idx] =  1; break; // RL
    case 4: mixR[idx] = -1; mixP[idx] = -1; mixY[idx] = -1; break; // RR
  }
  sendCommand("POS," + idx + "," + nextPos);
  saveUiSettings();
  lastEventMsg = "Set M" + (idx + 1) + " -> " + POS_NAMES[nextPos] + " (saved)";
}

int getManualCap() {
  return constrain(pwmSafeMax, 100, PWM_ABS_MAX);
}

void sendPwmConfig() {
  sendCommand(
    "PWMCFG," +
    pwmFreqHz + "," +
    pwmDriveMa + "," +
    (pwmFastSlew ? 1 : 0) + "," +
    (pwmPhaseShift ? 1 : 0)
  );
  saveUiSettings();
  lastEventMsg = "Set PWM: " + pwmFreqHz + "Hz, " + pwmDriveMa + "mA, " +
                 (pwmFastSlew ? "FAST" : "SLOW") + ", " +
                 (pwmPhaseShift ? "STAGGER" : "SYNC") + " (saved)";
}

void applyPwmLimit(int newMax) {
  int clamped = constrain(newMax, 100, PWM_ABS_MAX);
  pwmSafeMax = clamped;
  for (int i = 0; i < 4; i++) {
    if (motorSliders[i].value > clamped) motorSliders[i].value = clamped;
    if (manualBase[i] > clamped) manualBase[i] = clamped;
  }
  if (masterSlider.value > clamped) masterSlider.value = clamped;
  String tiltStr = String.format(java.util.Locale.US, "%.1f", maxTiltDeg);
  sendCommand("LIMIT," + clamped + "," + tiltStr);
  if (currentMode == MODE_MANUAL) {
    sendManualPwm();
  }
  saveUiSettings();
  lastEventMsg = "Set PWM LIMIT -> " + clamped + " (" + round(clamped * 100.0 / PWM_ABS_MAX) + "%) (saved)";
}

void sendBattCal() {
  String divStr  = String.format(java.util.Locale.US, "%.3f", battDivRatio);
  String warnStr = String.format(java.util.Locale.US, "%.2f", battWarnVolt);
  sendCommand("BATTCAL," + divStr + "," + warnStr);
  saveUiSettings();
  lastEventMsg = "Set BATT Div -> " + nf(battDivRatio, 0, 2) + "x (warn " + nf(battWarnVolt, 0, 2) + "V) (saved)";
}

void sendBattProt() {
  String lowStr    = String.format(java.util.Locale.US, "%.2f", battCutLowVolt);
  String highStr   = String.format(java.util.Locale.US, "%.2f", battCutHighVolt);
  String hiWarnStr = String.format(java.util.Locale.US, "%.2f", battHighWarnVolt);
  sendCommand("BATTPROT," + (battProtEnabled ? 1 : 0) + "," + lowStr + "," + highStr + "," + hiWarnStr);
  saveUiSettings();
  lastEventMsg = "Set BATT PROT: " + (battProtEnabled ? "ON" : "OFF") +
                 " (L:" + nf(battCutLowVolt, 0, 2) + "V / Caut:" + nf(battHighWarnVolt, 0, 2) +
                 "V / H:" + nf(battCutHighVolt, 0, 2) + "V) (saved)";
}

// ============================================================================
// UI 設定ファイル保存・読み込み (ui_settings.json)
// ============================================================================
void applyLocalMotorPosMix(int idx, int pos) {
  if (idx < 0 || idx >= 4) return;
  motorPosCode[idx] = constrain(pos, 1, 4);
  switch (motorPosCode[idx]) {
    case 1: mixR[idx] = -1; mixP[idx] =  1; mixY[idx] =  1; break; // FR
    case 2: mixR[idx] =  1; mixP[idx] =  1; mixY[idx] = -1; break; // FL
    case 3: mixR[idx] =  1; mixP[idx] = -1; mixY[idx] =  1; break; // RL
    case 4: mixR[idx] = -1; mixP[idx] = -1; mixY[idx] = -1; break; // RR
  }
}

boolean loadUiSettings() {
  File f = new File(sketchPath(SETTINGS_FILENAME));
  if (!f.exists()) return false;
  try {
    JSONObject root = loadJSONObject(f.getAbsolutePath());
    if (root == null) return false;

    if (root.hasKey("motorPos")) {
      JSONArray posArr = root.getJSONArray("motorPos");
      if (posArr != null && posArr.size() >= 4) {
        for (int i = 0; i < 4; i++) {
          int p = posArr.getInt(i, i + 1);
          if (p >= 1 && p <= 4) applyLocalMotorPosMix(i, p);
        }
      }
    }
    if (root.hasKey("pwmSafeMax"))       pwmSafeMax       = constrain(root.getInt("pwmSafeMax", pwmSafeMax), 100, PWM_ABS_MAX);
    if (root.hasKey("pwmFreqHz"))        pwmFreqHz        = constrain(root.getInt("pwmFreqHz", pwmFreqHz), PWM_FREQ_MIN, PWM_FREQ_MAX);
    if (root.hasKey("pwmDriveMa"))       pwmDriveMa       = root.getInt("pwmDriveMa", pwmDriveMa);
    if (root.hasKey("pwmFastSlew"))      pwmFastSlew      = root.getBoolean("pwmFastSlew", pwmFastSlew);
    if (root.hasKey("pwmPhaseShift"))    pwmPhaseShift    = root.getBoolean("pwmPhaseShift", pwmPhaseShift);
    if (root.hasKey("maxTiltDeg"))       maxTiltDeg       = constrain(root.getFloat("maxTiltDeg", maxTiltDeg), 10.0, 80.0);
    if (root.hasKey("battDivRatio"))     battDivRatio     = constrain(root.getFloat("battDivRatio", battDivRatio), 1.0, 10.0);
    if (root.hasKey("battProtEnabled"))  battProtEnabled  = root.getBoolean("battProtEnabled", battProtEnabled);
    if (root.hasKey("battCutLowVolt"))   battCutLowVolt   = constrain(root.getFloat("battCutLowVolt", battCutLowVolt), 2.5, 10.0);
    if (root.hasKey("battCutHighVolt"))  battCutHighVolt  = constrain(root.getFloat("battCutHighVolt", battCutHighVolt), 3.5, 12.0);
    if (battCutHighVolt < battCutLowVolt + 0.30) battCutHighVolt = battCutLowVolt + 0.30;
    if (root.hasKey("battHighWarnVolt")) {
      battHighWarnVolt = constrain(root.getFloat("battHighWarnVolt", battHighWarnVolt), battCutLowVolt + 0.20, battCutHighVolt);
    } else {
      battHighWarnVolt = max(battCutLowVolt + 0.20, battCutHighVolt - 0.25);
    }
    battWarnVolt = battCutLowVolt + 0.20;

    lastEventMsg = "Loaded settings: " + SETTINGS_FILENAME;
    println("#UI: Loaded " + f.getAbsolutePath());
    return true;
  } catch (Exception e) {
    println("#UI: Failed to load " + SETTINGS_FILENAME + ": " + e.getMessage());
    return false;
  }
}

void saveUiSettings() {
  try {
    JSONObject root = new JSONObject();
    JSONArray posArr = new JSONArray();
    for (int i = 0; i < 4; i++) {
      posArr.setInt(i, constrain(motorPosCode[i], 1, 4));
    }
    root.setJSONArray("motorPos", posArr);
    root.setInt("pwmSafeMax", pwmSafeMax);
    root.setInt("pwmFreqHz", pwmFreqHz);
    root.setInt("pwmDriveMa", pwmDriveMa);
    root.setBoolean("pwmFastSlew", pwmFastSlew);
    root.setBoolean("pwmPhaseShift", pwmPhaseShift);
    root.setFloat("maxTiltDeg", maxTiltDeg);
    root.setFloat("battDivRatio", battDivRatio);
    root.setBoolean("battProtEnabled", battProtEnabled);
    root.setFloat("battCutLowVolt", battCutLowVolt);
    root.setFloat("battCutHighVolt", battCutHighVolt);
    root.setFloat("battHighWarnVolt", battHighWarnVolt);

    saveJSONObject(root, sketchPath(SETTINGS_FILENAME));
    settingsLoaded = true;
  } catch (Exception e) {
    println("#UI: Failed to save " + SETTINGS_FILENAME + ": " + e.getMessage());
  }
}

void applySavedSettingsToRP2040() {
  if (myPort == null) return;
  for (int i = 0; i < 4; i++) {
    int p = constrain(motorPosCode[i], 1, 4);
    sendCommand("POS," + i + "," + p);
    delay(8);
  }
  sendCommand(
    "PWMCFG," +
    pwmFreqHz + "," +
    pwmDriveMa + "," +
    (pwmFastSlew ? 1 : 0) + "," +
    (pwmPhaseShift ? 1 : 0)
  );
  delay(8);
  String tiltStr = String.format(java.util.Locale.US, "%.1f", maxTiltDeg);
  sendCommand("LIMIT," + pwmSafeMax + "," + tiltStr);
  delay(8);
  String divStr  = String.format(java.util.Locale.US, "%.3f", battDivRatio);
  String warnStr = String.format(java.util.Locale.US, "%.2f", battWarnVolt);
  sendCommand("BATTCAL," + divStr + "," + warnStr);
  delay(8);
  String lowStr    = String.format(java.util.Locale.US, "%.2f", battCutLowVolt);
  String highStr   = String.format(java.util.Locale.US, "%.2f", battCutHighVolt);
  String hiWarnStr = String.format(java.util.Locale.US, "%.2f", battHighWarnVolt);
  sendCommand("BATTPROT," + (battProtEnabled ? 1 : 0) + "," + lowStr + "," + highStr + "," + hiWarnStr);
  delay(8);
  sendCommand("GET_PARAMS");
  lastEventMsg = "Applied saved settings (" + SETTINGS_FILENAME + ") -> RP2040";
}

int getMaxAllOffset() {
  int cap = getManualCap();
  float maxBase = 0;
  for (int i = 0; i < 4; i++) {
    if (manualBase[i] > maxBase) maxBase = manualBase[i];
  }
  return max(0, cap - round(maxBase));
}

boolean isAnyMotorAtCap() {
  int cap = getManualCap();
  for (int i = 0; i < 4; i++) {
    if (motorSliders[i].value >= cap) return true;
  }
  return false;
}

void onMotorSliderChanged(int idx) {
  int cap = getManualCap();
  motorSliders[idx].value = constrain(motorSliders[idx].value, 0, cap);

  if (currentMode != MODE_AUTO_LEVEL) {
    float curOff = masterSlider.value;
    if (motorSliders[idx].value >= curOff) {
      manualBase[idx] = motorSliders[idx].value - curOff;
    } else {
      // 現在の ALL オフセットより小さく設定された場合は現在値を新基準にスナップショット
      for (int i = 0; i < 4; i++) manualBase[i] = motorSliders[i].value;
      masterSlider.value = 0;
    }
  }
  sendManualPwm();
}

void triggerEmergencyStop() {
  for (int i = 0; i < 4; i++) {
    motorSliders[i].value = 0;
    manualBase[i] = 0;
  }
  masterSlider.value = 0;
  sendCommand("STOP");
  lastEventMsg = "EMERGENCY STOP SENT";
}

void zeroAllSlidersAndSend() {
  for (int i = 0; i < 4; i++) {
    motorSliders[i].value = 0;
    manualBase[i] = 0;
  }
  masterSlider.value = 0;
  if (currentMode == MODE_MANUAL) {
    sendManualPwm();
  } else if (currentMode == MODE_AUTO_LEVEL) {
    sendCommand("THR,0");
  }
}

void applyMasterSlider() {
  if (currentMode == MODE_AUTO_LEVEL) {
    sendCommand("THR," + (int)masterSlider.value);
  } else {
    // M1〜M4 のマニュアル基準値を保ったまま全チャンネルを一括アップ/ダウン
    // いずれか1つが上限(1000)に達したらそれ以上アップしない
    int cap = getManualCap();
    int maxOff = getMaxAllOffset();
    int offset = constrain((int)masterSlider.value, 0, maxOff);
    masterSlider.value = offset;
    for (int i = 0; i < 4; i++) {
      motorSliders[i].value = constrain(round(manualBase[i] + offset), 0, cap);
    }
    sendManualPwm();
  }
}

void sendManualPwm() {
  sendCommand(
    "PWM," +
    (int)motorSliders[0].value + "," +
    (int)motorSliders[1].value + "," +
    (int)motorSliders[2].value + "," +
    (int)motorSliders[3].value
  );
}

void sendCommand(String cmd) {
  if (myPort != null) {
    myPort.write(cmd + "\n");
  }
}

// ============================================================================
// シリアル受信 & CSV ログ記録
// ============================================================================
void serialEvent(Serial port) {
  String line = port.readStringUntil('\n');
  if (line == null) return;
  line = trim(line);
  if (line.length() == 0) return;

  if (line.startsWith("#")) {
    lastEventMsg = line;
    println(line);
    // RP2040 再起動時は保存済み設定を自動再適用
    if (line.startsWith("#INFO,BOOT_OK") && settingsLoaded) {
      pendingApplySettings = true;
      applySettingsAtMs    = millis() + 250;
      ignoreSyncUntilMs    = millis() + 850;
    } else if (line.startsWith("#INFO,CAL_MOTOR_DONE")) {
      saveAfterMotorId = true;
    }
    return;
  }

  String[] parts = split(line, ',');
  if (parts.length < 4) return;

  boolean ignoreCfgSync = pendingApplySettings || (millis() < ignoreSyncUntilMs);
  int pkt = int(parts[0]);
  switch (pkt) {
    case PKT_GYRO:
      gx = float(parts[1]);
      gy = float(parts[2]);
      gz = float(parts[3]);
      break;

    case PKT_ACCL:
      ax = float(parts[1]);
      ay = float(parts[2]);
      az = float(parts[3]);
      break;

    case PKT_MAG:
      mx = float(parts[1]);
      my = float(parts[2]);
      mz = float(parts[3]);
      break;

    case PKT_ROT:
      roll  = float(parts[1]);
      pitch = float(parts[2]);
      yaw   = float(parts[3]);
      break;

    case PKT_PWM:
      if (parts.length >= 6) {
        actualPwm[0] = int(parts[1]);
        actualPwm[1] = int(parts[2]);
        actualPwm[2] = int(parts[3]);
        actualPwm[3] = int(parts[4]);
        baseThrottle = float(parts[5]);
        writeCsvRow();
      }
      break;

    case PKT_STATUS:
      if (parts.length >= 7) {
        currentMode = int(parts[1]);
        isArmed     = int(parts[2]) != 0;
        calStaticOk = int(parts[3]) != 0;
        calMotorOk  = int(parts[4]) != 0;
        if (!ignoreCfgSync) {
          pwmSafeMax = int(parts[5]);
        }
        isClimbing  = int(parts[6]) != 0;
      }
      break;

    case PKT_MOTOR:
      if (parts.length >= 8) {
        int idx = int(parts[1]);
        if (idx >= 0 && idx < 4 && !ignoreCfgSync) {
          mixR[idx]         = float(parts[2]);
          mixP[idx]         = float(parts[3]);
          mixY[idx]         = float(parts[4]);
          trimA[idx]        = float(parts[5]);
          trimB[idx]        = float(parts[6]);
          motorPosCode[idx] = int(parts[7]);
          if (saveAfterMotorId && idx == 3) {
            saveAfterMotorId = false;
            saveUiSettings();
          }
        }
      }
      break;

    case PKT_PWM_CFG:
      if (parts.length >= 6 && !ignoreCfgSync) {
        pwmFreqHz     = constrain(int(parts[1]), PWM_FREQ_MIN, PWM_FREQ_MAX);
        pwmDriveMa    = int(parts[2]);
        pwmFastSlew   = int(parts[3]) != 0;
        pwmPhaseShift = int(parts[4]) != 0;
        maxTiltDeg    = constrain(float(parts[5]), 10.0, 80.0);
      }
      break;

    case PKT_BATT:
      if (parts.length >= 6) {
        battVolt     = float(parts[1]);
        battMinVolt  = float(parts[2]);
        battRawAdc   = int(parts[3]);
        if (!ignoreCfgSync) {
          battDivRatio = constrain(float(parts[4]), 1.0, 10.0);
          battWarnVolt = constrain(float(parts[5]), 2.5, 10.0);
          if (parts.length >= 9) {
            battProtEnabled = int(parts[6]) != 0;
            battCutLowVolt  = constrain(float(parts[7]), 2.5, 10.0);
            battCutHighVolt = constrain(float(parts[8]), 3.5, 12.0);
            if (parts.length >= 10) {
              battHighWarnVolt = constrain(float(parts[9]), 2.7, 12.0);
            } else {
              battHighWarnVolt = max(battCutLowVolt + 0.20, battCutHighVolt - 0.25);
            }
          }
        }
        battReceived = true;
      }
      break;
  }
}

void startCsvLogging() {
  String ts = new SimpleDateFormat("yyyyMMdd_HHmmss").format(new Date());
  File dataDir = new File(sketchPath("../../ml/data"));
  if (!dataDir.exists()) {
    dataDir.mkdirs();
  }
  File f = new File(dataDir, "flight_log_" + ts + ".csv");
  logFilePath = f.getAbsolutePath();
  logWriter   = createWriter(logFilePath);
  logWriter.println("t_ms,mode,gx,gy,gz,ax,ay,az,roll,pitch,yaw,m1,m2,m3,m4,throttle,vbat");
  logSamples  = 0;
  logStartMs  = millis();
  logging     = true;
  lastEventMsg = "CSV Logging started: " + f.getName();
}

void writeCsvRow() {
  if (!logging || logWriter == null) return;
  int t = millis() - logStartMs;
  logWriter.println(
    t + "," + currentMode + "," +
    nf(gx, 0, 3) + "," + nf(gy, 0, 3) + "," + nf(gz, 0, 3) + "," +
    nf(ax, 0, 4) + "," + nf(ay, 0, 4) + "," + nf(az, 0, 4) + "," +
    nf(roll, 0, 3) + "," + nf(pitch, 0, 3) + "," + nf(yaw, 0, 3) + "," +
    actualPwm[0] + "," + actualPwm[1] + "," + actualPwm[2] + "," + actualPwm[3] + "," +
    nf(baseThrottle, 0, 1) + "," +
    nf(battVolt, 0, 3)
  );
  logSamples++;
}

void stopCsvLogging() {
  if (!logging) return;
  logging = false;
  if (logWriter != null) {
    logWriter.flush();
    logWriter.close();
    logWriter = null;
  }
  lastEventMsg = "CSV Saved (" + logSamples + " rows)";
}

// ============================================================================
// UI クラス (GraphMonitor / CircleMonitor / Slider / Button)
// ============================================================================
class GraphMonitor {
  String title;
  int x, y, w, h, c;
  float[] buf;
  float maxRange = 1.0;

  GraphMonitor(String title, int x, int y, int w, int h, int c) {
    this.title = title;
    this.x = x; this.y = y; this.w = w; this.h = h; this.c = c;
    this.buf = new float[w];
  }

  void draw(float val) {
    for (int i = 0; i < w - 1; i++) buf[i] = buf[i + 1];
    buf[w - 1] = val;

    maxRange = 1.0;
    for (int i = 0; i < w; i++) {
      if (abs(buf[i]) > maxRange) maxRange = abs(buf[i]);
    }

    pushMatrix();
    translate(x, y);
    fill(26, 29, 36);
    stroke(100);
    strokeWeight(1);
    rect(0, 0, w, h);
    stroke(70);
    line(0, h / 2.0, w, h / 2.0);

    textSize(13);
    fill(120, 210, 220);
    textAlign(LEFT, BOTTOM);
    text(title, 4, -3);

    textSize(11);
    fill(200);
    textAlign(RIGHT, TOP);    text(nf(maxRange, 0, 1), -4, 0);
    textAlign(RIGHT, BOTTOM); text(nf(-maxRange, 0, 1), -4, h);
    textAlign(LEFT, CENTER);  text(nf(val, 0, 2), w + 5, h / 2.0);

    translate(0, h / 2.0);
    scale(1, -1);
    stroke(AXIS_COLOR[c][0], AXIS_COLOR[c][1], AXIS_COLOR[c][2]);
    for (int i = 0; i < w - 1; i++) {
      line(i, buf[i] * (h / 2.0) / maxRange, i + 1, buf[i + 1] * (h / 2.0) / maxRange);
    }
    popMatrix();
  }
}

class CircleMonitor {
  String title;
  float cx, cy, diam;
  int c;

  CircleMonitor(String title, float cx, float cy, float diam, int c) {
    this.title = title;
    this.cx = cx; this.cy = cy; this.diam = diam; this.c = c;
  }

  void draw(float ang) {
    pushMatrix();
    translate(cx, cy);
    textSize(14);
    fill(120, 210, 220);
    textAlign(CENTER, BOTTOM);
    text(title + "  " + nf(ang, 0, 1) + " deg", 0, -diam / 2 - 8);

    stroke(220);
    strokeWeight(1);
    fill(28, 31, 38);
    ellipse(0, 0, diam, diam);
    stroke(90);
    line(-diam / 2, 0, diam / 2, 0);
    line(0, -diam / 2, 0, diam / 2);

    rotate(radians(ang));
    fill(AXIS_COLOR[c][0], AXIS_COLOR[c][1], AXIS_COLOR[c][2]);
    stroke(230);
    rect(-diam * 0.34, -9, diam * 0.68, 18, 3);
    popMatrix();
  }
}

class Slider {
  float x, y, w, h;
  String label;
  float minVal, maxVal, value = 0;

  Slider(float x, float y, float w, float h, String label, float minVal, float maxVal) {
    this.x = x; this.y = y; this.w = w; this.h = h;
    this.label = label; this.minVal = minVal; this.maxVal = maxVal;
  }

  boolean hit(float mx, float my) {
    return mx >= x && mx <= x + w && my >= y && my <= y + h;
  }

  void updateFromMouse(float mx) {
    float t = constrain((mx - x) / w, 0.0, 1.0);
    value = round(lerp(minVal, maxVal, t));
  }

  void draw(int actualVal, String tag) {
    textSize(12);
    fill(215);
    textAlign(LEFT, BOTTOM);
    text(label + " " + tag, x, y - 3);
    textAlign(RIGHT, BOTTOM);
    text("Cmd: " + (int)value + "  Act: " + actualVal, x + w, y - 3);

    fill(45, 50, 62);
    stroke(110);
    strokeWeight(1);
    rect(x, y, w, h, 4);

    // 指令バー
    float cw = map(constrain(value, minVal, maxVal), minVal, maxVal, 0, w);
    noStroke();
    fill(70, 155, 225);
    rect(x + 1, y + 1, max(0, cw - 2), h - 2, 3);

    // 実出力マーカー
    float aw = map(constrain(actualVal, minVal, maxVal), minVal, maxVal, 0, w);
    stroke(120, 245, 160);
    strokeWeight(2);
    line(x + aw, y, x + aw, y + h);
  }

  void drawOffset(int maxAllowedOffset, String tag) {
    textSize(12);
    fill(215);
    textAlign(LEFT, BOTTOM);
    text(label + " " + tag, x, y - 3);
    textAlign(RIGHT, BOTTOM);
    text("+" + (int)value + " / +" + maxAllowedOffset, x + w, y - 3);

    fill(45, 50, 62);
    stroke(110);
    strokeWeight(1);
    rect(x, y, w, h, 4);

    // 上限超過不可ゾーンを薄い赤で表示
    float limitX = map(constrain(maxAllowedOffset, minVal, maxVal), minVal, maxVal, 0, w);
    if (limitX < w) {
      noStroke();
      fill(140, 45, 45, 110);
      rect(x + limitX, y + 1, max(0, w - limitX - 1), h - 2, 3);
    }

    // 現在のオフセットバー
    float cw = map(constrain(value, minVal, maxVal), minVal, maxVal, 0, w);
    noStroke();
    fill((value > 0 && value >= maxAllowedOffset) ? color(230, 140, 50) : color(70, 185, 200));
    rect(x + 1, y + 1, max(0, cw - 2), h - 2, 3);

    // 上限ライン (いずれかのモーターが 1000 に到達する位置)
    stroke(245, 80, 80);
    strokeWeight(2);
    line(x + limitX, y, x + limitX, y + h);
  }
}

class Button {
  float x, y, w, h;
  String label;
  int baseColor, activeColor;
  int fontSize = 13;

  Button(float x, float y, float w, float h, String label, int baseColor, int activeColor) {
    this(x, y, w, h, label, baseColor, activeColor, 13);
  }

  Button(float x, float y, float w, float h, String label, int baseColor, int activeColor, int fontSize) {
    this.x = x; this.y = y; this.w = w; this.h = h;
    this.label = label; this.baseColor = baseColor; this.activeColor = activeColor;
    this.fontSize = fontSize;
  }

  boolean hit(float mx, float my) {
    return mx >= x && mx <= x + w && my >= y && my <= y + h;
  }

  void draw(boolean active) {
    boolean hover = hit(mouseX, mouseY);
    fill(active ? activeColor : (hover ? lerpColor(baseColor, color(255), 0.15) : baseColor));
    stroke(active ? color(255) : color(130));
    strokeWeight(active ? 2 : 1);
    rect(x, y, w, h, 6);

    fill(255);
    textAlign(CENTER, CENTER);
    textSize(fontSize);
    text(label, x + w / 2, y + h / 2);
  }
}

// ============================================================================
// 起動前シリアルポート選択ダイアログ (macOS P3D フリーズ回避対応)
// ============================================================================
boolean isMacOS() {
  return System.getProperty("os.name").toLowerCase().indexOf("mac") >= 0;
}

String escapeAppleScript(String s) {
  return s.replace("\\", "\\\\")
          .replace("\"", "\\\"")
          .replace("\r", "")
          .replace("\n", "\\n");
}

String[] getOrderedSerialPorts(boolean mac) {
  String[] rawPorts = Serial.list();
  if (rawPorts == null || rawPorts.length == 0) return new String[0];

  ArrayList<String> candidates = new ArrayList<String>();
  if (mac) {
    for (int i = 0; i < rawPorts.length; i++) {
      if (rawPorts[i].startsWith("/dev/cu.")) candidates.add(rawPorts[i]);
    }
  }
  if (candidates.size() == 0) {
    for (int i = 0; i < rawPorts.length; i++) candidates.add(rawPorts[i]);
  }

  ArrayList<String> ordered = new ArrayList<String>();
  for (int i = 0; i < candidates.size(); i++) {
    String p = candidates.get(i);
    String lower = p.toLowerCase();
    if (lower.indexOf("usbmodem") >= 0 || lower.indexOf("usbserial") >= 0) ordered.add(p);
  }
  for (int i = 0; i < candidates.size(); i++) {
    String p = candidates.get(i);
    if (!ordered.contains(p)) ordered.add(p);
  }
  return ordered.toArray(new String[ordered.size()]);
}

String selectSerialPort() {
  boolean mac = isMacOS();
  String[] ports = getOrderedSerialPorts(mac);
  if (ports.length == 0) {
    showErrorDialog("利用可能なシリアルポートが見つかりませんでした。");
    return null;
  }
  if (mac) return selectPortMac(ports);

  Object selected = JOptionPane.showInputDialog(
    null,
    "接続するシリアルポートを選択してください:",
    "シリアルポート選択",
    JOptionPane.QUESTION_MESSAGE,
    null,
    ports,
    ports[0]
  );
  return (selected != null) ? selected.toString() : null;
}

String selectPortMac(String[] ports) {
  StringBuilder listExpr = new StringBuilder("{");
  for (int i = 0; i < ports.length; i++) {
    if (i > 0) listExpr.append(", ");
    listExpr.append("\"").append(escapeAppleScript(ports[i])).append("\"");
  }
  listExpr.append("}");

  String defaultItem = "\"" + escapeAppleScript(ports[0]) + "\"";
  String script =
    "choose from list " + listExpr.toString() +
    " with title \"シリアルポート選択\"" +
    " with prompt \"接続するシリアルポートを選択してください:\"" +
    " default items {" + defaultItem + "}";

  try {
    ProcessBuilder pb = new ProcessBuilder("osascript", "-e", "activate", "-e", script);
    Process proc = pb.start();
    BufferedReader reader = new BufferedReader(new InputStreamReader(proc.getInputStream(), "UTF-8"));
    String line = reader.readLine();
    reader.close();
    proc.waitFor();
    if (line == null) return null;
    line = line.trim();
    if (line.length() == 0 || line.equals("false")) return null;
    return line;
  } catch (Exception e) {
    println("ダイアログ表示エラー: " + e.getMessage());
    return null;
  }
}

void showErrorDialog(String message) {
  println(message);
  if (isMacOS()) {
    try {
      String script = "display alert \"エラー\" message \"" + escapeAppleScript(message) + "\" as critical";
      ProcessBuilder pb = new ProcessBuilder("osascript", "-e", "activate", "-e", script);
      Process proc = pb.start();
      proc.waitFor();
    } catch (Exception e) {
      println("アラート表示エラー: " + e.getMessage());
    }
  } else {
    JOptionPane.showMessageDialog(null, message, "エラー", JOptionPane.ERROR_MESSAGE);
  }
}
