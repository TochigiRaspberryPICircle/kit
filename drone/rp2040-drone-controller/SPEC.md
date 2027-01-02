# RP2040 + BMX055 自律水平姿勢制御ドローン 開発仕様書 (`SPEC.md`)

> 本ドキュメントは、VS Code 上から **Google Antigravity** へ機能追加・パラメータ調整・アップデートを依頼する際の正本（Single Source of Truth）仕様書です。

---

## 1. プロジェクト概要・目的

**Adafruit QT Py RP2040**、9軸センサ **BOSCH BMX055**、および 4ch ハードウェア PWM（24 kHz）によるモーター制御を統合し、テストベイ内でドローンが**水平姿勢（Roll = 0°, Pitch = 0°）を保ちながら安定して浮上・上昇できる制御システム**を構築する。

### コア要件
1. **マイコン（RP2040 / PlatformIO）**:
   - BMX055 から加速度・ジャイロ・地磁気を取得し、Madgwick AHRS で姿勢角（Roll / Pitch / Yaw）を推定する。
   - 4ch 24 kHz PWM（分解能 `0〜2000`）でモーター `M1〜M4` を駆動する。
   - 安全機構（起動時停止、非常停止、通信途絶フェイルセーフ、傾き異常カットオフ、PWM 上限リミット）を備える。
2. **Processing 可視化 & コントローラ UI**:
   - 起動前ダイアログでシリアルポートを選択する（macOS `P3D` フリーズ対策済み）。
   - センサ波形・姿勢ゲージ・3D 姿勢表示と、**M1〜M4 個別マニュアル PWM スライダー／ALL 相対オフセットスライダー／自動キャリブレーション／水平制御／非常停止**を 1 画面に統合する。
   - **MANUAL 時の `ALL` スライダー仕様**: M1〜M4 を個別に設定した基準値（`manualBase[0..3]`）を保持したまま、全チャンネルへ同一オフセットを加算して一括上昇・下降できる。**M1〜M4 のいずれか 1 つでも現在の安全上限（`pwmSafeMax`、初期値 `1000`〜最大 `2000`）に達した時点で、それ以上全チャンネルをアップできないようロックする**（各モーター間の相対差を崩さない）。
   - **PWM パワーチューニング UI（`PWM POWER TUNING`）**: Processing 画面上から RP2040 の PWM 周波数（`500 Hz 〜 50 kHz`、プリセット `1k/4k/8k/12k/16k/24k Hz` ＋ `-/+`）、PWM 安全上限（`50% / 70% / 80% / 90% / 100%`）、GPIO ドライブ強度（`2/4/8/12 mA`）、スルーレート（`SLOW / FAST`）、PWM 位相分散（`SYNC / STAGGER`）をリアルタイムに変更・同期できる。
   - **バッテリー電圧モニター & 保護（`BATT (A0/GP29)`）**: RP2040 の空き ADC ピン `A0 (GPIO29 / ADC3)` で分圧抵抗経由のバッテリー電圧を 20 Hz 計測し、現在電圧・残量バー・リアルタイム電圧サグ波形（低電圧／高電圧カットオフ基準線付き）・最低電圧（Min）リセット・分圧比（`Div`）校正・**低電圧／高電圧自動停止保護（`PROT` / `L` / `H`）**を画面操作および CSV（`vbat` 列）へ記録する。
   - **M1〜M4 モーター配置の手動設定 & 設定ファイル自動保存**: 各モータースライダー右横の `POS` ボタンをクリックすることで `FR (右前) → FL (左前) → RL (左後) → RR (右後)` を手動切替できる。変更すると **3D ドローン表示上の M1〜M4 位置**と **RP2040 側の制御ミキシング行列**の両方が即時同期される（重複配置時はオレンジ色で警告表示）。また、モーター配置・PWM 設定・安全上限・バッテリー分圧比／保護閾値の変更内容は `processing/drone_controller_ui/ui_settings.json` へ自動保存され、次回起動時および RP2040 再起動時に自動読み込み・自動反映される。
   - 機械学習用 CSV ログをワンクリックで記録できる。
3. **3段階 自動キャリブレーション & 機械学習（Python）**:
   - **Step 1（静止オフセット校正）**: 停止状態でジャイロ・加速度オフセットを計測し、静止面を水平基準（Roll=0, Pitch=0）に設定する。
   - **Step 2（モーター配置・ミキシング自動同定）**: `M1〜M4` を 1 つずつ単独駆動し、ジャイロ・加速度の応答から各モーターの機体上配置（前後左右）とミキシング行列を自動把握する。
   - **Step 3（水平維持・上昇トリム学習）**: テストベイ内でモーターを駆動しながら姿勢・角速度・加速度・PWM ログを収集し、Python 側で各モーターの推力ばらつき補正（トリムカーブ `offsetA + slopeB * throttle`）および制御パラメータを機械学習し、水平を保ちながら上昇できる PWM 制御を実現する。

---

## 2. ハードウェア構成・ピン定義

### マイコン & センサ
| 項目 | 仕様 |
| :--- | :--- |
| マイコン | Adafruit QT Py RP2040 (`earlephilhower` Arduino コア) |
| IMU (9-DoF) | BOSCH BMX055（I2C アドレス: Accl `0x19`, Gyro `0x69`, Mag `0x13` / JP1-JP3 Open） |
| I2C バス | `Wire`（I2C0 端面パッド: `GPIO24=SDA`, `GPIO25=SCL`）。STEMMA QT を使う場合は `Wire1`（`GPIO22=SDA1`, `GPIO23=SCL1`）へ変更 |
| PWM 周波数 / 分解能 | `24,000 Hz`（24 kHz） / `0 〜 2000` |

### モーター PWM ピン割り当て（`firmware/include/config.h`）
| チャンネル | シルク印刷 | GPIO 番号 | 備考 |
| :--- | :--- | :---: | :--- |
| `M1` | `A1` | `GPIO28` | 初期配置は未固定（Step 2 で自動同定） |
| `M2` | `A2` | `GPIO27` | 初期配置は未固定（Step 2 で自動同定） |
| `M3` | `A3` | `GPIO26` | 初期配置は未固定（Step 2 で自動同定） |
| `M4` | `SCK` | `GPIO6` | 初期配置は未固定（Step 2 で自動同定） |
| `VBAT` | `A0` | `GPIO29` | バッテリー電圧監視 ADC3（**必須**: 10kΩ+10kΩ 等の分圧抵抗経由で 3.3V 以下にして入力） |

> **ハードウェア実装上の重要知見（必守事項）**
> - RP2040（`earlephilhower/arduino-pico`）＋ BMX055 の組み合わせでは、`BMX055_Accl()` / `BMX055_Gyro()` に `endTransmission(false)`（Repeated Start）を使うと、直後の `BMX055_Mag()`（`0x13`）の読み出しが失敗して `0.00` 固定になる現象が確認されている。
> - **必ず全センサ（Accl / Gyro / Mag）の読み出しで `endTransmission()`（STOP あり）＋ 1 バイト読み出しを使用すること。**

### テストベイ環境（確定仕様：Type C — Z軸＋2軸傾き自由・領域拘束型）
実機写真に基づき、以下の物理構造を前提として制御・安全設計を行う：
- **可動自由度**:
  - **Z 軸（上下）**: 左側垂直リニアレール＋水平プレートにより上下方向へスムーズにスライド可能。
  - **Roll / Pitch（2軸傾き）**: 水平プレートと 4 本のガイドネジは飛び出し防止ガイドとして機能し、機体本体は一定角度まで Roll・Pitch ともに自由に傾斜可能。
- **実機ハードウェア構成**:
  - コアレスブラシド DC モーター × 4（対角ペアプロペラ、X 配置）
  - ベースプレート上に Adafruit QT Py RP2040 および 4ch MOSFET ドライバ基板を固定し、機体へ 4 本のツイストペア線で給電。
  - 機体上部の白いユニバーサルプレートに BMX055 を搭載（薄型スポンジテープ等で防振実装を推奨）。
- **物理制約に伴うファームウェア対策**:
  1. **過大傾斜カットオフ**: テストベイ内での接触・転倒防止のため `DEFAULT_MAX_TILT_DEG = 30.0°`（初期値）に設定。
  2. **プロペラ振動対策**: BMX055 加速度センサ内蔵 LPF を `BW = 31.25 Hz`（レジスタ `0x10 = 0x0A`）、ジャイロを `ODR = 200 Hz / BW = 23 Hz` に設定して高周波振動を除去。
  3. **接地時 I 項ワインドアップ防止**: プレートに接地している低スロットル域（`baseThrottle < PID_I_ACTIVE_THR`、初期値 `250`）では PID の積分項（`I`）を蓄積せず `0` にリセットし、離陸瞬間の急な跳ね・傾きを防止。
  4. **I2C ノイズ対策**: RP2040〜BMX055 間の I2C 4 線（`3V3/GND/SDA/SCL`）はモーター PWM 配線から離し、柔らかい細線（30AWG シリコン線等）でたるみを持たせて配線すること。
  5. **Step 2 単独駆動バイアス対応**: 機体・配線自重で 1 モーター単独低出力では傾きが出にくい場合に備え、`CAL_MOTOR,<pulsePwm>[,<biasPwm>]` で全モーターに軽い予圧（`biasPwm`）を与えつつ 1 軸ずつパルス駆動できる仕様とする。

---

## 3. ディレクトリ構成

```text
rp2040-drone-controller/
├── rp2040-drone-controller.code-workspace   # VS Code ワークスペース定義
├── SPEC.md                                  # 本仕様書
├── README.md                                # セットアップ・実行手順
├── .gitignore
├── firmware/                                # PlatformIO プロジェクト
│   ├── platformio.ini
│   ├── include/
│   │   ├── config.h                         # ピン・定数・安全リミット
│   │   └── protocol.h                       # シリアルプロトコル定義
│   └── src/
│       └── main.cpp                         # メインファームウェア
├── processing/
│   └── drone_controller_ui/
│       └── drone_controller_ui.pde          # 可視化 + マニュアル/自動制御 UI
└── ml/
    ├── requirements.txt                     # Python 依存関係 (venv + pip)
    ├── config.yaml                          # ML 学習・安全設定
    ├── motor_identifier.py                  # Step 2: モーター配置・ミキシング自動同定
    ├── train_hover_model.py                 # Step 3: 水平ホバリング/上昇トリム学習
    ├── serial_controller.py                 # RP2040 直接ログ取得 & パラメータ書込み CLI
    └── data/                                # ログ CSV・学習済み JSON・評価レポート保存先
```

---

## 4. ソフトウェアアーキテクチャ & 制御仕様

### 4.1 制御ループ周期（RP2040）
- **制御・IMU 更新周期**: `100 Hz`（`10 ms` 周期）
  - Gyro・Accl は毎周期（`100 Hz`）取得。
  - Mag は ODR が `10 Hz` のため 5 周期に 1 回（`20 Hz`）取得し、I2C 占有時間を抑える。
- **シリアルテレメトリ送信周期**: `50 Hz`（2 制御周期に 1 回送信）
- **シリアル通信速度**: `115200 bps`（将来的に高速化が必要な場合は `230400` 以上へ拡張可）

### 4.2 動作モード（状態遷移）
| モード ID | 名称 | モーター出力 | 概要 |
| :---: | :--- | :---: | :--- |
| `0` | `MODE_DISARM` | 全停止 (`0`) | 起動時・非常停止・フェイルセーフ後の安全待機状態 |
| `1` | `MODE_MANUAL` | 手動指定 | Processing の M1〜M4 スライダー値を安全上限クリップして出力 |
| `2` | `MODE_CAL_STATIC` | 全停止 (`0`) | Step 1: 静止状態で 200 サンプル（約 2 秒）取得しジャイロ・水平オフセット校正 |
| `3` | `MODE_CAL_MOTOR_ID` | 1ch ずつ単独駆動 | Step 2: M1→M2→M3→M4 を順に低出力パルス駆動し、姿勢・角速度応答から配置とミキシング符号を自動推定 |
| `4` | `MODE_AUTO_LEVEL` | PID + ML トリム | Step 3: ベーススロットル + 学習済みトリム + Roll/Pitch/Yaw PID で水平維持＆上昇制御 |

### 4.3 制御則（`MODE_AUTO_LEVEL`）
各モーター $i \in \{0,1,2,3\}$（`M1〜M4`）の PWM 指令値 $u_i$ は以下で計算する：

$$u_i = \mathrm{clip}\Big(T + (a_i + b_i \cdot T) + B_{r,i}\, u_{\text{roll}} + B_{p,i}\, u_{\text{pitch}} + B_{y,i}\, u_{\text{yaw}},\; 0,\; \text{PWM\_SAFE\_MAX}\Big)$$

- $T$: ベーススロットル（手動設定、または `CLIMB` コマンドによる緩やかな自動上昇ランプ）
- $a_i, b_i$: Python ML（`train_hover_model.py`）で学習したモーター $i$ の推力ばらつき補正（デッドバンドオフセット $a_i$ と傾き補正 $b_i$）
- $B_{r,i}, B_{p,i}, B_{y,i}$: Step 2（オンボードまたは `motor_identifier.py`）で同定したミキシング係数（`[-1.0, +1.0]`）
- $u_{\text{roll}}, u_{\text{pitch}}, u_{\text{yaw}}$: 目標角 `(0°, 0°)` に向けた PID 出力（アンチワインドアップ付き、微分項はジャイロ角速度ベースで微分キックを抑制）

### 4.4 自動上昇（Auto-Climb）ルール
- `CLIMB,<targetThr>,<ratePerSec>` 受信時、現在スロットルから `targetThr` へ向けて `ratePerSec`（PWM/秒）で滑らかに増加させる。
- 傾き誤差 `max(|roll|, |pitch|) > CLIMB_HOLD_TILT_DEG`（初期値 `8.0°`）の間は上昇を一時保留し、水平回復後に再開する。

### 4.5 安全機構（不変条件 / Safety Invariants）
**今後のアップデートでも以下は絶対に削除・無効化しないこと：**
1. 起動直後は `pinMode(OUTPUT)` + `digitalWrite(LOW)` → PWM 初期化（`duty = 0`）→ `MODE_DISARM`。
2. `STOP` コマンド（Processing では `SPACE` キーまたは赤色 STOP ボタン）で即座に全モーター `0`＆`MODE_DISARM`。
3. **通信途絶ウォッチドッグ**: `MODE_DISARM` 以外のモーター駆動モードで `1500 ms` 以上 PC からのコマンド／`PING` が途絶えた場合、自動で `MODE_DISARM`（全停止）。
4. **過大傾斜カットオフ**: `MODE_AUTO_LEVEL` 中に `|roll| > maxTiltDeg` または `|pitch| > maxTiltDeg`（初期値 `30°`）を検出したら即座に `MODE_DISARM`。
5. **PWM 安全上限**: すべてのモーター出力は `pwmSafeMax`（初期値 `1000 / 2000 = 50%`、最大 `2000`）で必ずクリップする。
6. **バッテリー低電圧・高電圧自動停止保護**: `A0 (GPIO29)` に分圧抵抗経由でバッテリーが接続されている（`>= 0.50V`）かつ保護 ON の場合、低電圧（初期 `<= 3.20V` が `400 ms` 継続）または高電圧（初期 `>= 5.75V` が `150 ms` 継続）を検知すると即座に `MODE_DISARM`（PWM = 0、全停止）とし、異常電圧中のモーター起動コマンドもブロックする。なお `5.50V 〜 5.74V` は高電圧コーション表示のみとし、モーター駆動は継続可能とする。

---

## 5. シリアル双方向プロトコル仕様（`115200 bps`, `\n` 終端 CSV）

### 5.1 RP2040 → PC（テレメトリ）
既存の `graph_UI_1280x832.pde` と互換のパケット ID `1〜4` を維持し、`5〜8` と `#` ログ行を拡張する。

| ID | フォーマット | 内容 |
| :---: | :--- | :--- |
| `1` | `1,gx,gy,gz` | 校正済みジャイロ角速度 (`deg/s`) |
| `2` | `2,ax,ay,az` | 校正済み加速度 (`g`) |
| `3` | `3,mx,my,mz` | 地磁気生値 (13-bit / 15-bit) |
| `4` | `4,roll,pitch,yaw` | 水平基準オフセット済み姿勢角 (`deg`) |
| `5` | `5,m1,m2,m3,m4,throttle` | 実出力 PWM (`0〜2000`) とベーススロットル |
| `6` | `6,mode,armed,calStaticDone,calMotorDone,pwmSafeMax,climbing` | 制御状態フラグ |
| `7` | `7,kpR,kiR,kdR,kpP,kiP,kdP` | Roll/Pitch PID ゲイン現在値 |
| `8` | `8,idx,mixR,mixP,mixY,trimA,trimB,posCode` | モーター `idx (0..3)` のミキシング＆ML トリム＆推定位置コード (`0=UNK,1=FR,2=FL,3=RL,4=RR`) |
| `9` | `9,freqHz,driveMa,fastSlew,phaseShift,maxTiltDeg` | 現在の PWM ハードウェア設定（周波数・GPIO ドライブ強度・スルーレート・位相分散）と最大傾斜角 |
| `10` | `10,volt,minVolt,rawAdc,divRatio,lowWarnVolt,protEn,cutLowV,cutHighV,highWarnVolt` | バッテリー電圧監視結果（現在電圧・最低電圧・12-bit ADC 生値・分圧比・低電圧警告・保護ON/OFF・低/高電圧カットオフ・高電圧コーション閾値） |
| `#` | `#INFO,...` / `#MOTOR_ID,...` / `#ERR,...` | イベント通知・診断ログ（Processing のグラフパーサは無視してステータス表示のみ） |

### 5.2 PC → RP2040（コマンド）
| コマンド | 引数 | 動作 |
| :--- | :--- | :--- |
| `STOP` | なし | 非常停止（即 `MODE_DISARM`, 全 PWM=0） |
| `PING` | なし | ハートビート（ウォッチドッグ更新） |
| `MODE,<m>` | `0=DISARM, 1=MANUAL, 4=AUTO_LEVEL` | 動作モード切替 |
| `PWM,<m1>,<m2>,<m3>,<m4>` | 各 `0〜2000` | `MODE_MANUAL` 時の個別 PWM 指令 |
| `THR,<val>` | `0〜2000` | `MODE_AUTO_LEVEL` 時のベーススロットル設定（自動上昇は解除） |
| `CLIMB,<target>,<rate>` | 目標 PWM, 上昇速度(`PWM/s`) | 水平を保ちながらの自動上昇ランプ開始 |
| `CAL_STATIC` | なし | Step 1: 静止オフセット校正開始（モーター全停止） |
| `CAL_MOTOR,<pwm>[,<bias>]` | テスト PWM (例: `350`), 任意バイアス PWM (初期 `0`) | Step 2: M1〜M4 単独駆動による配置・ミキシング自動同定開始 |
| `PID,<kpR>,<kiR>,<kdR>,<kpP>,<kiP>,<kdP>` | 各 float | Roll/Pitch PID ゲイン更新 |
| `POS,<idx>,<posCode>` | `idx=0..3`, `1=FR,2=FL,3=RL,4=RR` | M1〜M4 の物理配置を手動設定し、対応する X 配置ミキシング符号および 3D 表示位置を即時更新 |
| `MIX,<idx>,<mixR>,<mixP>,<mixY>[,<pos>]` | `idx=0..3`, 各 `-1.0..+1.0` | モーターミキシング係数設定（`pos` 省略時は符号から自動分類） |
| `TRIM,<idx>,<offsetA>,<slopeB>` | `idx=0..3`, float | Python ML で学習したトリム補正係数設定 |
| `LIMIT,<maxPwm>,<maxTiltDeg>` | `100..2000`, `10..80` | 安全上限（最大 PWM / カットオフ傾斜角）更新 |
| `PWMCFG,<freqHz>,<driveMa>,<fastSlew>,<phaseShift>` | `500..50000`, `2/4/8/12`, `0/1`, `0/1` | PWM 周波数・GPIO ドライブ強度・スルーレート・位相分散（SYNC/STAGGER）を動的変更 |
| `BATTCAL,<divRatio>[,<lowWarnVolt>]` | `1.0..10.0`, `2.5..10.0` | バッテリー電圧計測の分圧比および低電圧警告閾値を更新 |
| `BATTPROT,<en>,<cutLowV>,<cutHighV>[,<highWarnV>]` | `0/1`, `2.5..10.0`, `3.5..12.0`, 任意 | バッテリー低電圧・高電圧自動停止保護の ON/OFF、カットオフ閾値、高電圧コーション閾値を更新 |
| `BATT_RESET_MIN` | なし | 記録中の最低電圧（負荷時サグ記録）を現在電圧でリセット |
| `GET_PARAMS` | なし | 現在の PID / MIX / TRIM / PWM / BATT 設定パラメータ（ID `7`〜`10`）を再送要求 |

---

## 6. Python 機械学習・同定パイプライン仕様（`ml/`）

### 6.1 ログ CSV スキーマ（Processing / `serial_controller.py` 共通）
```csv
t_ms,mode,gx,gy,gz,ax,ay,az,roll,pitch,yaw,m1,m2,m3,m4,throttle,vbat
```

### 6.2 Step 2: モーター配置・ミキシング自動同定（`ml/motor_identifier.py`）
- 単独駆動ログ（`mode == 3` または各モーター単独 `MANUAL` スイープ）から、無駆動ベースラインと各モーター駆動区間を比較する。
- 各モーター $i$ が生み出す $(\Delta \text{roll}, \Delta \text{pitch}, \Delta \dot{\omega}_x, \Delta \dot{\omega}_y, \Delta \dot{\omega}_z)$ を集計し、制御効果行列 $B$ と推定配置（`FR / FL / RL / RR`）を算出する。
- 結果を `ml/data/identified_motors.json` に保存し、`serial_controller.py apply` で RP2040 へ反映可能にする。

### 6.3 Step 3: 水平ホバリング＆上昇トリム学習（`ml/train_hover_model.py`）
- テストベイでの水平制御・上昇実験 CSV を読み込み、以下を実施する：
  1. スキーマ検証・欠損値処理・異常値除外。
  2. 時系列順（Chronological Split）で Train / Validation / Test に分割してから前処理・学習（データリーク防止）。
  3. 複数モデルの比較評価（Baseline 平均 / **Ridge 線形モデル** / **Polynomial Ridge (2次)** / **HistGradientBoostingRegressor**）を MAE / RMSE で実施し、`ml/data/training_report.md` とグラフを出力。
  4. RP2040 で 100 Hz リアルタイム実行可能な軽量パラメータ（各モーターの `offsetA`, `slopeB`）を `ml/data/learned_params.json` へエクスポート。

---

## 7. 今後のアップデート方針（Google Antigravity 向けロードマップ）

VS Code 上から Antigravity へ追加開発を依頼する際は、本 `SPEC.md` を参照のうえ以下を段階的に進める：

1. **テストベイ写真・寸法の反映**: 実機の物理制約・BMX055 取り付け向きに合わせて座標系・安全傾斜角・テスト PWM 値を最適化。
2. **EEPROM / LittleFS 永続化**: キャリブレーション結果（オフセット・ミキシング・ML トリム・PID ゲイン）を RP2040 内蔵フラッシュへ保存し、電源再投入後も保持できるようにする。
3. **オンライン強化学習 / 適応制御（RLS）**: バッテリー電圧低下に伴う推力変化へ追従する逐次最小二乗法（RLS）または Python オンライン適応ループの追加。
4. **高度（Z軸）推定の強化**: 必要に応じて ToF 距離センサ（VL53L0X/VL53L1X）や気圧センサを I2C バスへ追加し、目標高度ホバリングへ拡張。
