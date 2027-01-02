# RP2040 + BMX055 ドローン姿勢制御・可視化・機械学習システム

Adafruit QT Py RP2040 + BOSCH BMX055 + 4ch 24kHz PWM モーター制御 + Processing 可視化/コントローラ UI + Python 機械学習パイプラインの統合プロジェクトです。

詳細な仕様は [SPEC.md](./SPEC.md) を参照してください。

## 1. VS Code で開く
`rp2040-drone-controller.code-workspace` を VS Code で開くと、以下 4 フォルダがまとめて開きます。
- **Root**: `SPEC.md`, `README.md`
- **Firmware**: PlatformIO プロジェクト (`firmware/`)
- **Processing UI**: `processing/drone_controller_ui/`
- **Python ML**: `ml/`

## 2. RP2040 ファームウェアのビルド & 書き込み
PlatformIO（VS Code 拡張または CLI）で `firmware/` をビルド・書き込みします。
```bash
cd firmware
pio run -t upload
```

## 3. Processing コントローラ UI の起動
1. Processing 4 で `processing/drone_controller_ui/drone_controller_ui.pde` を開いて実行します。
2. 起動前のポート選択ダイアログで RP2040（例: `/dev/cu.usbmodem101`）を選択します。
3. **安全のため必ず `SPACE` キー（非常停止）にすぐ手が届く状態でテストしてください。**

### 基本操作フロー（テストベイ内）
1. **Step 1（静止校正）**: 機体を水平に静置し、UI の `1. STATIC CAL` を押す（約 2 秒で完了）。
2. **Step 2（モーター配置自動同定）**: 周囲の安全を確認し、`2. MOTOR ID` を押すと M1→M2→M3→M4 を順に低出力パルス駆動して配置・ミキシング係数を自動推定します。
3. **手動確認**: `MANUAL` モードで各モータースライダーまたは一括スロットルで動作確認します。
4. **水平維持 & ログ取得**: `LOG START` を ON にして `AUTO LEVEL` モードに切り替え、スロットル調整または `3. AUTO CLIMB` でデータを記録します。

## 4. Python 機械学習環境のセットアップと実行
```bash
cd ml
python3 -m venv .venv
.venv/bin/pip install -r requirements.txt
```

### Step 2 ログからモーター配置・ミキシング行列を精密同定
```bash
.venv/bin/python motor_identifier.py --csv data/flight_log_XXXX.csv --out data/identified_motors.json
```

### Step 3 ログから水平ホバリング・上昇トリムを学習
```bash
.venv/bin/python train_hover_model.py --csv data/flight_log_XXXX.csv --out data/learned_params.json
```

### 学習済みパラメータを RP2040 へ送信・反映
```bash
.venv/bin/python serial_controller.py apply --port /dev/cu.usbmodem101 --motors data/identified_motors.json --params data/learned_params.json
```
