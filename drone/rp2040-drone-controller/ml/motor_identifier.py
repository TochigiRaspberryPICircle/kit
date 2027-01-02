#!/usr/bin/env python3
"""
Step 2: 単独モーター駆動ログから M1〜M4 の配置・ミキシング行列を自動同定するスクリプト。

使い方:
    .venv/bin/python motor_identifier.py \
        --csv data/flight_log_YYYYMMDD_HHMMSS.csv \
        --out data/identified_motors.json
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np
import pandas as pd
import yaml

REQUIRED_COLS = [
    "t_ms", "mode", "gx", "gy", "gz", "ax", "ay", "az",
    "roll", "pitch", "yaw", "m1", "m2", "m3", "m4", "throttle",
]
MOTOR_COLS = ["m1", "m2", "m3", "m4"]


def load_config(path: Path) -> dict:
    if path.exists():
        with path.open("r", encoding="utf-8") as f:
            return yaml.safe_load(f) or {}
    return {}


def classify_quadrant(mix_roll: float, mix_pitch: float, mag_norm: float) -> tuple[str, int]:
    if mag_norm < 0.25:
        return "UNKNOWN", 0
    if mix_pitch >= 0.0 and mix_roll < 0.0:
        return "FR", 1
    if mix_pitch >= 0.0 and mix_roll >= 0.0:
        return "FL", 2
    if mix_pitch < 0.0 and mix_roll >= 0.0:
        return "RL", 3
    return "RR", 4


def identify_motors(df: pd.DataFrame, cfg: dict) -> dict:
    missing_cols = [c for c in REQUIRED_COLS if c not in df.columns]
    if missing_cols:
        raise ValueError(f"CSV に必須列が不足しています: {missing_cols}")

    # 欠損値チェック・数値化
    work = df[REQUIRED_COLS].apply(pd.to_numeric, errors="coerce")
    nan_rows = int(work.isna().any(axis=1).sum())
    if nan_rows > 0:
        print(f"[WARN] 欠損を含む {nan_rows} 行を除外します。")
        work = work.dropna().reset_index(drop=True)

    id_cfg = cfg.get("motor_identification", {})
    min_active = float(id_cfg.get("min_active_pwm", 120))
    other_max = float(id_cfg.get("other_motor_max_pwm", 20))
    min_samples = int(id_cfg.get("min_samples_per_motor", 10))
    gyro_w = float(id_cfg.get("gyro_weight", 0.15))

    # 全モーター停止区間をベースラインとする
    idle_mask = (work[MOTOR_COLS] <= other_max).all(axis=1)
    if idle_mask.sum() < 5:
        raise ValueError("ベースラインとなるモーター停止区間が不足しています。")
    base = work.loc[idle_mask, ["roll", "pitch", "gx", "gy", "gz", "ax", "ay", "az"]].median()

    raw_resp = []
    per_motor_stats = []

    for idx, col in enumerate(MOTOR_COLS):
        others = [c for c in MOTOR_COLS if c != col]
        solo_mask = (work[col] >= min_active) & (work[others] <= other_max).all(axis=1)
        sub = work.loc[solo_mask]
        if len(sub) < min_samples:
            print(f"[WARN] M{idx + 1} の単独駆動サンプル数が不足 ({len(sub)} 行)。")
            raw_resp.append((0.0, 0.0, 0.0))
            per_motor_stats.append({
                "index": idx,
                "motor": f"M{idx + 1}",
                "samples": int(len(sub)),
                "mean_pwm": float(sub[col].mean()) if len(sub) else 0.0,
                "d_roll": 0.0,
                "d_pitch": 0.0,
                "d_gx": 0.0,
                "d_gy": 0.0,
                "d_gz": 0.0,
            })
            continue

        mean_pwm = float(sub[col].mean())
        scale = 350.0 / max(mean_pwm, 1.0)
        d_roll = float(sub["roll"].mean() - base["roll"]) * scale
        d_pitch = float(sub["pitch"].mean() - base["pitch"]) * scale
        d_gx = float(sub["gx"].mean() - base["gx"]) * scale
        d_gy = float(sub["gy"].mean() - base["gy"]) * scale
        d_gz = float(sub["gz"].mean() - base["gz"]) * scale

        eff_r = d_roll + gyro_w * d_gx
        eff_p = d_pitch + gyro_w * d_gy
        eff_y = d_gz
        raw_resp.append((eff_r, eff_p, eff_y))

        per_motor_stats.append({
            "index": idx,
            "motor": f"M{idx + 1}",
            "samples": int(len(sub)),
            "mean_pwm": round(mean_pwm, 1),
            "d_roll": round(d_roll, 4),
            "d_pitch": round(d_pitch, 4),
            "d_gx": round(d_gx, 4),
            "d_gy": round(d_gy, 4),
            "d_gz": round(d_gz, 4),
        })

    arr = np.array(raw_resp, dtype=float)
    max_r = max(float(np.max(np.abs(arr[:, 0]))), 0.5)
    max_p = max(float(np.max(np.abs(arr[:, 1]))), 0.5)
    max_y = max(float(np.max(np.abs(arr[:, 2]))), 1.0)

    motors_out = []
    commands = []
    for idx in range(4):
        mr = float(np.clip(arr[idx, 0] / max_r, -1.0, 1.0))
        mp = float(np.clip(arr[idx, 1] / max_p, -1.0, 1.0))
        my = float(np.clip(arr[idx, 2] / max_y, -1.0, 1.0))
        mag_norm = float(np.hypot(arr[idx, 0], arr[idx, 1]))
        pos_name, pos_code = classify_quadrant(mr, mp, mag_norm)

        entry = {
            **per_motor_stats[idx],
            "position": pos_name,
            "position_code": pos_code,
            "mix_roll": round(mr, 4),
            "mix_pitch": round(mp, 4),
            "mix_yaw": round(my, 4),
        }
        motors_out.append(entry)
        commands.append(f"MIX,{idx},{mr:.3f},{mp:.3f},{my:.3f}")

    return {
        "baseline": {k: round(float(v), 4) for k, v in base.items()},
        "motors": motors_out,
        "rp2040_commands": commands,
    }


def main() -> None:
    parser = argparse.ArgumentParser(description="M1-M4 モーター配置・ミキシング自動同定")
    parser.add_argument("--csv", required=True, type=Path, help="入力ログ CSV ファイル")
    parser.add_argument("--config", default=Path(__file__).parent / "config.yaml", type=Path)
    parser.add_argument("--out", default=Path(__file__).parent / "data/identified_motors.json", type=Path)
    args = parser.parse_args()

    cfg = load_config(args.config)
    df = pd.read_csv(args.csv)
    result = identify_motors(df, cfg)

    args.out.parent.mkdir(parents=True, exist_ok=True)
    with args.out.open("w", encoding="utf-8") as f:
        json.dump(result, f, ensure_ascii=False, indent=2)

    print("=== モーター配置・ミキシング同定結果 ===")
    for m in result["motors"]:
        print(
            f"  {m['motor']}: pos={m['position']:7s} | "
            f"mixR={m['mix_roll']:+.3f}, mixP={m['mix_pitch']:+.3f}, mixY={m['mix_yaw']:+.3f} "
            f"(n={m['samples']})"
        )
    print(f"保存先: {args.out}")


if __name__ == "__main__":
    main()
