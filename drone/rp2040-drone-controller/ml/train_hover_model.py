#!/usr/bin/env python3
"""
Step 3: テストベイでの水平制御・上昇ログから、各モーターの水平維持 PWM トリムモデル
(trim_i(T) = offsetA_i + slopeB_i * T) を機械学習で学習・比較評価し、RP2040 用パラメータを出力する。

ML ベストプラクティス準拠:
- スキーマ検証 & 欠損値解析
- 時系列順 (Chronological Split) の Train / Validation / Test 分割後に前処理を fit
- Baseline / Ridge (線形) / Polynomial Ridge (2次) / HistGradientBoostingRegressor を MAE・RMSE で比較
- RP2040 100Hz リアルタイム実装向け軽量パラメータ (TRIM コマンド) と評価レポートを出力
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
import yaml
from sklearn.ensemble import HistGradientBoostingRegressor
from sklearn.linear_model import Ridge
from sklearn.metrics import mean_absolute_error, root_mean_squared_error
from sklearn.pipeline import Pipeline
from sklearn.preprocessing import PolynomialFeatures, StandardScaler

REQUIRED_COLS = [
    "t_ms", "mode", "gx", "gy", "gz", "ax", "ay", "az",
    "roll", "pitch", "yaw", "m1", "m2", "m3", "m4", "throttle",
]
MOTOR_COLS = ["m1", "m2", "m3", "m4"]
FEATURE_COLS = ["throttle", "roll", "pitch", "gx", "gy", "gz", "ax", "ay", "az"]


def load_config(path: Path) -> dict:
    if path.exists():
        with path.open("r", encoding="utf-8") as f:
            return yaml.safe_load(f) or {}
    return {}


def chronological_split(df: pd.DataFrame, train_ratio: float, val_ratio: float):
    n = len(df)
    i_train = int(n * train_ratio)
    i_val = int(n * (train_ratio + val_ratio))
    return df.iloc[:i_train].copy(), df.iloc[i_train:i_val].copy(), df.iloc[i_val:].copy()


def evaluate_models_for_motor(
    train_df: pd.DataFrame,
    val_df: pd.DataFrame,
    test_df: pd.DataFrame,
    motor_idx: int,
    alphas: list[float],
    trim_a_clip: tuple[float, float],
    trim_b_clip: tuple[float, float],
) -> dict:
    col = MOTOR_COLS[motor_idx]

    # ターゲット: 各モーター出力とベーススロットルの差分 (水平維持に必要な補正量 ΔPWM_i)
    y_train = (train_df[col] - train_df["throttle"]).to_numpy(dtype=float)
    y_val = (val_df[col] - val_df["throttle"]).to_numpy(dtype=float)
    y_test = (test_df[col] - test_df["throttle"]).to_numpy(dtype=float)

    X_train_full = train_df[FEATURE_COLS].to_numpy(dtype=float)
    X_val_full = val_df[FEATURE_COLS].to_numpy(dtype=float)
    X_test_full = test_df[FEATURE_COLS].to_numpy(dtype=float)

    X_train_thr = train_df[["throttle"]].to_numpy(dtype=float)
    X_val_thr = val_df[["throttle"]].to_numpy(dtype=float)
    X_test_thr = test_df[["throttle"]].to_numpy(dtype=float)

    metrics = {}

    # 1. Naive Baseline (訓練データ平均)
    mean_pred = float(np.mean(y_train))
    metrics["baseline_mean"] = {
        "val_mae": float(mean_absolute_error(y_val, np.full_like(y_val, mean_pred))),
        "val_rmse": float(root_mean_squared_error(y_val, np.full_like(y_val, mean_pred))),
        "test_mae": float(mean_absolute_error(y_test, np.full_like(y_test, mean_pred))),
        "test_rmse": float(root_mean_squared_error(y_test, np.full_like(y_test, mean_pred))),
    }

    # 2. RP2040 実装モデル: 線形トリム Ridge(throttle -> ΔPWM_i) (a_i + b_i * throttle)
    best_lin = None
    best_lin_rmse = float("inf")
    best_alpha = alphas[0]
    for a in alphas:
        pipe = Pipeline([("scaler", StandardScaler()), ("reg", Ridge(alpha=a))])
        pipe.fit(X_train_thr, y_train)
        pred_v = pipe.predict(X_val_thr)
        rmse_v = float(root_mean_squared_error(y_val, pred_v))
        if rmse_v < best_lin_rmse:
            best_lin_rmse = rmse_v
            best_lin = pipe
            best_alpha = a

    # 物理スケール (生 throttle) での a_i, b_i を抽出
    scaler: StandardScaler = best_lin.named_steps["scaler"]
    reg: Ridge = best_lin.named_steps["reg"]
    slope_b = float(reg.coef_[0] / scaler.scale_[0])
    offset_a = float(reg.intercept_ - slope_b * scaler.mean_[0])
    offset_a = float(np.clip(offset_a, trim_a_clip[0], trim_a_clip[1]))
    slope_b = float(np.clip(slope_b, trim_b_clip[0], trim_b_clip[1]))

    pred_val_lin = offset_a + slope_b * X_val_thr[:, 0]
    pred_test_lin = offset_a + slope_b * X_test_thr[:, 0]
    metrics["ridge_linear_deployable"] = {
        "alpha": best_alpha,
        "val_mae": float(mean_absolute_error(y_val, pred_val_lin)),
        "val_rmse": float(root_mean_squared_error(y_val, pred_val_lin)),
        "test_mae": float(mean_absolute_error(y_test, pred_test_lin)),
        "test_rmse": float(root_mean_squared_error(y_test, pred_test_lin)),
    }

    # 3. 2次多項式 Ridge (スロットル + 姿勢・角速度特徴量)
    poly_pipe = Pipeline([
        ("scaler", StandardScaler()),
        ("poly", PolynomialFeatures(degree=2, include_bias=False)),
        ("reg", Ridge(alpha=10.0)),
    ])
    poly_pipe.fit(X_train_full, y_train)
    metrics["poly2_ridge_full"] = {
        "val_mae": float(mean_absolute_error(y_val, poly_pipe.predict(X_val_full))),
        "val_rmse": float(root_mean_squared_error(y_val, poly_pipe.predict(X_val_full))),
        "test_mae": float(mean_absolute_error(y_test, poly_pipe.predict(X_test_full))),
        "test_rmse": float(root_mean_squared_error(y_test, poly_pipe.predict(X_test_full))),
    }

    # 4. 非線形ベンチマーク: HistGradientBoostingRegressor
    hgb = HistGradientBoostingRegressor(max_depth=4, learning_rate=0.05, max_iter=120, random_state=42)
    hgb.fit(X_train_full, y_train)
    metrics["hist_gbm_full"] = {
        "val_mae": float(mean_absolute_error(y_val, hgb.predict(X_val_full))),
        "val_rmse": float(root_mean_squared_error(y_val, hgb.predict(X_val_full))),
        "test_mae": float(mean_absolute_error(y_test, hgb.predict(X_test_full))),
        "test_rmse": float(root_mean_squared_error(y_test, hgb.predict(X_test_full))),
    }

    return {
        "index": motor_idx,
        "motor": f"M{motor_idx + 1}",
        "offset_a": round(offset_a, 3),
        "slope_b": round(slope_b, 5),
        "metrics": metrics,
    }


def save_trim_plot(df: pd.DataFrame, results: list[dict], out_png: Path) -> None:
    fig, axes = plt.subplots(2, 2, figsize=(11, 7), sharex=True)
    thr_grid = np.linspace(df["throttle"].min(), df["throttle"].max(), 100)
    for idx, ax in enumerate(axes.flat):
        col = MOTOR_COLS[idx]
        delta = df[col] - df["throttle"]
        res = results[idx]
        ax.scatter(df["throttle"], delta, s=8, alpha=0.35, label="Observed ΔPWM")
        ax.plot(
            thr_grid,
            res["offset_a"] + res["slope_b"] * thr_grid,
            color="crimson",
            linewidth=2,
            label=f"Learned: {res['offset_a']:+.1f} {res['slope_b']:+.4f}*T",
        )
        ax.set_title(f"{res['motor']} Level Trim Curve")
        ax.set_xlabel("Base Throttle (PWM)")
        ax.set_ylabel("ΔPWM (m_i - throttle)")
        ax.grid(True, alpha=0.3)
        ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(out_png, dpi=140)
    plt.close(fig)


def write_markdown_report(summary: dict, out_md: Path) -> None:
    lines = [
        "# 水平ホバリング・上昇トリム 学習レポート",
        "",
        f"- 入力ファイル: `{summary['source_csv']}`",
        f"- 有効サンプル数（水平近傍フィルタ後）: `{summary['usable_rows']}` 行 "
        f"(Train `{summary['split']['train']}` / Val `{summary['split']['val']}` / Test `{summary['split']['test']}`)",
        f"- 欠損除外行数: `{summary['dropped_nan_rows']}` 行",
        "",
        "## モデル比較 (Test RMSE [PWM])",
        "",
        "| Motor | Baseline Mean | Ridge Linear (RP2040実装) | Poly2 Ridge | HistGBM | 学習済み `offsetA` | 学習済み `slopeB` |",
        "| :---: | :---: | :---: | :---: | :---: | :---: | :---: |",
    ]
    for m in summary["motors"]:
        mt = m["metrics"]
        lines.append(
            f"| {m['motor']} | {mt['baseline_mean']['test_rmse']:.2f} | "
            f"**{mt['ridge_linear_deployable']['test_rmse']:.2f}** | "
            f"{mt['poly2_ridge_full']['test_rmse']:.2f} | "
            f"{mt['hist_gbm_full']['test_rmse']:.2f} | "
            f"`{m['offset_a']:+.2f}` | `{m['slope_b']:+.5f}` |"
        )
    lines += [
        "",
        "## RP2040 へ送信するコマンド",
        "```text",
        *summary["rp2040_commands"],
        "```",
    ]
    out_md.write_text("\n".join(lines) + "\n", encoding="utf-8")


def main() -> None:
    parser = argparse.ArgumentParser(description="水平維持・上昇 PWM トリムモデルの学習")
    parser.add_argument("--csv", required=True, type=Path, help="入力フライトログ CSV")
    parser.add_argument("--config", default=Path(__file__).parent / "config.yaml", type=Path)
    parser.add_argument("--out", default=Path(__file__).parent / "data/learned_params.json", type=Path)
    args = parser.parse_args()

    cfg = load_config(args.config)
    ht = cfg.get("hover_training", {})

    raw = pd.read_csv(args.csv)
    missing = [c for c in REQUIRED_COLS if c not in raw.columns]
    if missing:
        raise ValueError(f"CSV に必須列が不足しています: {missing}")

    df = raw[REQUIRED_COLS].apply(pd.to_numeric, errors="coerce")
    dropped_nan = int(df.isna().any(axis=1).sum())
    df = df.dropna().sort_values("t_ms").reset_index(drop=True)

    # スロットル有効 & 水平近傍サンプルを抽出
    min_thr = float(ht.get("min_throttle", 100))
    max_tilt = float(ht.get("max_level_tilt_deg", 6.0))
    usable = df[
        (df["throttle"] >= min_thr)
        & (df["roll"].abs() <= max_tilt)
        & (df["pitch"].abs() <= max_tilt)
    ].reset_index(drop=True)

    if len(usable) < 40:
        raise ValueError(
            f"学習に十分な水平サンプルがありません ({len(usable)} 行)。"
            f"AUTO LEVEL モードでスロットルを変化させながら 40 行以上記録してください。"
        )

    train_df, val_df, test_df = chronological_split(
        usable,
        float(ht.get("train_ratio", 0.70)),
        float(ht.get("val_ratio", 0.15)),
    )

    alphas = list(ht.get("ridge_alphas", [0.1, 1.0, 10.0, 100.0]))
    a_clip = tuple(ht.get("trim_a_clip", [-250.0, 250.0]))
    b_clip = tuple(ht.get("trim_b_clip", [-0.35, 0.35]))

    motors = [
        evaluate_models_for_motor(train_df, val_df, test_df, i, alphas, a_clip, b_clip)
        for i in range(4)
    ]
    commands = [f"TRIM,{m['index']},{m['offset_a']:.2f},{m['slope_b']:.5f}" for m in motors]

    summary = {
        "source_csv": str(args.csv),
        "dropped_nan_rows": dropped_nan,
        "usable_rows": int(len(usable)),
        "split": {"train": len(train_df), "val": len(val_df), "test": len(test_df)},
        "motors": motors,
        "rp2040_commands": commands,
    }

    args.out.parent.mkdir(parents=True, exist_ok=True)
    with args.out.open("w", encoding="utf-8") as f:
        json.dump(summary, f, ensure_ascii=False, indent=2)

    save_trim_plot(usable, motors, args.out.parent / "trim_curves.png")
    write_markdown_report(summary, args.out.parent / "training_report.md")

    print("=== 学習完了 ===")
    for cmd in commands:
        print(" ", cmd)
    print(f"JSON    : {args.out}")
    print(f"Report  : {args.out.parent / 'training_report.md'}")
    print(f"Plot    : {args.out.parent / 'trim_curves.png'}")


if __name__ == "__main__":
    main()
