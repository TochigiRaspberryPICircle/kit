#!/usr/bin/env python3
"""
RP2040 とシリアル通信して直接キャリブレーションログを取得したり、
Python で同定・学習した MIX / TRIM / PID パラメータを RP2040 へ書き込む CLI。

使用例:
  # 1) 自動キャリブレーション (Step1 + Step2) を実行して CSV 保存
  .venv/bin/python serial_controller.py record --port /dev/cu.usbmodem101 --cal-motor 350 --duration 12

  # 2) 同定済みモーター配置・学習済みトリムを RP2040 へ反映
  .venv/bin/python serial_controller.py apply --port /dev/cu.usbmodem101 \
      --motors data/identified_motors.json --params data/learned_params.json
"""

from __future__ import annotations

import argparse
import csv
import datetime as dt
import json
import time
from pathlib import Path

import serial


def send_cmd(ser: serial.Serial, cmd: str) -> None:
    ser.write((cmd.strip() + "\n").encode("utf-8"))
    ser.flush()


def cmd_record(args: argparse.Namespace) -> None:
    out_path = args.out
    if out_path is None:
        ts = dt.datetime.now().strftime("%Y%m%d_%H%M%S")
        out_path = Path(__file__).parent / "data" / f"flight_log_{ts}.csv"
    out_path.parent.mkdir(parents=True, exist_ok=True)

    state = {
        "mode": 0, "gx": 0.0, "gy": 0.0, "gz": 0.0,
        "ax": 0.0, "ay": 0.0, "az": 1.0,
        "roll": 0.0, "pitch": 0.0, "yaw": 0.0,
        "m1": 0, "m2": 0, "m3": 0, "m4": 0, "throttle": 0.0,
    }

    with serial.Serial(args.port, args.baud, timeout=0.2) as ser, out_path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(["t_ms", "mode", "gx", "gy", "gz", "ax", "ay", "az", "roll", "pitch", "yaw", "m1", "m2", "m3", "m4", "throttle"])

        time.sleep(0.5)
        if args.cal_static:
            send_cmd(ser, "CAL_STATIC")
            time.sleep(2.4)
        if args.cal_motor is not None:
            send_cmd(ser, f"CAL_MOTOR,{args.cal_motor}")

        start = time.monotonic()
        last_ping = start
        rows = 0
        try:
            while time.monotonic() - start < args.duration:
                now = time.monotonic()
                if now - last_ping >= 0.3:
                    send_cmd(ser, "PING")
                    last_ping = now

                raw = ser.readline().decode("utf-8", errors="replace").strip()
                if not raw:
                    continue
                if raw.startswith("#"):
                    print(raw)
                    continue

                parts = raw.split(",")
                if len(parts) < 4:
                    continue
                try:
                    pkt = int(parts[0])
                    if pkt == 1:
                        state["gx"], state["gy"], state["gz"] = map(float, parts[1:4])
                    elif pkt == 2:
                        state["ax"], state["ay"], state["az"] = map(float, parts[1:4])
                    elif pkt == 4:
                        state["roll"], state["pitch"], state["yaw"] = map(float, parts[1:4])
                    elif pkt == 5 and len(parts) >= 6:
                        state["m1"], state["m2"], state["m3"], state["m4"] = map(int, parts[1:5])
                        state["throttle"] = float(parts[5])
                        t_ms = int((time.monotonic() - start) * 1000)
                        writer.writerow([
                            t_ms, state["mode"],
                            state["gx"], state["gy"], state["gz"],
                            state["ax"], state["ay"], state["az"],
                            state["roll"], state["pitch"], state["yaw"],
                            state["m1"], state["m2"], state["m3"], state["m4"], state["throttle"],
                        ])
                        rows += 1
                    elif pkt == 6 and len(parts) >= 2:
                        state["mode"] = int(parts[1])
                except ValueError:
                    continue
        finally:
            send_cmd(ser, "STOP")

    print(f"記録完了: {rows} 行 -> {out_path}")


def cmd_apply(args: argparse.Namespace) -> None:
    commands: list[str] = []
    if args.motors:
        data = json.loads(args.motors.read_text(encoding="utf-8"))
        commands.extend(data.get("rp2040_commands", []))
    if args.params:
        data = json.loads(args.params.read_text(encoding="utf-8"))
        commands.extend(data.get("rp2040_commands", []))

    if not commands:
        raise ValueError("送信するコマンドがありません。--motors または --params を指定してください。")

    with serial.Serial(args.port, args.baud, timeout=0.5) as ser:
        time.sleep(0.5)
        send_cmd(ser, "STOP")
        time.sleep(0.1)
        for cmd in commands:
            print(f"[SEND] {cmd}")
            send_cmd(ser, cmd)
            time.sleep(0.08)
        send_cmd(ser, "GET_PARAMS")
        deadline = time.monotonic() + 1.0
        while time.monotonic() < deadline:
            line = ser.readline().decode("utf-8", errors="replace").strip()
            if line.startswith("#") or line.startswith("7,") or line.startswith("8,"):
                print(f"[RECV] {line}")


def main() -> None:
    parser = argparse.ArgumentParser(description="RP2040 シリアル連携 CLI")
    sub = parser.add_subparsers(dest="subcmd", required=True)

    p_rec = sub.add_parser("record", help="テレメトリログを記録")
    p_rec.add_argument("--port", required=True)
    p_rec.add_argument("--baud", type=int, default=115200)
    p_rec.add_argument("--duration", type=float, default=15.0)
    p_rec.add_argument("--cal-static", action="store_true", help="開始時に Step 1 静止校正を実行")
    p_rec.add_argument("--cal-motor", type=int, default=None, help="開始時に Step 2 モーター同定を指定 PWM で実行")
    p_rec.add_argument("--out", type=Path, default=None)
    p_rec.set_defaults(func=cmd_record)

    p_app = sub.add_parser("apply", help="同定・学習済みパラメータを RP2040 へ送信")
    p_app.add_argument("--port", required=True)
    p_app.add_argument("--baud", type=int, default=115200)
    p_app.add_argument("--motors", type=Path, default=None, help="identified_motors.json")
    p_app.add_argument("--params", type=Path, default=None, help="learned_params.json")
    p_app.set_defaults(func=cmd_apply)

    args = parser.parse_args()
    args.func(args)


if __name__ == "__main__":
    main()
