"""Cross-platform serial CSV telemetry logger & interactive CLI forwarder.

Usage (Windows PowerShell):
    .venv\\Scripts\\python.exe firmware/tools/log_capture.py --port COM3 --out-dir logs/bench_tests --label bench_check

Features:
  - Writes exact CSV header to timestamped file in --out-dir.
  - Prints `#` comment / diagnostic lines from ESP32 directly to stdout.
  - Forwards typed keyboard commands (m0, m1 <V>, m2, m3, m4, j <V>, o0, o1, z, zd, r, s, d)
    to the ESP32 while logging without dropping telemetry rows.
  - Sends emergency stop (`s`) on clean exit or Ctrl+C (unless --no-stop-on-exit is passed).
"""

from __future__ import annotations

import argparse
import datetime
import sys
import threading
import time
from pathlib import Path

import serial

CSV_HEADER = "t_ms,mode,x,xd,theta,thetad,x_hat,xd_hat,th_hat,thd_hat,u_cmd,u_sat,lim_l,lim_r,overrun"
EXPECTED_COLS = len(CSV_HEADER.split(","))


def reader_loop(
    ser: serial.Serial,
    csv_file,
    stop_event: threading.Event,
    row_counter: list[int],
) -> None:
    """Background thread: read lines from ESP32, route `#` to stdout and CSV rows to file."""
    flush_every = 50
    while not stop_event.is_set():
        try:
            raw = ser.readline()
        except serial.SerialException as exc:
            print(f"\n[log_capture] Serial error: {exc}", file=sys.stderr, flush=True)
            stop_event.set()
            break

        if not raw:
            continue

        line = raw.decode("utf-8", errors="replace").strip()
        if not line:
            continue

        if line.startswith("#"):
            print(line, flush=True)
        elif line == CSV_HEADER:
            # Header already written at file creation; skip duplicate
            continue
        else:
            parts = line.split(",")
            if len(parts) == EXPECTED_COLS:
                csv_file.write(line + "\n")
                row_counter[0] += 1
                if row_counter[0] % flush_every == 0:
                    csv_file.flush()
            else:
                # Unexpected partial/boot garbage line — show on stdout without corrupting CSV
                print(f"# [RAW] {line}", flush=True)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Capture 200 Hz CSV telemetry from ESP32 inverted pendulum firmware."
    )
    parser.add_argument("--port", required=True, help="Serial port (e.g., COM3 or /dev/ttyUSB0)")
    parser.add_argument("--baud", type=int, default=460800, help="Baud rate (default: 460800)")
    parser.add_argument(
        "--out-dir",
        default="logs/bench_tests",
        help="Output directory for timestamped CSV log (default: logs/bench_tests)",
    )
    parser.add_argument(
        "--label",
        default="run",
        help="Short descriptive label appended to filename (default: run)",
    )
    parser.add_argument(
        "--no-stop-on-exit",
        action="store_true",
        help="Do not automatically send `s` (STOP) command when exiting.",
    )
    return parser.parse_args()


def main() -> int:
    args = parse_args()

    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    ts = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    safe_label = "".join(c if (c.isalnum() or c in "-_") else "_" for c in args.label)
    out_path = out_dir / f"{ts}_{safe_label}.csv"

    print(f"[log_capture] Opening {args.port} @ {args.baud} baud -> {out_path}", flush=True)
    print(
        "[log_capture] Type ESP32 commands (m0, m1 <V>, m2, m3, m4, j <V>, o0, o1, z, zd, r, s, d) "
        "or 'quit' / Ctrl+C to exit.",
        flush=True,
    )

    stop_event = threading.Event()
    row_counter = [0]

    try:
        ser = serial.Serial(port=args.port, baudrate=args.baud, timeout=0.2)
    except serial.SerialException as exc:
        print(f"[log_capture] Failed to open serial port {args.port}: {exc}", file=sys.stderr)
        return 1

    with ser, out_path.open("w", encoding="utf-8", newline="\n") as csv_file:
        csv_file.write(CSV_HEADER + "\n")
        csv_file.flush()

        reader = threading.Thread(
            target=reader_loop,
            args=(ser, csv_file, stop_event, row_counter),
            daemon=True,
        )
        reader.start()

        try:
            while not stop_event.is_set():
                try:
                    cmd = input()
                except EOFError:
                    break

                stripped = cmd.strip()
                if stripped.lower() in ("quit", "exit"):
                    break
                if stripped:
                    ser.write((stripped + "\n").encode("utf-8"))
                    ser.flush()
        except KeyboardInterrupt:
            print("\n[log_capture] Interrupted by user.", flush=True)
        finally:
            if not args.no_stop_on_exit and ser.is_open:
                try:
                    ser.write(b"s\n")
                    ser.flush()
                    time.sleep(0.05)
                except serial.SerialException:
                    pass
            stop_event.set()
            reader.join(timeout=1.0)
            csv_file.flush()

    print(f"[log_capture] Closed cleanly. Saved {row_counter[0]} telemetry rows to {out_path}", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
