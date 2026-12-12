"""
Gesture Music Controller — Violin Calibration v1
------------------------------------------------
Purpose:
  * Connect to the ESP32 CSV stream (USB or Bluetooth COM port).
  * Capture five stable tilt positions for the five violin strings.
  * Capture a neutral/rest position.
  * Save averaged raw accelerometer and gyroscope readings to JSON.

This is a measurement/calibration utility only:
  * It does NOT play notes.
  * It does NOT change ESP32 firmware.
  * It does NOT assume a particular sensor-axis mapping.

Expected ESP32 CSV:
  t_ms,ax,ay,az,gx,gy,gz,pad_mask,button

Close Arduino Serial Monitor and any other program using the COM port first.
"""

import argparse
import csv
import json
import math
import statistics
import sys
import threading
import time
from datetime import datetime
from pathlib import Path

import serial


BAUD_RATE = 115200
CAPTURE_SECONDS = 2.0
MIN_SAMPLES = 40

latest_lock = threading.Lock()
latest_sample = None
samples_buffer = []
samples_lock = threading.Lock()
stop_event = threading.Event()
reader_error = None


def parse_sensor_line(line):
    line = line.strip()
    if not line or line.startswith("#"):
        return None

    parts = [p.strip() for p in line.split(",")]
    if len(parts) < 9:
        return None

    try:
        values = [float(x) for x in parts[:9]]
    except ValueError:
        return None

    t_ms, ax, ay, az, gx, gy, gz, pad_mask, button = values
    return {
        "t_ms": int(t_ms),
        "accel_m_s2": [ax, ay, az],
        "gyro_rad_s": [gx, gy, gz],
        "pad_mask": int(pad_mask),
        "button": int(button),
    }


def serial_reader(ser):
    global latest_sample, reader_error
    while not stop_event.is_set():
        try:
            raw = ser.readline()
            if not raw:
                continue
            sample = parse_sensor_line(raw.decode("utf-8", errors="ignore"))
            if sample is None:
                continue
            with latest_lock:
                latest_sample = sample
            with samples_lock:
                samples_buffer.append(sample)
                # Keep memory bounded.
                if len(samples_buffer) > 3000:
                    del samples_buffer[:1000]
        except (serial.SerialException, OSError) as exc:
            reader_error = str(exc)
            stop_event.set()
            break


def wait_for_data(timeout=10):
    start = time.time()
    while time.time() - start < timeout and not stop_event.is_set():
        with latest_lock:
            if latest_sample is not None:
                return True
        time.sleep(0.05)
    return False


def capture_position(label):
    print()
    input(f"Hold position '{label}' steadily, then press ENTER to capture...")
    print(f"Capturing for {CAPTURE_SECONDS:.1f} seconds. Keep the controller still.")

    with samples_lock:
        start_index = len(samples_buffer)

    time.sleep(CAPTURE_SECONDS)

    with samples_lock:
        captured = list(samples_buffer[start_index:])

    if len(captured) < MIN_SAMPLES:
        print(f"Not enough readings ({len(captured)}). Please retry this position.")
        return None

    accel_axes = list(zip(*(s["accel_m_s2"] for s in captured)))
    gyro_axes = list(zip(*(s["gyro_rad_s"] for s in captured)))

    accel_mean = [statistics.mean(axis) for axis in accel_axes]
    gyro_mean = [statistics.mean(axis) for axis in gyro_axes]
    accel_std = [statistics.pstdev(axis) for axis in accel_axes]
    gyro_std = [statistics.pstdev(axis) for axis in gyro_axes]

    accel_norm = math.sqrt(sum(v * v for v in accel_mean))

    return {
        "label": label,
        "sample_count": len(captured),
        "accel_mean_m_s2": accel_mean,
        "accel_std_m_s2": accel_std,
        "gyro_mean_rad_s": gyro_mean,
        "gyro_std_rad_s": gyro_std,
        "accel_magnitude_m_s2": accel_norm,
        "captured_at": datetime.now().isoformat(timespec="seconds"),
    }


def print_capture(result):
    print(f"\nCaptured {result['label']} ({result['sample_count']} samples)")
    print("  Accel mean (m/s²):  " + ", ".join(f"{v:+.3f}" for v in result["accel_mean_m_s2"]))
    print("  Gyro mean (rad/s):  " + ", ".join(f"{v:+.4f}" for v in result["gyro_mean_rad_s"]))
    print(f"  Accel magnitude:    {result['accel_magnitude_m_s2']:.3f} m/s²")


def main():
    parser = argparse.ArgumentParser(description="Capture five violin string tilt positions.")
    parser.add_argument("--port", default="COM11", help="ESP32 serial port (default: COM11)")
    parser.add_argument("--baud", type=int, default=BAUD_RATE)
    args = parser.parse_args()

    print("=" * 66)
    print("GESTURE MUSIC CONTROLLER — VIOLIN CALIBRATION v1")
    print("=" * 66)
    print(f"Connecting to ESP32 on {args.port} at {args.baud} baud...")

    try:
        ser = serial.Serial(args.port, args.baud, timeout=0.15)
    except Exception as exc:
        print(f"\nCould not open {args.port}: {exc}")
        print("Close Arduino Serial Monitor and any other program using this port.")
        return 1

    try:
        ser.reset_input_buffer()
        thread = threading.Thread(target=serial_reader, args=(ser,), daemon=True)
        thread.start()

        print("Connected. Waiting for valid 9-column sensor data...")
        if not wait_for_data():
            print("No valid sensor rows received.")
            if reader_error:
                print("Serial error:", reader_error)
            return 1

        print("\nConnection and CSV parsing are working.")
        print("This utility only records measurements; it will not make any sound.")
        print("\nCalibration order:")
        print("  REST  = comfortable neutral/resting hand position")
        print("  S1-S5 = five distinct tilt positions, in order from one end to the other")
        print("\nIMPORTANT:")
        print("  * Use the SAME tilt axis/plane for all five string positions.")
        print("  * Move gradually between positions; hold each one steady.")
        print("  * Do not bow during these captures.")
        print("  * Keep the controller in the same physical mounting/orientation.")

        captures = []
        labels = [
            ("REST", "REST / neutral"),
            ("STRING_1", "STRING 1 — first end of the tilt range"),
            ("STRING_2", "STRING 2"),
            ("STRING_3", "STRING 3 — middle position"),
            ("STRING_4", "STRING 4"),
            ("STRING_5", "STRING 5 — opposite end of the tilt range"),
        ]

        for key, description in labels:
            while True:
                result = capture_position(description)
                if result is not None:
                    captures.append(result)
                    print_capture(result)
                    break
                print("Let's retry that capture.")

        output = {
            "format": "gesture_music_controller_violin_calibration_v1",
            "created_at": datetime.now().isoformat(timespec="seconds"),
            "serial_port": args.port,
            "baud_rate": args.baud,
            "capture_duration_seconds": CAPTURE_SECONDS,
            "axis_mapping_applied": False,
            "positions": {item["label"]: item for item in captures},
        }

        out_path = Path(__file__).with_name("violin_calibration_v1.json")
        out_path.write_text(json.dumps(output, indent=2), encoding="utf-8")

        print("\n" + "=" * 66)
        print("CALIBRATION CAPTURE COMPLETE")
        print("=" * 66)
        print(f"Saved measurements to:\n{out_path}")
        print("\nPlease send me the generated violin_calibration_v1.json file.")
        print("We'll use the measured values to build the five-position selector.")
        print("No arbitrary angle thresholds have been applied.")
        return 0

    finally:
        stop_event.set()
        try:
            ser.close()
        except Exception:
            pass


if __name__ == "__main__":
    raise SystemExit(main())
