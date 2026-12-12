"""
Gesture Music Controller — Violin Bow Calibration v1
---------------------------------------------------
Records raw ESP32 sensor samples while the user:
  1) holds the controller still at STRING 3 (middle position),
  2) performs deliberate back-and-forth bowing strokes,
  3) holds still again.

This is a measurement tool only. It does not play notes or apply thresholds.
It saves the full time series to violin_bow_calibration_v1.json.
"""

import argparse
import json
import math
import threading
import time
from datetime import datetime
from pathlib import Path

import serial

BAUD_DEFAULT = 115200
stop_event = threading.Event()
lock = threading.Lock()
samples = []
reader_error = None


def parse_line(line):
    line = line.strip()
    if not line or line.startswith("#"):
        return None
    p = [x.strip() for x in line.split(",")]
    if len(p) < 9:
        return None
    try:
        v = [float(x) for x in p[:9]]
    except ValueError:
        return None
    return {
        "t_ms": int(v[0]),
        "ax": v[1], "ay": v[2], "az": v[3],
        "gx": v[4], "gy": v[5], "gz": v[6],
        "pad_mask": int(v[7]), "button": int(v[8])
    }


def reader(ser):
    global reader_error
    while not stop_event.is_set():
        try:
            raw = ser.readline()
            if not raw:
                continue
            s = parse_line(raw.decode("utf-8", errors="ignore"))
            if s:
                with lock:
                    samples.append(s)
                    if len(samples) > 10000:
                        del samples[:2000]
        except (serial.SerialException, OSError) as exc:
            reader_error = str(exc)
            stop_event.set()
            break


def wait_for_samples(timeout=10):
    start = time.time()
    while time.time() - start < timeout and not stop_event.is_set():
        with lock:
            if samples:
                return True
        time.sleep(0.05)
    return False


def capture_phase(name, seconds, instruction):
    print("\n" + instruction)
    input("Press ENTER when ready...")
    print(f"Recording {name} for {seconds} seconds...")
    with lock:
        start = len(samples)
    time.sleep(seconds)
    with lock:
        result = list(samples[start:])
    print(f"Captured {len(result)} samples.")
    return result


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="COM11")
    ap.add_argument("--baud", type=int, default=BAUD_DEFAULT)
    args = ap.parse_args()

    print("=" * 64)
    print("GESTURE MUSIC CONTROLLER — VIOLIN BOW CALIBRATION v1")
    print("=" * 64)
    print(f"Connecting to {args.port}...")
    try:
        ser = serial.Serial(args.port, args.baud, timeout=0.15)
    except Exception as exc:
        print(f"Could not open port: {exc}")
        print("Close Serial Monitor / other programs using this port.")
        return 1

    try:
        ser.reset_input_buffer()
        th = threading.Thread(target=reader, args=(ser,), daemon=True)
        th.start()
        print("Connected. Waiting for sensor data...")
        if not wait_for_samples():
            print("No valid sensor data received.", reader_error or "")
            return 1

        print("\nIMPORTANT:")
        print("- Keep the controller in the same mounting/orientation as before.")
        print("- Select/hold the middle string posture (STRING 3) for all phases.")
        print("- Do not change the string angle while bowing.")
        print("- Bow naturally but deliberately; do not exaggerate or force movement.")
        print("- Keep the movement in your intended bowing plane.")

        rest_before = capture_phase(
            "REST_BEFORE", 3.0,
            "PHASE 1 — REST: Hold STRING 3 still, with no bowing."
        )
        bowing = capture_phase(
            "BOWING", 10.0,
            "PHASE 2 — BOWING: Perform about 8–12 comfortable back-and-forth bow strokes."
        )
        rest_after = capture_phase(
            "REST_AFTER", 3.0,
            "PHASE 3 — REST AFTER: Stop bowing and hold STRING 3 still."
        )

        payload = {
            "format": "gesture_music_controller_violin_bow_calibration_v1",
            "created_at": datetime.now().isoformat(timespec="seconds"),
            "serial_port": args.port,
            "baud_rate": args.baud,
            "string_position_held": "STRING 3 — middle",
            "axis_mapping_applied": False,
            "phases": {
                "rest_before": rest_before,
                "bowing": bowing,
                "rest_after": rest_after
            },
            "notes": "Raw 9-column ESP32 sensor stream; no thresholds or axis remapping applied."
        }

        out = Path(__file__).with_name("violin_bow_calibration_v1.json")
        out.write_text(json.dumps(payload, indent=2), encoding="utf-8")
        print("\nBow calibration recording complete.")
        print(f"Saved: {out}")
        print("Upload violin_bow_calibration_v1.json here.")
        return 0
    finally:
        stop_event.set()
        try:
            ser.close()
        except Exception:
            pass


if __name__ == "__main__":
    raise SystemExit(main())
