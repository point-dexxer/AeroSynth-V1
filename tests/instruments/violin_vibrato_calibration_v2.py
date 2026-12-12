"""
Gesture Music Controller — Violin Vibrato Calibration v2
========================================================

This version does NOT require the CSV header. Some ESP32 sketches print
the header only once at boot, before this script opens Bluetooth COM11.

It detects the first valid 9-column numeric sensor row instead.
"""

import json
import time
from datetime import datetime, timezone
from pathlib import Path

import serial

PORT = "COM11"
BAUD = 115200
OUTPUT_FILE = Path(__file__).with_name("violin_vibrato_calibration_v1.json")

PHASES = [
    ("REST", 3.0, "Hold your usual violin position still. Do not bow."),
    ("STEADY_BOW", 6.0, "Bow steadily on the same string. Do NOT add vibrato."),
    ("BOW_WITH_VIBRATO", 8.0, "Keep bowing the same string and add a small, comfortable wrist oscillation."),
]

def parse_sample(line):
    parts = line.strip().split(",")
    if len(parts) != 9:
        return None
    try:
        v = [float(x) for x in parts]
    except ValueError:
        return None
    return {
        "t_ms": int(v[0]),
        "ax": v[1], "ay": v[2], "az": v[3],
        "gx": v[4], "gy": v[5], "gz": v[6],
        "pad_mask": int(v[7]),
        "button": int(v[8]),
    }

def wait_for_enter(message):
    input("\n" + message + "\nPress ENTER when ready...")

def read_valid_sample(ser, timeout_s):
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        raw = ser.readline().decode("utf-8", errors="ignore").strip()
        sample = parse_sample(raw)
        if sample is not None:
            return sample
    return None

def main():
    print("=" * 66)
    print("VIOLIN VIBRATO CALIBRATION v2")
    print("=" * 66)
    print(f"\nOpening {PORT} at {BAUD} baud...")
    print("Close the working violin controller and Arduino Serial Monitor first.")

    try:
        ser = serial.Serial(PORT, BAUD, timeout=0.25)
    except Exception as exc:
        print(f"\nCould not open {PORT}: {exc}")
        print("Check that COM11 is the ESP32 Bluetooth incoming port and is not in use.")
        input("\nPress ENTER to exit...")
        return

    time.sleep(1.5)
    ser.reset_input_buffer()

    print("\nLooking for live 9-column sensor data (CSV header not required)...")
    first = read_valid_sample(ser, 12.0)
    if first is None:
        ser.close()
        print("\nNo valid sensor rows received on COM11.")
        print("This is different from a missing header: the script did not receive")
        print("any line containing exactly 9 comma-separated numeric values.")
        print("Check the ESP32 is powered, Bluetooth is connected, and COM11 is correct.")
        input("\nPress ENTER to exit...")
        return

    print("Sensor data detected!")
    print("Keep the controller at ONE string position for the entire test.")
    print("Use a small, comfortable wrist movement; do not force or exaggerate it.")
    wait_for_enter("Settle into your normal playing posture.")

    all_samples = []
    first["phase"] = "REST"
    # The first sample is only a connection check; do not include it in calibration.
    for phase, duration, instruction in PHASES:
        wait_for_enter(f"NEXT PHASE: {phase}\n{instruction}")
        print(f"\nRecording {phase} for {duration:.0f} seconds...")
        phase_samples = []
        start = time.monotonic()
        while time.monotonic() - start < duration:
            raw = ser.readline().decode("utf-8", errors="ignore")
            sample = parse_sample(raw)
            if sample is not None:
                sample["phase"] = phase
                phase_samples.append(sample)
                all_samples.append(sample)
        print(f"Captured {len(phase_samples)} samples.")

    ser.close()

    payload = {
        "format": "gesture_music_controller_violin_vibrato_calibration_v1",
        "created_at": datetime.now(timezone.utc).isoformat(),
        "serial_port": PORT,
        "baud": BAUD,
        "axis_mapping_applied": False,
        "instructions": "Same string position throughout: rest, steady bow without vibrato, then bow with small wrist vibrato.",
        "sample_count": len(all_samples),
        "phases": {
            phase: sum(1 for s in all_samples if s["phase"] == phase)
            for phase, _, _ in PHASES
        },
        "samples": all_samples,
    }

    OUTPUT_FILE.write_text(json.dumps(payload, indent=2), encoding="utf-8")
    print("\n" + "=" * 66)
    print("CALIBRATION COMPLETE")
    print("=" * 66)
    print(f"Total samples: {len(all_samples)}")
    print(f"Saved: {OUTPUT_FILE}")
    print("\nUpload violin_vibrato_calibration_v1.json here for analysis.")
    input("\nPress ENTER to exit...")

if __name__ == "__main__":
    main()
