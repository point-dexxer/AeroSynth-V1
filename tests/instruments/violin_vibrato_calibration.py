"""
Gesture Music Controller — Violin Vibrato Calibration
=====================================================

Purpose:
  Collect sensor data to identify a vibrato movement that is distinct from:
    - roll-based string selection
    - gyro-X-based bow detection / bow-speed control

Instructions:
  1. Close the working violin controller and Arduino Serial Monitor.
  2. Keep the ESP32 connected over Bluetooth on COM11.
  3. Run this script while holding the controller in your normal violin posture.
  4. Keep the same string position throughout the recording.
  5. Follow the prompts:
       REST:             hold still, no bowing
       STEADY BOW:       bow normally, without intentional vibrato
       BOW + VIBRATO:    keep bowing and add a small, comfortable wrist oscillation
  6. The script saves a JSON file beside this script.

No controller settings or firmware are changed.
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
    ("REST", 3.0, "Hold your usual violin position completely still. Do not bow."),
    ("STEADY_BOW", 6.0, "Bow steadily on the same string. Do NOT add vibrato."),
    ("BOW_WITH_VIBRATO", 8.0, "Keep bowing the same string and add a small, comfortable wrist oscillation."),
]

def parse_sample(line):
    parts = line.strip().split(",")
    if len(parts) != 9:
        return None
    try:
        values = [float(x) for x in parts]
    except ValueError:
        return None
    return {
        "t_ms": int(values[0]),
        "ax": values[1], "ay": values[2], "az": values[3],
        "gx": values[4], "gy": values[5], "gz": values[6],
        "pad_mask": int(values[7]),
        "button": int(values[8]),
    }

def wait_for_enter(message):
    input("\n" + message + "\nPress ENTER when ready...")

def main():
    print("=" * 66)
    print("VIOLIN VIBRATO CALIBRATION")
    print("=" * 66)
    print(f"\nConnecting to {PORT} at {BAUD} baud...")
    print("Make sure the working violin controller and Serial Monitor are CLOSED.")

    try:
        ser = serial.Serial(PORT, BAUD, timeout=0.15)
    except Exception as exc:
        print(f"\nCould not open {PORT}: {exc}")
        print("Close other programs using COM11, then run this script again.")
        input("\nPress ENTER to exit...")
        return

    time.sleep(2.0)
    ser.reset_input_buffer()

    # Wait for the ESP32's CSV data header so startup text is ignored.
    print("Waiting for ESP32 sensor data...")
    header_seen = False
    deadline = time.time() + 10
    while time.time() < deadline:
        raw = ser.readline().decode("utf-8", errors="ignore").strip()
        if raw.startswith("t_ms,"):
            header_seen = True
            break
    if not header_seen:
        print("No CSV header detected. Check that the ESP32 is streaming the expected 9-column data.")
        ser.close()
        input("\nPress ENTER to exit...")
        return

    print("\nConnection ready.")
    print("IMPORTANT: Keep the controller at ONE string position for the entire test.")
    print("Use a gentle, repeatable motion; do not force or exaggerate your wrist movement.")

    wait_for_enter("First, settle into your normal playing posture.")

    all_samples = []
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
        "instructions": "Same string position throughout. Phases: rest, steady bow without vibrato, then bow with small wrist vibrato.",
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
    print(f"Saved file: {OUTPUT_FILE}")
    print("\nSend me the generated JSON file. I'll analyse which sensor axis")
    print("captures vibrato without disturbing string selection or bow dynamics.")
    input("\nPress ENTER to exit...")

if __name__ == "__main__":
    main()
