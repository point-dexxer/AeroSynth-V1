"""
VEENA ROTATION MAPPING RECORDER
--------------------------------
Records the three relative rotation angles (roll, pitch, yaw) using the
same Madgwick filter and sensor-to-model remap as AeroSynth V1.

It does NOT play notes or assume which axis selects Veena strings.
The goal is to discover which rotational movement gives four clearly
separated, repeatable string-selection positions.

Stages:
  1. NEUTRAL       - hold the shared no-instrument neutral pose still
  2. VEENA_POSE    - hold the intended Veena playing posture still
  3. STRING_SWEEP  - slowly move through the full range you might use
                     to select the four main strings, then return
  4. OCTAVE_LOW    - hold the lower octave-selection position
  5. OCTAVE_HIGH   - hold the higher octave-selection position
  6. FREE_TEST     - explore any other useful movements

Each stage records for 5 seconds (editable below), with live angle display.
A CSV file is saved with every valid sample.
"""

import csv
import math
import time
from datetime import datetime
from pathlib import Path

import numpy as np
import serial
from ahrs.filters import Madgwick

# ------------------------- SETTINGS -------------------------
PORT = "COM11"
BAUD_RATE = 115200

RECORD_SECONDS = 5.0
BIAS_CALIBRATION_SECONDS = 25.0
MIN_CALIBRATION_SAMPLES = 500

MADGWICK_BETA = 0.075
FILTER_NOMINAL_FREQUENCY = 100.0

# Same sensor-to-model remap used by the proven AeroSynth V1 / v5 viewer.
SENSOR_TO_MODEL = np.array([
    [0.0,  0.0, 1.0],
    [0.0, -1.0, 0.0],
    [1.0,  0.0, 0.0],
], dtype=float)

OUTPUT_FILE = f"Veena_Rotation_Map_{datetime.now():%Y%m%d_%H%M%S}.csv"

STAGES = [
    ("NEUTRAL", "Hold the shared no-instrument neutral position completely still."),
    ("VEENA_POSE", "Move into the Veena playing posture (roll around -130 to -140 deg) and hold still."),
    ("STRING_SWEEP", "Slowly explore the full movement range you could use to select the FOUR Veena strings. Repeat smoothly."),
    ("OCTAVE_LOW", "Hold the pitch position you think should represent the LOWER octave."),
    ("OCTAVE_HIGH", "Move to and hold the pitch position you think should represent the HIGHER octave."),
    ("FREE_TEST", "Explore any other possible string-selection movement, then return to Veena posture."),
]


def q_normalize(q):
    q = np.asarray(q, dtype=float)
    n = float(np.linalg.norm(q))
    return q / n if n > 1e-12 else np.array([1.0, 0.0, 0.0, 0.0])


def q_conjugate(q):
    w, x, y, z = q
    return np.array([w, -x, -y, -z], dtype=float)


def q_multiply(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return np.array([
        w1*w2 - x1*x2 - y1*y2 - z1*z2,
        w1*x2 + x1*w2 + y1*z2 - z1*y2,
        w1*y2 - x1*z2 + y1*w2 + z1*x2,
        w1*z2 + x1*y2 - y1*x2 + z1*w2,
    ], dtype=float)


def q_to_matrix(q):
    w, x, y, z = q_normalize(q)
    return np.array([
        [1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
        [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
        [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)],
    ], dtype=float)


def matrix_to_quaternion(m):
    m = np.asarray(m, dtype=float)
    tr = float(np.trace(m))
    if tr > 0.0:
        s = math.sqrt(tr + 1.0) * 2.0
        q = [0.25*s, (m[2,1]-m[1,2])/s,
             (m[0,2]-m[2,0])/s, (m[1,0]-m[0,1])/s]
    elif m[0,0] > m[1,1] and m[0,0] > m[2,2]:
        s = math.sqrt(1.0+m[0,0]-m[1,1]-m[2,2]) * 2.0
        q = [(m[2,1]-m[1,2])/s, 0.25*s,
             (m[0,1]+m[1,0])/s, (m[0,2]+m[2,0])/s]
    elif m[1,1] > m[2,2]:
        s = math.sqrt(1.0+m[1,1]-m[0,0]-m[2,2]) * 2.0
        q = [(m[0,2]-m[2,0])/s, (m[0,1]+m[1,0])/s,
             0.25*s, (m[1,2]+m[2,1])/s]
    else:
        s = math.sqrt(1.0+m[2,2]-m[0,0]-m[1,1]) * 2.0
        q = [(m[1,0]-m[0,1])/s, (m[0,2]+m[2,0])/s,
             (m[1,2]+m[2,1])/s, 0.25*s]
    return q_normalize(q)


def q_to_euler(q):
    w, x, y, z = q_normalize(q)
    roll = math.atan2(2*(w*x+y*z), 1-2*(x*x+y*y))
    sinp = max(-1.0, min(1.0, 2*(w*y-z*x)))
    pitch = math.asin(sinp)
    yaw = math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))
    return np.degrees([roll, pitch, yaw])


def initialize_quaternion_from_accel(acc):
    ax, ay, az = [float(v) for v in acc]
    roll0 = math.atan2(ay, az)
    pitch0 = math.atan2(-ax, math.sqrt(ay*ay + az*az))
    cr, sr = math.cos(roll0/2), math.sin(roll0/2)
    cp, sp = math.cos(pitch0/2), math.sin(pitch0/2)
    return q_normalize(np.array([cr*cp, sr*cp, cr*sp, -sr*sp], dtype=float))


def parse_line(raw):
    try:
        parts = raw.decode("ascii", errors="ignore").strip().split(",")
        if len(parts) != 9:
            return None
        v = [float(x) for x in parts]
        if not all(math.isfinite(x) for x in v):
            return None
        return {
            "t_ms": v[0],
            "acc": np.array(v[1:4], dtype=float),
            "gyro": np.array(v[4:7], dtype=float),
        }
    except (ValueError, IndexError):
        return None


def angle_summary(rows, index):
    values = [r[index] for r in rows]
    if not values:
        return "no data"
    # For a short stage, ordinary min/max is useful to see the explored range.
    return f"min {min(values):+7.1f}  max {max(values):+7.1f}  mean {sum(values)/len(values):+7.1f}"


def main():
    ser = None
    print("\n========== VEENA ROTATION MAPPING RECORDER ==========")
    print(f"Bluetooth serial: {PORT} @ {BAUD_RATE}")
    print(f"Each stage: {RECORD_SECONDS:.0f} seconds")
    print("Measures relative ROLL, PITCH and YAW using AeroSynth's orientation pipeline.")
    print("No audio is played and no string-selection axis is assumed.")
    print("Close Arduino Serial Monitor and any other app using COM11.\n")

    try:
        ser = serial.Serial(PORT, BAUD_RATE, timeout=0.15)
        time.sleep(1.0)
        ser.reset_input_buffer()

        print(f"Gyro-bias calibration: {BIAS_CALIBRATION_SECONDS:.0f} seconds.")
        print("Keep the controller still in the shared NO-INSTRUMENT neutral pose.")
        gyro_samples = []
        first = None
        start = time.monotonic()
        while time.monotonic() - start < BIAS_CALIBRATION_SECONDS:
            s = parse_line(ser.readline())
            if s is None:
                continue
            first = s
            gyro_samples.append(s["gyro"])

        if len(gyro_samples) < MIN_CALIBRATION_SAMPLES or first is None:
            raise RuntimeError(
                f"Not enough calibration samples ({len(gyro_samples)}). "
                "Check COM11 and the ESP32 CSV stream."
            )

        gyro_bias = np.mean(np.asarray(gyro_samples), axis=0)
        print(f"Calibration complete: {len(gyro_samples)} samples.")
        print("Move to each prompted position only when its recording begins.\n")

        # Start attitude estimation from a fresh sensor sample after calibration.
        sample = None
        while sample is None:
            sample = parse_line(ser.readline())

        filt = Madgwick(frequency=FILTER_NOMINAL_FREQUENCY, beta=MADGWICK_BETA)
        q = initialize_quaternion_from_accel(sample["acc"])
        q_zero = q.copy()
        last_t = sample["t_ms"]

        all_rows = []
        for stage, instruction in STAGES:
            input(f"\n{stage}: {instruction}\nPress ENTER to record...")
            print(f"Recording {stage} for {RECORD_SECONDS:.0f}s. Move as instructed.")
            stage_rows = []
            start = time.monotonic()
            last_print = 0.0

            while time.monotonic() - start < RECORD_SECONDS:
                s = parse_line(ser.readline())
                if s is None:
                    continue

                dt = (s["t_ms"] - last_t) / 1000.0
                if dt < 0:
                    dt += 4294967.296
                last_t = s["t_ms"]

                corrected_gyro = s["gyro"] - gyro_bias
                if 0.001 <= dt <= 0.15:
                    try:
                        q = q_normalize(filt.updateIMU(
                            q, gyr=corrected_gyro, acc=s["acc"], dt=dt
                        ))
                    except Exception:
                        continue

                q_relative = q_multiply(q_conjugate(q_zero), q)
                sensor_matrix = q_to_matrix(q_relative)
                model_matrix = SENSOR_TO_MODEL @ sensor_matrix @ SENSOR_TO_MODEL.T
                relative_q = matrix_to_quaternion(model_matrix)
                roll, pitch, yaw = [float(x) for x in q_to_euler(relative_q)]

                elapsed = time.monotonic() - start
                row = {
                    "stage": stage,
                    "elapsed_s": elapsed,
                    "esp32_t_ms": s["t_ms"],
                    "roll_deg": roll,
                    "pitch_deg": pitch,
                    "yaw_deg": yaw,
                    "ax": s["acc"][0],
                    "ay": s["acc"][1],
                    "az": s["acc"][2],
                }
                stage_rows.append(row)
                all_rows.append(row)

                if time.monotonic() - last_print >= 0.20:
                    print(
                        f"\rROLL {roll:+7.1f}° | PITCH {pitch:+7.1f}° | "
                        f"YAW {yaw:+7.1f}°   ",
                        end="", flush=True
                    )
                    last_print = time.monotonic()

            print("\nStage summary:")
            print(f"  Roll :  {angle_summary(stage_rows, 'roll_deg')}")
            print(f"  Pitch:  {angle_summary(stage_rows, 'pitch_deg')}")
            print(f"  Yaw  :  {angle_summary(stage_rows, 'yaw_deg')}")
            print(f"  Samples: {len(stage_rows)}")
            print("")

        if all_rows:
            with open(OUTPUT_FILE, "w", newline="", encoding="utf-8") as f:
                writer = csv.DictWriter(f, fieldnames=list(all_rows[0].keys()))
                writer.writeheader()
                writer.writerows(all_rows)
            print(f"Saved {len(all_rows)} readings to:\n{Path(OUTPUT_FILE).resolve()}")
            print("Send me the CSV file; we can identify the best axis and four repeatable positions.")

    except KeyboardInterrupt:
        print("\nStopped by user.")
        if 'all_rows' in locals() and all_rows:
            with open(OUTPUT_FILE, "w", newline="", encoding="utf-8") as f:
                writer = csv.DictWriter(f, fieldnames=list(all_rows[0].keys()))
                writer.writeheader()
                writer.writerows(all_rows)
            print(f"Partial data saved to: {Path(OUTPUT_FILE).resolve()}")
    except Exception as exc:
        print(f"\nERROR: {exc}")
    finally:
        if ser is not None:
            ser.close()
        input("\nPress ENTER to close...")


if __name__ == "__main__":
    main()
