"""
AeroSynth Veena - Rotation & Position Test V2
---------------------------------------------
Diagnostic only: no audio, no MIDI, no changes to AeroSynth V1.

Why V2:
- Keeps the proven AeroSynth Madgwick + sensor-to-model orientation pipeline.
- Also records acceleration-derived tilt as an independent cross-check.
- Records raw acceleration and gyro so we can tell whether odd Euler values
  come from the sensor, movement, or Euler-angle wrapping.
- Records four string positions separately instead of relying on one sweep.
- Uses continuous/unwrapped angle columns to make +/-180 degree crossings clear.

Run: py Veena_Rotation_Test_V2.py
Close Arduino Serial Monitor and any other app using COM11 first.
"""

import csv
import math
import time
from datetime import datetime
from pathlib import Path

import numpy as np
import serial
from ahrs.filters import Madgwick

PORT = "COM11"
BAUD_RATE = 115200
BIAS_CALIBRATION_SECONDS = 25.0
MIN_CALIBRATION_SAMPLES = 500
CAPTURE_SECONDS = 4.0
MADGWICK_BETA = 0.075
FILTER_NOMINAL_FREQUENCY = 100.0

SENSOR_TO_MODEL = np.array([
    [0.0,  0.0, 1.0],
    [0.0, -1.0, 0.0],
    [1.0,  0.0, 0.0],
], dtype=float)

OUTPUT_FILE = f"Veena_Rotation_Test_V2_{datetime.now():%Y%m%d_%H%M%S}.csv"

# Each position is captured independently. Keep the controller mounted the
# same way throughout. The four string positions should be comfortable/repeatable.
STAGES = [
    ("VEENA_POSTURE", "Move into your normal Veena playing posture and hold completely still."),
    ("STRING_1_LOWER_SA", "Hold the hand/controller position you want for STRING 1 (Lower Sa)."),
    ("STRING_2_MIDDLE_PA", "Hold the position you want for STRING 2 (Middle Pa)."),
    ("STRING_3_MIDDLE_SA", "Hold the position you want for STRING 3 (Middle Sa)."),
    ("STRING_4_HIGHER_PA", "Hold the position you want for STRING 4 (Higher Pa)."),
    ("OCTAVE_LOW", "Return to normal Veena posture, then hold your intended LOW octave position."),
    ("OCTAVE_HIGH", "Change ONLY the octave-selection movement; hold the intended HIGH octave position."),
    ("RETURN_POSTURE", "Return to the normal Veena playing posture and hold still again."),
]

FIELDS = [
    "stage", "elapsed_s", "esp32_t_ms",
    "roll_deg", "pitch_deg", "yaw_deg",
    "roll_unwrapped_deg", "pitch_unwrapped_deg", "yaw_unwrapped_deg",
    "accel_tilt_roll_deg", "accel_tilt_pitch_deg",
    "raw_ax", "raw_ay", "raw_az",
    "model_ax", "model_ay", "model_az",
    "raw_gx", "raw_gy", "raw_gz",
    "corrected_gx", "corrected_gy", "corrected_gz",
    "pad_mask", "button"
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
    tr = float(np.trace(m))
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        q = [0.25*s, (m[2,1]-m[1,2])/s, (m[0,2]-m[2,0])/s, (m[1,0]-m[0,1])/s]
    elif m[0,0] > m[1,1] and m[0,0] > m[2,2]:
        s = math.sqrt(1+m[0,0]-m[1,1]-m[2,2]) * 2
        q = [(m[2,1]-m[1,2])/s, 0.25*s, (m[0,1]+m[1,0])/s, (m[0,2]+m[2,0])/s]
    elif m[1,1] > m[2,2]:
        s = math.sqrt(1+m[1,1]-m[0,0]-m[2,2]) * 2
        q = [(m[0,2]-m[2,0])/s, (m[0,1]+m[1,0])/s, 0.25*s, (m[1,2]+m[2,1])/s]
    else:
        s = math.sqrt(1+m[2,2]-m[0,0]-m[1,1]) * 2
        q = [(m[1,0]-m[0,1])/s, (m[0,2]+m[2,0])/s, (m[1,2]+m[2,1])/s, 0.25*s]
    return q_normalize(q)


def q_to_euler(q):
    w, x, y, z = q_normalize(q)
    roll = math.atan2(2*(w*x+y*z), 1-2*(x*x+y*y))
    sinp = max(-1.0, min(1.0, 2*(w*y-z*x)))
    pitch = math.asin(sinp)
    yaw = math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))
    return np.array([roll, pitch, yaw], dtype=float)


def accel_to_quaternion(acc):
    ax, ay, az = map(float, acc)
    r = math.atan2(ay, az)
    p = math.atan2(-ax, math.sqrt(ay*ay + az*az))
    cr, sr = math.cos(r/2), math.sin(r/2)
    cp, sp = math.cos(p/2), math.sin(p/2)
    return q_normalize([cr*cp, sr*cp, cr*sp, -sr*sp])


def parse_line(raw):
    try:
        p = raw.decode("ascii", errors="ignore").strip().split(",")
        if len(p) != 9:
            return None
        v = [float(x) for x in p]
        if not all(math.isfinite(x) for x in v):
            return None
        return {
            "t": v[0], "acc": np.array(v[1:4], dtype=float),
            "gyro": np.array(v[4:7], dtype=float),
            "pads": int(v[7]), "button": int(v[8])
        }
    except (ValueError, IndexError, OverflowError):
        return None


def save_rows(rows):
    if not rows:
        return
    with open(OUTPUT_FILE, "w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=FIELDS)
        writer.writeheader()
        writer.writerows(rows)
    print(f"\nSaved {len(rows)} samples:\n{Path(OUTPUT_FILE).resolve()}")


def main():
    ser = None
    rows = []
    print("\n========== AEROSYNTH VEENA ROTATION TEST V2 ==========")
    print(f"Bluetooth: {PORT} @ {BAUD_RATE}")
    print("No sound is played. This is a sensor diagnostic only.")
    print("\nSALVAGED REFERENCE:")
    print("- The previous FREE_TEST posture was stable near roll -145 degrees.")
    print("- The older instrument calibration showed violin posture roll near -147 degrees.")
    print("- The earlier VEENA_POSE capture was inconsistent, so V2 measures each position separately.")
    print("- Veena pluck detection remains on X acceleration; its tested strength thresholds are unchanged.")
    print("\nKeep the sensor mounted in the same place and orientation throughout.")
    print("Close Arduino Serial Monitor and any other program using COM11.\n")

    try:
        ser = serial.Serial(PORT, BAUD_RATE, timeout=0.2)
        time.sleep(1.0)
        ser.reset_input_buffer()

        print(f"1) Hold the shared NO-INSTRUMENT neutral pose for {BIAS_CALIBRATION_SECONDS:.0f}s.")
        gyro_samples = []
        start = time.monotonic()
        while time.monotonic() - start < BIAS_CALIBRATION_SECONDS:
            s = parse_line(ser.readline())
            if s is not None:
                gyro_samples.append(s["gyro"])

        if len(gyro_samples) < MIN_CALIBRATION_SAMPLES:
            raise RuntimeError(f"Only {len(gyro_samples)} calibration samples received.")
        gyro_bias = np.mean(gyro_samples, axis=0)
        print(f"Gyro bias captured from {len(gyro_samples)} samples: "
              f"{gyro_bias[0]:+.4f}, {gyro_bias[1]:+.4f}, {gyro_bias[2]:+.4f} rad/s")

        # Fresh neutral reference after bias calibration.
        neutral = None
        while neutral is None:
            neutral = parse_line(ser.readline())
        q = accel_to_quaternion(neutral["acc"])
        q_zero = q.copy()
        last_t = neutral["t"]

        filt = Madgwick(frequency=FILTER_NOMINAL_FREQUENCY, beta=MADGWICK_BETA)
        previous_euler = None
        unwrapped = np.zeros(3, dtype=float)

        print("\n2) For each prompt, press ENTER, move to that position, and hold it still.")
        print("   Each position records for 4 seconds. Do not sweep during these captures.")
        input("\nPress ENTER when ready to begin...")

        for stage, instruction in STAGES:
            input(f"\n{stage}: {instruction}\nPress ENTER when ready...")
            ser.reset_input_buffer()  # discard stale samples collected while the prompt was waiting
            print(f"Capturing {stage} for {CAPTURE_SECONDS:.0f}s...")
            stage_rows = []
            stage_angles = []
            stage_start = time.monotonic()
            last_display = 0.0

            while time.monotonic() - stage_start < CAPTURE_SECONDS:
                s = parse_line(ser.readline())
                if s is None:
                    continue

                dt = (s["t"] - last_t) / 1000.0
                if dt < 0:
                    dt += 4294967.296
                last_t = s["t"]
                corrected_gyro = s["gyro"] - gyro_bias

                if 0.001 <= dt <= 0.15:
                    q = q_normalize(filt.updateIMU(q, gyr=corrected_gyro, acc=s["acc"], dt=dt))

                q_rel = q_multiply(q_conjugate(q_zero), q)
                model_matrix = SENSOR_TO_MODEL @ q_to_matrix(q_rel) @ SENSOR_TO_MODEL.T
                euler = q_to_euler(matrix_to_quaternion(model_matrix))

                if previous_euler is None:
                    unwrapped = euler.copy()
                else:
                    delta = (euler - previous_euler + 180.0) % 360.0 - 180.0
                    unwrapped += delta
                previous_euler = euler.copy()

                model_acc = SENSOR_TO_MODEL @ s["acc"]
                axm, aym, azm = model_acc
                accel_roll = math.degrees(math.atan2(aym, azm))
                accel_pitch = math.degrees(math.atan2(-axm, math.sqrt(aym*aym + azm*azm)))

                elapsed = time.monotonic() - stage_start
                row = {
                    "stage": stage, "elapsed_s": round(elapsed, 4), "esp32_t_ms": s["t"],
                    "roll_deg": euler[0], "pitch_deg": euler[1], "yaw_deg": euler[2],
                    "roll_unwrapped_deg": unwrapped[0],
                    "pitch_unwrapped_deg": unwrapped[1],
                    "yaw_unwrapped_deg": unwrapped[2],
                    "accel_tilt_roll_deg": accel_roll,
                    "accel_tilt_pitch_deg": accel_pitch,
                    "raw_ax": s["acc"][0], "raw_ay": s["acc"][1], "raw_az": s["acc"][2],
                    "model_ax": axm, "model_ay": aym, "model_az": azm,
                    "raw_gx": s["gyro"][0], "raw_gy": s["gyro"][1], "raw_gz": s["gyro"][2],
                    "corrected_gx": corrected_gyro[0],
                    "corrected_gy": corrected_gyro[1],
                    "corrected_gz": corrected_gyro[2],
                    "pad_mask": s["pads"], "button": s["button"]
                }
                rows.append(row)
                stage_rows.append(row)
                stage_angles.append(euler)

                if time.monotonic() - last_display >= 0.2:
                    print(
                        f"\rFUSED R/P/Y {euler[0]:+7.1f} {euler[1]:+7.1f} {euler[2]:+7.1f} | "
                        f"ACC TILT R/P {accel_roll:+7.1f} {accel_pitch:+7.1f}   ",
                        end="", flush=True
                    )
                    last_display = time.monotonic()

            if stage_rows:
                arr = np.asarray(stage_angles)
                print("\n")
                for i, name in enumerate(("ROLL", "PITCH", "YAW")):
                    print(f"  {name:5s} median {np.median(arr[:, i]):+7.1f}° | "
                          f"range {np.percentile(arr[:, i], 10):+7.1f} to "
                          f"{np.percentile(arr[:, i], 90):+7.1f}°")
                print(f"  Samples: {len(stage_rows)}")
            else:
                print("\nNo valid samples in this stage.")

            # Save progressively, so interruption does not lose completed stages.
            save_rows(rows)

        print("\nTest complete. Send me the V2 CSV.")
    except KeyboardInterrupt:
        print("\nStopped. Saving everything captured so far...")
        save_rows(rows)
    except Exception as exc:
        print(f"\nERROR: {exc}")
        save_rows(rows)
    finally:
        if ser is not None:
            ser.close()
        input("\nPress ENTER to close...")


if __name__ == "__main__":
    main()
