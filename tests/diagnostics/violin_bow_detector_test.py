"""
Gesture Music Controller — Violin Bow Detector Test
---------------------------------------------------
Reads the ESP32's 9-column CSV stream over Bluetooth COM11 and displays
whether the bowing motion is RESTING or BOWING.

This test intentionally makes NO SOUND. It is only to validate bow detection.

Expected CSV:
t_ms,ax,ay,az,gx,gy,gz,pad_mask,button

Gyroscope values are expected in rad/s.
"""

import sys
import time
import math
import statistics
from collections import deque

import serial
from serial import SerialException


# --------------------------- USER SETTINGS ---------------------------

SERIAL_PORT = "COM11"
BAUD_RATE = 115200

# Keep the controller completely still during this startup calibration.
BIAS_CALIBRATION_SECONDS = 2.0

# Initial values based on your uploaded bow calibration.
# We will tune these only after observing the live detector.
BOW_ON_THRESHOLD = 0.22       # enter BOWING above this corrected |gyro X|
BOW_OFF_THRESHOLD = 0.13      # return to RESTING below this value
ON_CONFIRM_SAMPLES = 3        # about 75 ms at ~40 samples/sec
OFF_CONFIRM_SAMPLES = 4       # about 100 ms at ~40 samples/sec

# Ignore malformed/header lines and show a status refresh at this interval.
STATUS_REFRESH_SECONDS = 0.10

# --------------------------------------------------------------------


def parse_sensor_line(line):
    """Return (gx, gy, gz) from a valid 9-column CSV data row."""
    parts = line.strip().split(",")
    if len(parts) != 9:
        return None

    try:
        values = [float(item) for item in parts]
    except ValueError:
        return None

    # CSV columns: t, ax, ay, az, gx, gy, gz, pad_mask, button
    return values[4], values[5], values[6]


def read_valid_sample(ser):
    """Read until a valid sensor row arrives."""
    while True:
        raw = ser.readline()
        if not raw:
            continue

        try:
            line = raw.decode("utf-8", errors="ignore")
        except Exception:
            continue

        sample = parse_sensor_line(line)
        if sample is not None:
            return sample


def main():
    print("=" * 68)
    print("GESTURE MUSIC CONTROLLER — VIOLIN BOW DETECTOR TEST")
    print("=" * 68)
    print(f"Bluetooth serial port: {SERIAL_PORT}")
    print(f"Baud rate: {BAUD_RATE}")
    print("Sound: DISABLED (this is a sensor test only)")
    print()
    print("IMPORTANT:")
    print("  1. Close Arduino Serial Monitor and any other program using COM11.")
    print("  2. Keep the controller still during the 2-second bias calibration.")
    print("  3. Then bow naturally while holding STRING 3.")
    print()
    input("Press ENTER when ready... ")

    try:
        ser = serial.Serial(
            SERIAL_PORT,
            BAUD_RATE,
            timeout=1.0,
            exclusive=True
        )
    except TypeError:
        # Compatibility fallback for pyserial builds without exclusive=
        try:
            ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=1.0)
        except SerialException as exc:
            print(f"\nCould not open {SERIAL_PORT}: {exc}")
            print("Check that COM11 is the ESP32 Bluetooth incoming/outgoing data port")
            print("and that no other program is using it.")
            input("\nPress ENTER to exit...")
            return
    except SerialException as exc:
        print(f"\nCould not open {SERIAL_PORT}: {exc}")
        print("Check that COM11 is the ESP32 Bluetooth data port and is not busy.")
        input("\nPress ENTER to exit...")
        return

    try:
        # Drop stale buffered bytes so calibration uses current still readings.
        ser.reset_input_buffer()
        print("\nConnected. Waiting for valid sensor data...")

        calibration = []
        start = time.time()
        last_message = 0.0

        while time.time() - start < BIAS_CALIBRATION_SECONDS:
            gx, gy, gz = read_valid_sample(ser)
            calibration.append((gx, gy, gz))

            now = time.time()
            if now - last_message >= 0.4:
                remaining = max(0.0, BIAS_CALIBRATION_SECONDS - (now - start))
                print(f"Calibrating gyro bias... {remaining:.1f}s")
                last_message = now

        if len(calibration) < 10:
            print("\nNot enough sensor samples received for calibration.")
            print("Check the ESP32 stream and try again.")
            return

        bias_x = statistics.mean(row[0] for row in calibration)
        bias_y = statistics.mean(row[1] for row in calibration)
        bias_z = statistics.mean(row[2] for row in calibration)

        print("\nGyroscope bias captured:")
        print(f"  GX bias: {bias_x:+.4f} rad/s")
        print(f"  GY bias: {bias_y:+.4f} rad/s")
        print(f"  GZ bias: {bias_z:+.4f} rad/s")
        print(f"  Samples: {len(calibration)}")
        print("\nLive detector started. Move the bowing motion now.")
        print("Press Ctrl+C to stop.\n")

        state = "RESTING"
        on_count = 0
        off_count = 0
        last_display = 0.0
        gx_window = deque(maxlen=20)

        while True:
            gx, gy, gz = read_valid_sample(ser)

            corrected_gx = gx - bias_x
            corrected_gy = gy - bias_y
            corrected_gz = gz - bias_z

            # GX is the primary bowing axis identified by the calibration.
            bow_signal = abs(corrected_gx)
            gx_window.append(bow_signal)
            average_signal = sum(gx_window) / len(gx_window)

            if state == "RESTING":
                if bow_signal >= BOW_ON_THRESHOLD:
                    on_count += 1
                else:
                    on_count = 0

                if on_count >= ON_CONFIRM_SAMPLES:
                    state = "BOWING"
                    on_count = 0
                    off_count = 0

            else:  # BOWING
                if bow_signal <= BOW_OFF_THRESHOLD:
                    off_count += 1
                else:
                    off_count = 0

                if off_count >= OFF_CONFIRM_SAMPLES:
                    state = "RESTING"
                    off_count = 0
                    on_count = 0

            now = time.time()
            if now - last_display >= STATUS_REFRESH_SECONDS:
                marker = "<<< ACTIVE >>>" if state == "BOWING" else ""
                print(
                    f"\rSTATE: {state:<8}  "
                    f"|GX|: {bow_signal:6.3f}  "
                    f"GX: {corrected_gx:+7.3f}  "
                    f"GY: {corrected_gy:+7.3f}  "
                    f"GZ: {corrected_gz:+7.3f}  "
                    f"GX avg: {average_signal:6.3f}  "
                    f"{marker:<14}",
                    end="",
                    flush=True
                )
                last_display = now

    except KeyboardInterrupt:
        print("\n\nBow detector test stopped.")
    except SerialException as exc:
        print(f"\n\nSerial connection error: {exc}")
        print("If Bluetooth disconnected, reconnect the ESP32 and rerun the test.")
    finally:
        try:
            ser.close()
        except Exception:
            pass
        print("Serial port closed.")


if __name__ == "__main__":
    main()
