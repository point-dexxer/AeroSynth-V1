"""
Gesture Music Controller — Violin Bow-Speed Test
Reads the ESP32's 9-column CSV stream over Bluetooth COM11.

This test does NOT play sound or change the ESP32 firmware.
It detects bowing using corrected gyro X and displays a smoothed
0–100% bow-intensity value that can later drive violin volume.
"""

import os
import sys
import time
import math

try:
    import serial
except ImportError:
    print("Missing pyserial. Install it with: py -m pip install pyserial")
    raise SystemExit(1)

# ------------------------- SETTINGS -------------------------
PORT = "COM11"
BAUD = 115200

CALIBRATION_SECONDS = 2.0

# Hysteresis for detecting bowing (rad/s after bias correction).
BOW_ON_THRESHOLD = 0.20
BOW_OFF_THRESHOLD = 0.12

# Bow-intensity mapping:
# At/below the lower value, displayed intensity is 0%.
# At/above the upper value, displayed intensity is 100%.
SPEED_MIN = 0.15
SPEED_MAX = 1.20

# Smoothing: smaller = steadier/slower response; larger = faster response.
SMOOTHING = 0.22

# Require a few consecutive samples to avoid flickering.
ON_CONFIRM_SAMPLES = 2
OFF_CONFIRM_SAMPLES = 3
# ------------------------------------------------------------


def parse_sensor_line(raw_line):
    """Return (gx, gy, gz) from a 9-column CSV data row, or None."""
    try:
        line = raw_line.decode("utf-8", errors="ignore").strip()
        if not line or line.startswith("#"):
            return None

        fields = line.split(",")
        if len(fields) != 9:
            return None

        # t_ms, ax, ay, az, gx, gy, gz, pad_mask, button
        gx = float(fields[4])
        gy = float(fields[5])
        gz = float(fields[6])

        if not all(math.isfinite(v) for v in (gx, gy, gz)):
            return None

        return gx, gy, gz
    except (ValueError, IndexError):
        return None


def clamp(value, low, high):
    return max(low, min(high, value))


def main():
    print("=" * 64)
    print("             VIOLIN BOW-SPEED TEST")
    print("=" * 64)
    print(f"Bluetooth serial port: {PORT}")
    print("This test measures bow intensity; it will NOT play audio.")
    print("\nKeep the controller still during the initial calibration.")
    input("Press ENTER when ready...")

    try:
        ser = serial.Serial(PORT, BAUD, timeout=1)
    except serial.SerialException as exc:
        print(f"\nCould not open {PORT}: {exc}")
        print("Close Arduino Serial Monitor and any other program using COM11.")
        input("\nPress ENTER to exit...")
        return

    try:
        # Flush stale bytes so calibration uses fresh readings.
        ser.reset_input_buffer()
        print(f"\nCalibrating gyro X bias for {CALIBRATION_SECONDS:.1f} seconds...")
        print("Keep the controller completely still.")

        calibration_values = []
        start = time.monotonic()
        while time.monotonic() - start < CALIBRATION_SECONDS:
            parsed = parse_sensor_line(ser.readline())
            if parsed is not None:
                calibration_values.append(parsed[0])

        if len(calibration_values) < 15:
            print(f"\nOnly received {len(calibration_values)} valid samples.")
            print("Check that COM11 is the ESP32 Bluetooth serial port.")
            return

        gx_bias = sum(calibration_values) / len(calibration_values)
        print(f"Calibration complete: GX bias = {gx_bias:+.4f} rad/s")
        print(f"Collected {len(calibration_values)} samples.")
        print("\nNow bow naturally while holding STRING 3.")
        print("Try slow, medium, and fast bowing, then stop between attempts.")
        print("Press Ctrl+C to finish.\n")

        print("-" * 78)
        print(f"{'STATE':<10} {'GX corrected':>13} {'GX intensity':>14} "
              f"{'SMOOTHED':>12} {'BOW VOLUME':>12}")
        print("-" * 78)

        is_bowing = False
        on_count = 0
        off_count = 0
        smoothed_intensity = 0.0
        last_print = 0.0

        while True:
            parsed = parse_sensor_line(ser.readline())
            if parsed is None:
                continue

            gx, gy, gz = parsed
            corrected_gx = gx - gx_bias
            gx_magnitude = abs(corrected_gx)

            # Hysteresis state detector.
            if not is_bowing:
                if gx_magnitude >= BOW_ON_THRESHOLD:
                    on_count += 1
                else:
                    on_count = 0

                if on_count >= ON_CONFIRM_SAMPLES:
                    is_bowing = True
                    on_count = 0
                    off_count = 0
            else:
                if gx_magnitude <= BOW_OFF_THRESHOLD:
                    off_count += 1
                else:
                    off_count = 0

                if off_count >= OFF_CONFIRM_SAMPLES:
                    is_bowing = False
                    off_count = 0
                    on_count = 0

            # Convert gyro-X magnitude into a normalized 0–100 intensity.
            if is_bowing:
                raw_intensity = (
                    (gx_magnitude - SPEED_MIN) / (SPEED_MAX - SPEED_MIN)
                ) * 100.0
                raw_intensity = clamp(raw_intensity, 0.0, 100.0)
            else:
                raw_intensity = 0.0

            # Exponential smoothing for less jumpy volume changes.
            smoothed_intensity += SMOOTHING * (
                raw_intensity - smoothed_intensity
            )
            smoothed_intensity = clamp(smoothed_intensity, 0.0, 100.0)

            now = time.monotonic()
            if now - last_print >= 0.08:
                state = "BOWING" if is_bowing else "RESTING"
                bar_len = int(smoothed_intensity / 5)
                bar = "#" * bar_len + "-" * (20 - bar_len)
                volume = int(round(smoothed_intensity * 127 / 100))

                print(
                    f"{state:<10} {corrected_gx:>+13.3f} "
                    f"{gx_magnitude:>14.3f} "
                    f"{smoothed_intensity:>10.1f}% "
                    f"{volume:>8}/127  [{bar}]",
                    flush=True
                )
                last_print = now

    except KeyboardInterrupt:
        print("\n\nBow-speed test stopped.")
    finally:
        ser.close()
        print("Bluetooth serial port closed.")


if __name__ == "__main__":
    main()
