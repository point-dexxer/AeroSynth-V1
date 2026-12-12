"""
AeroSynth Veena - X-axis Pluck Test
----------------------------------
Reads the ESP32's 9-column CSV stream from Bluetooth COM11.

The user's latest observed values:
  Resting: about -5 to -6 m/s^2
  Light:   +1 to +3 m/s^2
  Medium:  +5 to +7 m/s^2
  Hard:    above +9 m/s^2

Only an upward/positive excursion is treated as a pluck.
Values below the resting region are ignored.
This is a diagnostic tool only; it does not play notes or modify AeroSynth.
"""

import time
import serial

PORT = "COM11"
BAUD_RATE = 115200
READ_TIMEOUT = 1.0

# Start a pluck event when X reaches +1 m/s^2.
PLUCK_TRIGGER = 1.0

# Consider the movement finished after X returns to the resting region.
REARM_LEVEL = -4.0

# Avoid reporting two separate events too close together.
EVENT_COOLDOWN = 0.18

def parse_sensor_line(line):
    try:
        parts = line.strip().split(",")
        if len(parts) != 9:
            return None

        values = [float(v) for v in parts]
        return {
            "t_ms": values[0],
            "ax": values[1],
            "ay": values[2],
            "az": values[3],
            "gx": values[4],
            "gy": values[5],
            "gz": values[6],
            "pad_mask": int(values[7]),
            "button": int(values[8]),
        }
    except (ValueError, TypeError):
        return None

def classify_peak(peak):
    if peak > 9.0:
        return "HARD"
    if 5.0 <= peak <= 7.0:
        return "MEDIUM"
    if 1.0 <= peak <= 3.0:
        return "LIGHT"
    return "OUTSIDE CALIBRATED BANDS"

def main():
    print("=" * 64)
    print("AEROSYNTH VEENA - X-AXIS PLUCK TEST")
    print("=" * 64)
    print(f"Port: {PORT} at {BAUD_RATE} baud")
    print("Pluck direction: POSITIVE X only")
    print()
    print("Observed ranges:")
    print("  Resting: about -5 to -6 m/s^2")
    print("  Light:   +1 to +3 m/s^2")
    print("  Medium:  +5 to +7 m/s^2")
    print("  Hard:    above +9 m/s^2")
    print("  Below resting region: ignored")
    print()
    print("A pluck starts at +1. Its peak is measured until X returns")
    print("to the resting region, then one result is reported.")
    print("Press Ctrl+C to stop.")
    print("=" * 64)

    try:
        with serial.Serial(PORT, BAUD_RATE, timeout=READ_TIMEOUT) as ser:
            time.sleep(2.0)
            ser.reset_input_buffer()
            print("\nConnected. Waiting for sensor data...\n")

            armed = True
            tracking_pluck = False
            peak_x = float("-inf")
            last_event_time = 0.0
            last_report_time = 0.0

            while True:
                raw = ser.readline().decode("utf-8", errors="ignore")
                sample = parse_sensor_line(raw)
                if sample is None:
                    continue

                ax = sample["ax"]
                now = time.monotonic()

                # Ignore negative excursions below the resting region.
                if armed and not tracking_pluck and ax >= PLUCK_TRIGGER:
                    tracking_pluck = True
                    peak_x = ax

                if tracking_pluck:
                    if ax > peak_x:
                        peak_x = ax

                    # Finish the event when the signal returns near rest.
                    if ax <= REARM_LEVEL:
                        if now - last_event_time >= EVENT_COOLDOWN:
                            strength = classify_peak(peak_x)
                            print(
                                f"\n>>> PLUCK: {strength:24s} | "
                                f"peak X = {peak_x:+7.2f} m/s^2"
                            )
                            last_event_time = now

                        tracking_pluck = False
                        peak_x = float("-inf")

                if now - last_report_time >= 0.125:
                    if tracking_pluck:
                        status = f"PLUCKING (peak {peak_x:+.2f})"
                    else:
                        status = "READY"
                    print(
                        f"\rX: {ax:+7.2f} m/s^2 | {status:24s}   ",
                        end="",
                        flush=True,
                    )
                    last_report_time = now

    except serial.SerialException as exc:
        print(f"\nSerial connection error: {exc}")
        print("Check COM11 and close Arduino Serial Monitor.")
    except KeyboardInterrupt:
        print("\n\nTest stopped.")

if __name__ == "__main__":
    main()
