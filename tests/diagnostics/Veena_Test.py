"""
AeroSynth Veena - X-axis Pluck Test
----------------------------------
Reads the ESP32's 9-column CSV stream from Bluetooth COM11 and monitors
ONLY negative X acceleration for possible plucks.

CSV format:
t_ms,ax,ay,az,gx,gy,gz,pad_mask,button

Diagnostic only: it does not play notes or modify AeroSynth.
"""

import time
import serial

PORT = "COM11"
BAUD_RATE = 115200
READ_TIMEOUT = 1.0

# Updated from the user's observed X-axis measurements.
PLUCK_TRIGGER = -7.0       # Rest is about -5 to -6; trigger below that.
REARM_LEVEL = -6.5          # Re-arm after returning close to resting level.
EVENT_COOLDOWN = 0.18       # Minimum time between reported plucks.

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

def classify_pluck(ax):
    if ax <= -15.0:
        return "HARD"
    if ax <= -11.0:
        return "MEDIUM"
    return "LIGHT"

def main():
    print("=" * 62)
    print("AEROSYNTH VEENA - X-AXIS PLUCK TEST")
    print("=" * 62)
    print(f"Port: {PORT} at {BAUD_RATE} baud")
    print("Monitoring: NEGATIVE X acceleration only")
    print()
    print("Updated observed ranges:")
    print("  Resting: -5 to -6 m/s^2")
    print("  Light:   -8 to -10 m/s^2")
    print("  Medium:  -12 to -14 m/s^2")
    print("  Hard:    -15 m/s^2 or lower")
    print("  Positive X: ignored")
    print()
    print("Press Ctrl+C to stop.")
    print("=" * 62)

    try:
        with serial.Serial(PORT, BAUD_RATE, timeout=READ_TIMEOUT) as ser:
            time.sleep(2.0)
            ser.reset_input_buffer()
            print("\nConnected. Waiting for sensor data...\n")

            armed = True
            last_event_time = 0.0
            last_report_time = 0.0

            while True:
                raw = ser.readline().decode("utf-8", errors="ignore")
                sample = parse_sensor_line(raw)
                if sample is None:
                    continue

                ax = sample["ax"]
                now = time.monotonic()

                # Positive X acceleration is deliberately ignored.
                # A pluck is detected only when X crosses into the negative
                # range beyond the trigger threshold.
                if not armed and ax >= REARM_LEVEL:
                    armed = True

                if armed and ax <= PLUCK_TRIGGER:
                    if now - last_event_time >= EVENT_COOLDOWN:
                        strength = classify_pluck(ax)
                        print(
                            f"\n>>> PLUCK DETECTED: {strength:6s} | "
                            f"X = {ax:7.2f} m/s^2"
                        )
                        last_event_time = now
                    armed = False

                if now - last_report_time >= 0.125:
                    status = "ARMED " if armed else "WAITING"
                    print(
                        f"\rX: {ax:7.2f} m/s^2 | "
                        f"negative X only | {status}   ",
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
