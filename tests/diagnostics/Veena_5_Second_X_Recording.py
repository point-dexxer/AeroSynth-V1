import time
import csv
import serial
from datetime import datetime

# AeroSynth / Veena X-axis calibration recorder
# Records 5 seconds for each requested motion level and saves all samples to CSV.

PORT = "COM11"
BAUD_RATE = 115200
RECORD_SECONDS = 5.0
OUTPUT_FILE = f"veena_x_calibration_{datetime.now():%Y%m%d_%H%M%S}.csv"

STAGES = [
    ("REST", "Keep your hand/controller completely still in the Veena playing position."),
    ("LIGHT", "Perform repeated LIGHT plucks for the full 5 seconds."),
    ("MEDIUM", "Perform repeated MEDIUM plucks for the full 5 seconds."),
    ("HARD", "Perform repeated HARD plucks for the full 5 seconds."),
]

def parse_sample(line):
    """Return (timestamp_ms, ax) from the 9-column ESP32 CSV line."""
    try:
        parts = line.strip().split(",")
        if len(parts) != 9:
            return None
        timestamp_ms = int(parts[0])
        ax = float(parts[1])
        return timestamp_ms, ax
    except (ValueError, IndexError):
        return None

def main():
    print("VEENA — X-AXIS CALIBRATION RECORDER")
    print("-----------------------------------")
    print(f"Port: {PORT} | Baud: {BAUD_RATE}")
    print("This records raw X acceleration only; it does not trigger or play notes.")
    print("Close Arduino Serial Monitor and any other program using COM11 first.\n")

    try:
        ser = serial.Serial(PORT, BAUD_RATE, timeout=0.2)
    except serial.SerialException as exc:
        print(f"Could not open {PORT}: {exc}")
        input("\nPress Enter to exit...")
        return

    all_rows = []
    try:
        # Give the ESP32/serial stream a moment to settle, then discard buffered lines.
        time.sleep(1.0)
        ser.reset_input_buffer()

        for stage_name, instruction in STAGES:
            input(f"\n{stage_name}: {instruction}\nPress Enter when ready...")
            print(f"\nRecording {stage_name} for {RECORD_SECONDS:.0f} seconds...")
            start = time.monotonic()
            stage_rows = []

            while time.monotonic() - start < RECORD_SECONDS:
                raw = ser.readline()
                if not raw:
                    continue

                try:
                    line = raw.decode("utf-8", errors="ignore")
                except Exception:
                    continue

                parsed = parse_sample(line)
                if parsed is None:
                    continue

                timestamp_ms, ax = parsed
                elapsed = time.monotonic() - start
                stage_rows.append((stage_name, elapsed, timestamp_ms, ax))

            all_rows.extend(stage_rows)

            if stage_rows:
                values = [row[3] for row in stage_rows]
                print(
                    f"{stage_name} complete: {len(values)} samples | "
                    f"min {min(values):.3f} | max {max(values):.3f} | "
                    f"mean {sum(values)/len(values):.3f} m/s^2"
                )
            else:
                print(f"{stage_name} complete: NO VALID SAMPLES received.")
            print("Take a moment to prepare for the next stage.")

    except KeyboardInterrupt:
        print("\nRecording stopped by user. Saving data collected so far...")
    finally:
        ser.close()

    if not all_rows:
        print("\nNo valid sensor samples were captured. Check COM11 and the ESP32 CSV stream.")
        input("\nPress Enter to exit...")
        return

    try:
        with open(OUTPUT_FILE, "w", newline="", encoding="utf-8") as file:
            writer = csv.writer(file)
            writer.writerow(["stage", "elapsed_seconds", "esp32_timestamp_ms", "ax_m_s2"])
            writer.writerows(all_rows)
        print(f"\nSaved {len(all_rows)} samples to:\n{OUTPUT_FILE}")
        print("Send me the CSV file, or paste the four stage summaries and some sample values.")
    except OSError as exc:
        print(f"\nCould not save CSV: {exc}")

    input("\nPress Enter to exit...")

if __name__ == "__main__":
    main()
