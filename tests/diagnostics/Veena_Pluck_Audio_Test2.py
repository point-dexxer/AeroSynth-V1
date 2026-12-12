"""
VEENA PLUCK AUDIO TEST
----------------------
Reads the ESP32 CSV stream on COM11 and plays a short sitar-like sample
through FluidSynth whenever it detects a pluck.

This is a diagnostic, not the final AeroSynth Veena instrument.

Detection uses the user's recorded pattern:
- Rest settled near -7.2 m/s^2
- Light plucks dipped roughly to -11
- Medium plucks dipped roughly to -16
- Hard plucks dipped much lower

The script calibrates the resting X value at startup, measures how far
X dips below that baseline, then plays ONE sample after the motion returns.
"""

import os
import sys
import time
import serial

# ---------------- USER SETTINGS ----------------
PORT = "COM11"
BAUD_RATE = 115200

FLUIDSYNTH_DLL_DIR = r"C:\FluidSynth\bin"
SOUNDFONT_PATH = r"C:\FluidSynth\soundfonts\GeneralUser_GS.sf2"

# Keep the controller still in the Veena playing posture during this period.
REST_CALIBRATION_SECONDS = 3.0

# Pluck strength is measured as: resting_baseline - lowest_ax_during_pluck
LIGHT_DELTA = 2.5
MEDIUM_DELTA = 7.0
HARD_DELTA = 15.0

# Motion must return close to the resting baseline before the sample is played.
RETURN_TOLERANCE = 1.5
MIN_PLUCK_SECONDS = 0.06
MAX_PLUCK_SECONDS = 1.20
REARM_COOLDOWN_SECONDS = 0.18

# General MIDI program 104 (zero-based) is Sitar.
GM_SITAR_PROGRAM = 104
SAMPLE_NOTE = 60  # Middle C; same pitch for every strength so loudness is comparable.
CHANNEL = 0
NOTE_LENGTH_SECONDS = 0.45
# ------------------------------------------------


def parse_ax(line):
    """Expected firmware row: t_ms,ax,ay,az,gx,gy,gz,pad_mask,button"""
    try:
        fields = line.strip().split(",")
        if len(fields) != 9:
            return None
        return float(fields[1])
    except (ValueError, IndexError):
        return None


def main():
    dll_handle = None
    fs = None
    ser = None

    print("\n=== VEENA PLUCK AUDIO TEST ===")
    print("Keep the controller in its Veena playing orientation.")
    print("Close Arduino Serial Monitor and other programs using COM11.\n")

    try:
        if not os.path.isdir(FLUIDSYNTH_DLL_DIR):
            raise FileNotFoundError(
                f"FluidSynth DLL folder not found: {FLUIDSYNTH_DLL_DIR}"
            )
        if not os.path.isfile(SOUNDFONT_PATH):
            raise FileNotFoundError(
                "SoundFont file not found:\n"
                f"{SOUNDFONT_PATH}\n"
                "Edit SOUNDFONT_PATH near the top of this script to match your .sf2 file."
            )

        dll_handle = os.add_dll_directory(FLUIDSYNTH_DLL_DIR)
        import fluidsynth

        fs = fluidsynth.Synth()
        fs.start(driver="dsound", midi_driver="")
        sfid = fs.sfload(SOUNDFONT_PATH)
        if sfid < 0:
            raise RuntimeError("FluidSynth could not load the SoundFont.")
        fs.program_select(CHANNEL, sfid, 0, GM_SITAR_PROGRAM)

        print("Audio ready. You should hear a short test note now.")
        fs.noteon(CHANNEL, SAMPLE_NOTE, 75)
        time.sleep(0.35)
        fs.noteoff(CHANNEL, SAMPLE_NOTE)
        time.sleep(0.25)

        ser = serial.Serial(PORT, BAUD_RATE, timeout=0.1)
        time.sleep(1.0)
        ser.reset_input_buffer()

        print(f"\nHold still for {REST_CALIBRATION_SECONDS:.0f} seconds...")
        calibration_values = []
        start = time.monotonic()

        while time.monotonic() - start < REST_CALIBRATION_SECONDS:
            raw = ser.readline()
            if not raw:
                continue
            ax = parse_ax(raw.decode("utf-8", errors="ignore"))
            if ax is not None:
                calibration_values.append(ax)

        if len(calibration_values) < 20:
            raise RuntimeError(
                f"Only {len(calibration_values)} valid samples received. "
                "Check the ESP32 CSV stream and COM11."
            )

        baseline = sum(calibration_values) / len(calibration_values)
        print(f"Rest baseline: {baseline:.2f} m/s^2 ({len(calibration_values)} samples)")
        print("\nNow pluck LIGHT, MEDIUM, or HARD. Press Ctrl+C to stop.")
        print("A sample plays after each pluck returns to rest.\n")

        active = False
        peak_delta = 0.0
        pluck_started = 0.0
        last_played = 0.0
        last_ax = baseline

        while True:
            raw = ser.readline()
            if not raw:
                continue

            ax = parse_ax(raw.decode("utf-8", errors="ignore"))
            if ax is None:
                continue

            now = time.monotonic()
            delta = baseline - ax  # Positive only when X dips below its rest baseline.
            if delta < 0:
                delta = 0.0  # Ignore values above resting baseline.

            if not active:
                if delta >= LIGHT_DELTA and now - last_played >= REARM_COOLDOWN_SECONDS:
                    active = True
                    peak_delta = delta
                    pluck_started = now
            else:
                if delta > peak_delta:
                    peak_delta = delta

                returned_to_rest = ax >= baseline - RETURN_TOLERANCE
                timed_out = now - pluck_started >= MAX_PLUCK_SECONDS

                if (returned_to_rest and now - pluck_started >= MIN_PLUCK_SECONDS) or timed_out:
                    duration = now - pluck_started

                    if peak_delta >= HARD_DELTA:
                        label, velocity = "HARD", 118
                    elif peak_delta >= MEDIUM_DELTA:
                        label, velocity = "MEDIUM", 88
                    elif peak_delta >= LIGHT_DELTA:
                        label, velocity = "LIGHT", 58
                    else:
                        label, velocity = "UNCLEAR", 40

                    print(
                        f"{label:7s} | peak dip: {peak_delta:5.2f} m/s^2 "
                        f"| duration: {duration:.2f}s | velocity: {velocity}"
                    )

                    # Same note/pitch for every class; only velocity changes.
                    fs.noteon(CHANNEL, SAMPLE_NOTE, velocity)
                    time.sleep(NOTE_LENGTH_SECONDS)
                    fs.noteoff(CHANNEL, SAMPLE_NOTE)

                    last_played = time.monotonic()
                    active = False
                    peak_delta = 0.0

            last_ax = ax

    except KeyboardInterrupt:
        print("\nStopped.")
    except Exception as exc:
        print(f"\nERROR: {exc}")
        print("\nCheck COM11, the SoundFont path, and FluidSynth installation.")
    finally:
        if ser is not None:
            try:
                ser.close()
            except Exception:
                pass
        if fs is not None:
            try:
                fs.delete()
            except Exception:
                pass


if __name__ == "__main__":
    main()
