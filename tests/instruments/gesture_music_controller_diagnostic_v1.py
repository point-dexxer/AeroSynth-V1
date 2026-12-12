"""
GESTURE MUSIC CONTROLLER - DIAGNOSTIC v1
Purpose:
1. Verify that FluidSynth can produce audible sound independently of gestures.
2. Verify the ESP32 Bluetooth serial stream, button and touch pads.
3. Display raw sensor readings so the gesture axes can be mapped correctly.

This diagnostic intentionally DOES NOT trigger instrument gestures.
"""

import os
import time
import math
import serial

PORT = "COM11"
BAUD = 115200

FLUIDSYNTH_BIN = r"C:\FluidSynth\bin"
SOUNDFONT = r"C:\FluidSynth\soundfonts\GeneralUser_GS.sf2"
SAMPLE_RATE = 44100

CHANNEL_VIOLIN = 0

def load_fluidsynth():
    if not os.path.isdir(FLUIDSYNTH_BIN):
        raise FileNotFoundError(f"FluidSynth bin folder not found: {FLUIDSYNTH_BIN}")
    if not os.path.isfile(SOUNDFONT):
        raise FileNotFoundError(f"SoundFont file not found: {SOUNDFONT}")

    dll_handle = os.add_dll_directory(FLUIDSYNTH_BIN)
    import fluidsynth

    fs = fluidsynth.Synth(samplerate=SAMPLE_RATE)
    fs.start(driver="dsound", midi_driver="")
    sfid = fs.sfload(SOUNDFONT)
    if sfid < 0:
        raise RuntimeError("FluidSynth could not load the SoundFont.")

    # General MIDI program 40 = Violin (zero-based program number).
    fs.program_select(CHANNEL_VIOLIN, sfid, 0, 40)
    return fs, dll_handle

def play_audio_test(fs):
    print("\nAUDIO TEST: playing three sustained violin notes...")
    for note in (60, 64, 67):
        print(f"  Playing MIDI note {note} for 0.7 seconds")
        fs.noteon(CHANNEL_VIOLIN, note, 100)
        time.sleep(0.7)
        fs.noteoff(CHANNEL_VIOLIN, note)
        time.sleep(0.15)
    print("AUDIO TEST FINISHED.\n")

def main():
    fs = None
    ser = None
    dll_handle = None
    mode_names = ["VIOLIN", "HARP", "DRUMS", "BRASS"]
    mode_index = -1
    last_button = 0
    last_button_time = 0.0
    last_status = 0.0
    sample_count = 0
    first_sample_time = None

    print("=" * 68)
    print("GESTURE MUSIC CONTROLLER - DIAGNOSTIC v1")
    print("=" * 68)

    try:
        print("\nLoading FluidSynth...")
        fs, dll_handle = load_fluidsynth()
        print("FluidSynth and SoundFont loaded.")
        play_audio_test(fs)

        print(f"Connecting to ESP32 on {PORT}...")
        ser = serial.Serial(PORT, BAUD, timeout=0.25)
        time.sleep(2.0)
        ser.reset_input_buffer()
        print(f"Connected to ESP32 on {PORT}.")
        print("\nButton: cycles instrument labels only.")
        print("Touch pads: displayed only.")
        print("No gesture notes will be played in this diagnostic.")
        print("Press Ctrl+C to stop.\n")

        print("RAW DATA FORMAT:")
        print("t_ms | ax ay az (m/s^2) | gx gy gz (rad/s) | pad_mask | button")
        print("-" * 68)

        while True:
            raw = ser.readline()
            if not raw:
                continue

            try:
                parts = raw.decode("utf-8", errors="ignore").strip().split(",")
                if len(parts) != 9:
                    continue

                esp_ms = int(parts[0])
                ax, ay, az = map(float, parts[1:4])
                gx, gy, gz = map(float, parts[4:7])
                pad_mask = int(parts[7])
                button_state = int(parts[8])
            except (ValueError, IndexError):
                continue

            now = time.monotonic()
            sample_count += 1
            if first_sample_time is None:
                first_sample_time = now

            if button_state == 1 and last_button == 0 and now - last_button_time > 0.30:
                mode_index = (mode_index + 1) % len(mode_names)
                last_button_time = now
                print(f"\nBUTTON PRESS -> {mode_names[mode_index]}")
            last_button = button_state

            pads = [str(i + 1) for i in range(4) if pad_mask & (1 << i)]
            pad_text = ",".join(pads) if pads else "-"

            if now - last_status >= 0.5:
                elapsed = max(now - first_sample_time, 0.001)
                rate = sample_count / elapsed
                mode_text = mode_names[mode_index] if mode_index >= 0 else "NEUTRAL"
                pitch_old = math.degrees(math.atan2(-ax, math.sqrt(ay*ay + az*az)))
                print(
                    f"{esp_ms:>8} | "
                    f"{ax:+7.2f} {ay:+7.2f} {az:+7.2f} | "
                    f"{gx:+7.3f} {gy:+7.3f} {gz:+7.3f} | "
                    f"{pad_mask:>3} ({pad_text:<7}) | "
                    f"{button_state} | {mode_text:<6} | "
                    f"old_pitch={pitch_old:+6.1f} | ~{rate:5.1f} lines/s"
                )
                last_status = now

    except KeyboardInterrupt:
        print("\nDiagnostic stopped.")
    except Exception as exc:
        print(f"\nERROR: {exc}")
        raise
    finally:
        if fs is not None:
            try:
                for note in range(128):
                    fs.noteoff(CHANNEL_VIOLIN, note)
                fs.delete()
            except Exception:
                pass
        if ser is not None:
            try:
                ser.close()
            except Exception:
                pass
        print("Diagnostic closed.")

if __name__ == "__main__":
    main()
