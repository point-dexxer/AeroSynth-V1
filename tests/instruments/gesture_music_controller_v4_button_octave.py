"""
GESTURE MUSIC CONTROLLER v4
ESP32 + MPU6050 + TTP223 pads + FluidSynth

Controls:
- Instrument selection: GPIO33 button only; cycles instruments regardless of hand orientation.
- Octave: three calibrated pitch-angle positions, with per-instrument centres and stable latching.
- Violin: XZ-plane bowing + a touched pad sustains the selected note.
- Harp: a directional swipe triggers a six-note arpeggio; pads select root/chord mood.
- Drums: sharp Z-axis strike + a touched pad selects the drum sound.
- Brass: X-axis movement with gyroscope-Y direction cue + a touched pad.
- GPIO33 button: primary and only instrument selector.

Serial input:
t_ms,ax,ay,az,gx,gy,gz,padMask,buttonState

The calibration CSVs were recorded with this remap:
new X = old Y, new Y = old Z, new Z = old X.
The calibration logger already applied that remap, so this controller
does NOT remap the incoming stream again.
"""

import os
import sys
import time
import math
import serial
from collections import deque

# ---------------- USER SETTINGS ----------------
PORT = "COM11"
BAUD = 115200

FLUIDSYNTH_BIN = r"C:\FluidSynth\bin"
SOUNDFONT = r"C:\FluidSynth\soundfonts\GeneralUser_GS.sf2"

# Octave calibration: pitch centres in degrees, measured separately per instrument.
# BRASS LOW trial 3 and BRASS MIDDLE trial 3 were accidental recordings and are excluded.
# Values are robust medians of the valid trials.
OCTAVE_CENTRES = {
    "VIOLIN": {-1: 38.2, 0: 8.2, 1: -39.4},
    "HARP":   {-1: -44.0, 0: -86.9, 1: -61.0},
    "BRASS":  {-1: 28.9, 0: -2.4, 1: -43.5},
}
OCTAVE_MAX_CENTRE_ERROR_DEG = 12.0
OCTAVE_SWITCH_MARGIN_DEG = 3.5
OCTAVE_CONFIRM_SECONDS = 0.55
OCTAVE_PITCH_SMOOTH_SAMPLES = 9
GYRO_STILL_LIMIT = 0.38       # rad/s

# Motion detection
DYNAMIC_BASELINE_ALPHA = 0.035
MOTION_WINDOW_SECONDS = 0.28
DRUM_THRESHOLD = 5.8
DRUM_COOLDOWN = 0.22
HARP_GYRO_THRESHOLD = 0.075
HARP_Z_ACTIVITY_MIN = 0.32
HARP_COOLDOWN = 0.42
BRASS_GYRO_Y_THRESHOLD = 0.025
BRASS_X_ACTIVITY_MIN = 0.62
BRASS_COOLDOWN = 0.35

# Sound
SAMPLE_RATE = 44100
CHANNEL_VIOLIN = 0
CHANNEL_HARP = 1
CHANNEL_BRASS = 2
CHANNEL_DRUMS = 9

PAD_NOTES = [60, 62, 64, 65]       # C, D, E, F for violin/brass
DRUM_NOTES = [36, 38, 42, 45]      # kick, snare, closed hat, low tom

# Harp pad roots and chord colours:
# Pad 1: C major / peaceful; Pad 2: G major / bright;
# Pad 3: A minor / wistful; Pad 4: F major / warm.
HARP_CHORDS = [
    (60, [0, 4, 7, 12, 16, 19]),
    (67, [0, 4, 7, 12, 14, 19]),
    (57, [0, 3, 7, 12, 15, 19]),
    (65, [0, 4, 7, 12, 16, 21]),
]
HARP_NOTE_GAP = 0.115
HARP_NOTE_LENGTH = 0.34

MODE_ORDER = ["VIOLIN", "HARP", "DRUMS", "BRASS"]

# ------------------------------------------------

def pitch_from_accel(ax, ay, az):
    return math.degrees(math.atan2(-ax, math.sqrt(ay*ay + az*az)))

def octave_from_pitch_for_mode(mode_name, pitch):
    centres = OCTAVE_CENTRES.get(mode_name)
    if not centres:
        return None, float("inf")
    distances = {shift: abs(pitch - centre) for shift, centre in centres.items()}
    best_shift = min(distances, key=distances.get)
    return best_shift, distances[best_shift]

def pad_indices(mask):
    return [i for i in range(4) if mask & (1 << i)]

def load_fluidsynth():
    if not os.path.isdir(FLUIDSYNTH_BIN):
        raise FileNotFoundError(f"FluidSynth bin folder not found: {FLUIDSYNTH_BIN}")
    if not os.path.isfile(SOUNDFONT):
        raise FileNotFoundError(f"SoundFont file not found: {SOUNDFONT}")

    dll_handle = os.add_dll_directory(FLUIDSYNTH_BIN)
    import fluidsynth

    fs = fluidsynth.Synth(samplerate=SAMPLE_RATE)
    # Empty midi_driver disables MIDI input-device opening; audio still uses DirectSound.
    fs.start(driver="dsound", midi_driver="")
    sfid = fs.sfload(SOUNDFONT)
    if sfid < 0:
        raise RuntimeError("FluidSynth could not load the SoundFont.")

    fs.program_select(CHANNEL_VIOLIN, sfid, 0, 40)  # Violin
    fs.program_select(CHANNEL_HARP, sfid, 0, 46)    # Orchestral harp
    fs.program_select(CHANNEL_BRASS, sfid, 0, 56)   # Trumpet
    return fs, dll_handle

def main():
    print("=" * 66)
    print("GESTURE MUSIC CONTROLLER v4")
    print("=" * 66)
    print("Instrument selection: physical button ONLY (orientation is ignored)")
    print("Octave selection: 3 calibrated positions per instrument")
    print("\nLoading FluidSynth...")

    fs = None
    ser = None
    dll_handle = None

    try:
        fs, dll_handle = load_fluidsynth()
        print("FluidSynth and SoundFont ready.")

        print(f"\nConnecting to ESP32 on {PORT}...")
        ser = serial.Serial(PORT, BAUD, timeout=0.025)
        time.sleep(2.0)
        ser.reset_input_buffer()
        print(f"Connected to ESP32 on {PORT}.")
        print("\nPress the physical button to cycle: VIOLIN -> HARP -> DRUMS -> BRASS.")
        print("Touch a pad to choose a note/root. Press Ctrl+C to stop.\n")

        mode = None
        octave_shift = 0
        last_button = 0
        last_button_time = 0.0

        # Pitch smoothing and stable octave-selection state.
        pitch_history = deque(maxlen=OCTAVE_PITCH_SMOOTH_SAMPLES)
        last_octave_candidate = None
        octave_candidate_since = None

        # Slow acceleration baseline and recent dynamic samples.
        baseline = None
        window = deque(maxlen=80)
        gx_window = deque(maxlen=30)
        gy_window = deque(maxlen=30)

        last_drum_time = 0.0
        last_harp_time = 0.0
        last_brass_time = 0.0
        violin_active_notes = set()
        timed_noteoffs = []       # list of (release_time, channel, note)
        harp_events = []          # list of (start_time, note, velocity)

        last_debug = 0.0
        sample_period = 0.005

        def stop_violin_notes():
            nonlocal violin_active_notes
            for note in list(violin_active_notes):
                fs.noteoff(CHANNEL_VIOLIN, note)
            violin_active_notes.clear()

        def schedule_note(channel, note, velocity, duration):
            fs.noteon(channel, int(note), int(velocity))
            timed_noteoffs.append((time.monotonic() + duration, channel, int(note)))

        def schedule_harp_arpeggio(pad_index, direction):
            root, intervals = HARP_CHORDS[pad_index]
            notes = [root + interval + octave_shift * 12 for interval in intervals]
            if direction == "RTL":
                notes.reverse()
            now = time.monotonic()
            for i, note in enumerate(notes):
                harp_events.append((now + i * HARP_NOTE_GAP, note, 88 if i else 102))
            print(f"HARP {direction}: pad {pad_index + 1}, root MIDI {root}, "
                  f"{['C major','G major','A minor','F major'][pad_index]}, octave {octave_shift:+d}")

        def set_mode(new_mode):
            nonlocal mode, last_octave_candidate, octave_candidate_since
            if new_mode == mode:
                return
            stop_violin_notes()
            mode = new_mode
            # Keep the current octave until the new instrument's calibrated
            # pose is held steadily; then its own centre table takes over.
            last_octave_candidate = None
            octave_candidate_since = None
            pitch_history.clear()
            if mode is None:
                print("MODE: IDLE")
            else:
                print(f"MODE: {mode} (octave currently {octave_shift:+d})")

        def button_cycle():
            if mode in MODE_ORDER:
                idx = MODE_ORDER.index(mode)
                set_mode(MODE_ORDER[(idx + 1) % len(MODE_ORDER)])
            else:
                set_mode(MODE_ORDER[0])

        def update_octave(pitch, gyro_mag, now):
            nonlocal octave_shift, last_octave_candidate, octave_candidate_since
            if mode not in OCTAVE_CENTRES:
                return

            if gyro_mag > GYRO_STILL_LIMIT:
                last_octave_candidate = None
                octave_candidate_since = None
                return

            pitch_history.append(pitch)
            smoothed_pitch = sorted(pitch_history)[len(pitch_history)//2]
            candidate, error = octave_from_pitch_for_mode(mode, smoothed_pitch)

            if error > OCTAVE_MAX_CENTRE_ERROR_DEG:
                last_octave_candidate = None
                octave_candidate_since = None
                return

            # Require a clear improvement over the currently selected centre.
            current_centre = OCTAVE_CENTRES[mode][octave_shift]
            current_error = abs(smoothed_pitch - current_centre)
            if candidate != octave_shift and error + OCTAVE_SWITCH_MARGIN_DEG >= current_error:
                last_octave_candidate = None
                octave_candidate_since = None
                return

            if candidate == octave_shift:
                last_octave_candidate = None
                octave_candidate_since = None
                return

            if candidate != last_octave_candidate:
                last_octave_candidate = candidate
                octave_candidate_since = now
            elif octave_candidate_since is not None and now - octave_candidate_since >= OCTAVE_CONFIRM_SECONDS:
                octave_shift = candidate
                print(f"OCTAVE: {octave_shift:+d} | {mode} | pitch {smoothed_pitch:.1f} deg")
                last_octave_candidate = None
                octave_candidate_since = None

        def update_noteoffs(now):
            remaining = []
            for release_at, channel, note in timed_noteoffs:
                if now >= release_at:
                    fs.noteoff(channel, note)
                else:
                    remaining.append((release_at, channel, note))
            timed_noteoffs[:] = remaining

        def update_harp_events(now):
            remaining = []
            for start_at, note, velocity in harp_events:
                if now >= start_at:
                    schedule_note(CHANNEL_HARP, note, velocity, HARP_NOTE_LENGTH)
                else:
                    remaining.append((start_at, note, velocity))
            harp_events[:] = remaining

        while True:
            raw = ser.readline()
            if not raw:
                now = time.monotonic()
                update_noteoffs(now)
                update_harp_events(now)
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
            except (ValueError, UnicodeDecodeError):
                continue

            now = time.monotonic()
            pitch = pitch_from_accel(ax, ay, az)
            accel_mag = math.sqrt(ax*ax + ay*ay + az*az)
            gyro_mag = math.sqrt(gx*gx + gy*gy + gz*gz)

            # Dynamic acceleration = current acceleration minus slow gravity baseline.
            if baseline is None:
                baseline = [ax, ay, az]
            else:
                for i, value in enumerate((ax, ay, az)):
                    baseline[i] = (1-DYNAMIC_BASELINE_ALPHA)*baseline[i] + DYNAMIC_BASELINE_ALPHA*value
            dx, dy, dz = ax-baseline[0], ay-baseline[1], az-baseline[2]

            window.append((dx, dy, dz))
            gx_window.append(gx)
            gy_window.append(gy)

            # Instrument selection is exclusively button-controlled.
            # Hand orientation is never consulted for changing the instrument.
            if button_state == 1 and last_button == 0 and now - last_button_time > 0.30:
                button_cycle()
                last_button_time = now
            last_button = button_state

            # Octave detection uses the selected instrument's own calibration.
            update_octave(pitch, gyro_mag, now)

            pads = pad_indices(pad_mask)
            selected_pad = pads[0] if pads else None

            if window:
                arr = list(window)
                x_rms = math.sqrt(sum(v[0]*v[0] for v in arr) / len(arr))
                y_rms = math.sqrt(sum(v[1]*v[1] for v in arr) / len(arr))
                z_rms = math.sqrt(sum(v[2]*v[2] for v in arr) / len(arr))
            else:
                x_rms = y_rms = z_rms = 0.0

            gx_avg = sum(gx_window) / max(1, len(gx_window))
            gy_avg = sum(gy_window) / max(1, len(gy_window))

            # VIOLIN: calibrated correct plane has X and Z movement, with
            # relatively less Y movement. YZ calibration had very large Z RMS;
            # XY had much more Y activity relative to X+Z.
            violin_gesture = (
                x_rms > 0.24 and
                0.18 < z_rms < 1.25 and
                y_rms < 0.47 * (x_rms + z_rms)
            )
            if mode == "VIOLIN" and selected_pad is not None and violin_gesture:
                note = PAD_NOTES[selected_pad] + octave_shift * 12
                if note not in violin_active_notes:
                    stop_violin_notes()
                    fs.noteon(CHANNEL_VIOLIN, note, 95)
                    violin_active_notes.add(note)
            else:
                stop_violin_notes()

            # HARP: gyro-X sign distinguished the two swipe directions in the
            # calibration trials; Z-axis activity confirms a real sweep.
            if mode == "HARP" and selected_pad is not None and now-last_harp_time > HARP_COOLDOWN:
                if z_rms > HARP_Z_ACTIVITY_MIN:
                    if gx_avg < -HARP_GYRO_THRESHOLD:
                        schedule_harp_arpeggio(selected_pad, "LTR")
                        last_harp_time = now
                    elif gx_avg > HARP_GYRO_THRESHOLD:
                        schedule_harp_arpeggio(selected_pad, "RTL")
                        last_harp_time = now

            # DRUMS: calibrated strikes produce large dynamic Z peaks.
            # Use absolute peak because an impact/rebound can be bipolar.
            if mode == "DRUMS" and selected_pad is not None and now-last_drum_time > DRUM_COOLDOWN:
                if abs(dz) > DRUM_THRESHOLD:
                    schedule_note(CHANNEL_DRUMS, DRUM_NOTES[selected_pad], 112, 0.12)
                    print(f"DRUM hit: pad {selected_pad + 1}, Z impulse {dz:+.1f}")
                    last_drum_time = now

            # BRASS: X-axis acceleration activity plus gyro-Y sign.
            # Push/pull direction thresholds are initial values and are exposed
            # in the live status so they can be tuned after the first test.
            if mode == "BRASS" and selected_pad is not None and now-last_brass_time > BRASS_COOLDOWN:
                if abs(dx) > BRASS_X_ACTIVITY_MIN:
                    if gy_avg > BRASS_GYRO_Y_THRESHOLD:
                        note = PAD_NOTES[selected_pad] + octave_shift * 12
                        schedule_note(CHANNEL_BRASS, note, 100, 0.32)
                        print(f"BRASS PUSH: pad {selected_pad + 1}, gy {gy_avg:+.3f}")
                        last_brass_time = now
                    elif gy_avg < -BRASS_GYRO_Y_THRESHOLD:
                        note = PAD_NOTES[selected_pad] + octave_shift * 12
                        schedule_note(CHANNEL_BRASS, note, 88, 0.32)
                        print(f"BRASS PULL: pad {selected_pad + 1}, gy {gy_avg:+.3f}")
                        last_brass_time = now

            update_noteoffs(now)
            update_harp_events(now)

            # Lightweight live diagnostic once per second.
            if now - last_debug >= 1.0:
                mode_text = mode if mode else "NEUTRAL"
                pad_text = str(selected_pad + 1) if selected_pad is not None else "-"
                print(
                    f"STATUS | mode={mode_text:<7} pad={pad_text} octave={octave_shift:+d} "
                    f"| dyn RMS X/Y/Z={x_rms:.2f}/{y_rms:.2f}/{z_rms:.2f} "
                    f"| pitch={pitch:.1f} gyroY={gy_avg:+.3f}"
                )
                last_debug = now

    except KeyboardInterrupt:
        print("\nStopping controller...")
    except Exception as exc:
        print(f"\nERROR: {exc}")
        raise
    finally:
        if fs is not None:
            try:
                for ch in (CHANNEL_VIOLIN, CHANNEL_HARP, CHANNEL_BRASS, CHANNEL_DRUMS):
                    for note in range(128):
                        fs.noteoff(ch, note)
                fs.delete()
            except Exception:
                pass
        if ser is not None:
            try:
                ser.close()
            except Exception:
                pass
        print("Controller closed.")

if __name__ == "__main__":
    main()
