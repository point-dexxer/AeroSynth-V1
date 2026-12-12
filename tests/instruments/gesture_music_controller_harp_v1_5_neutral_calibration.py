"""
GESTURE MUSIC CONTROLLER — HARP v1.5 — NEUTRAL CALIBRATION
ESP32-WROOM-32 + MPU6050-compatible sensor over Bluetooth COM11 + FluidSynth.

Controls:
  - Relative pitch selects one of 8 C-major scale positions.
  - Touch pad 1 plays the selected note in octave 3.
  - Touch pad 2 plays the selected note in octave 4.
  - Touch pad 3 plays the selected note in octave 5.
  - Touch pad 4 plays the selected note in octave 6.
  - Multiple pads may be held together to play an octave-spread chord.
  - Releasing a pad sends MIDI note-off; the harp SoundFont supplies its decay.

Startup reference: hold the controller in the shared NEUTRAL NO-INSTRUMENTS posture during calibration.
That posture becomes relative pitch/roll zero for this run. After calibration, move into the harp playing posture and use pitch to select strings; yaw is ignored.

CSV input: t_ms,ax,ay,az,gx,gy,gz,pad_mask,button
Pad 1 is bit 0, Pad 2 bit 1, Pad 3 bit 2, Pad 4 bit 3.

Dependencies:
  py -m pip install pyserial numpy ahrs pyfluidsynth
"""

import math
import os
import time
from collections import deque

import numpy as np
import serial
from ahrs.filters import Madgwick

# ----------------------------- USER SETTINGS -----------------------------
SERIAL_PORT = "COM11"
BAUD_RATE = 115200
FLUIDSYNTH_DLL_DIR = r"C:\FluidSynth\bin"
SOUNDFONT_PATH = r"C:\FluidSynth\soundfonts\GeneralUser_GS.sf2"

MADGWICK_BETA = 0.075
FILTER_NOMINAL_FREQUENCY = 100.0
BIAS_CALIBRATION_SECONDS = 25.0  # match the proven v5 viewer calibration
MIN_BIAS_SAMPLES = 850  # COM11 delivers about 39–40 valid samples/sec

# Pitch centres for the diagnostic test. These retain the same 8 centre values as the previous yaw mapping.
STRING_PITCH_CENTRES_DEG = {
    1: 52.5,
    2: 37.5,
    3: 22.5,
    4: 7.5,
    5: -7.5,
    6: -22.5,
    7: -37.5,
    8: -52.5,
}
STRING_NOTES = ["C", "D", "E", "F", "G", "A", "B", "C"]
SCALE_SEMITONES = [0, 2, 4, 5, 7, 9, 11, 12]

# Nearest-centre classifier. The 7-degree radius leaves a small silent margin
# near the extremes and prevents selecting a string far from its centre.
PITCH_ACCEPT_RADIUS_DEG = 7.0
PITCH_SWITCH_MARGIN_DEG = 2.0
PITCH_CONFIRM_SAMPLES = 3
PITCH_SMOOTHING = 0.16
PITCH_MEDIAN_WINDOW = 5

# Four pads select octave 3, 4, 5, or 6 and trigger the corresponding note.
PAD_OCTAVE = {0: 3, 1: 4, 2: 5, 3: 6}
PAD_CONFIRM_SECONDS = 0.075
PAD_MASK_ALL = 0x0F
NOTE_VELOCITY = 100
FLUIDSYNTH_GAIN = 0.65
HARP_PROGRAM = 46  # General MIDI: Orchestral Harp (zero-based program 47)

STATUS_INTERVAL_SECONDS = 0.12

# Same raw-sensor-to-model remap used by the working v5 attitude viewer and
# the completed violin controller. The display-only model correction is not used.
SENSOR_TO_MODEL = np.array([
    [0.0,  0.0, 1.0],
    [0.0, -1.0, 0.0],
    [1.0,  0.0, 0.0],
], dtype=float)
# -------------------------------------------------------------------------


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
    return q_normalize(np.array([cr*cp, sr*cp, cr*sp, -sr*sp]))


def wrap_signed(angle):
    return (float(angle) + 180.0) % 360.0 - 180.0


def circular_delta(a, b):
    return (a - b + 180.0) % 360.0 - 180.0


def parse_sensor_line(raw):
    try:
        line = raw.decode("ascii", errors="ignore").strip()
        if not line or line.startswith("#"):
            return None
        parts = line.split(",")
        if len(parts) != 9:
            return None
        v = [float(x) for x in parts]
        if not all(math.isfinite(x) for x in v):
            return None
        pads = int(v[7])
        if pads < 0 or pads > PAD_MASK_ALL:
            return None
        return {"t_ms": v[0], "acc": np.array(v[1:4]),
                "gyro": np.array(v[4:7]), "pads": pads}
    except (ValueError, IndexError):
        return None


def load_fluidsynth():
    if not os.path.isdir(FLUIDSYNTH_DLL_DIR):
        raise FileNotFoundError(f"FluidSynth DLL folder not found: {FLUIDSYNTH_DLL_DIR}")
    if not os.path.isfile(SOUNDFONT_PATH):
        raise FileNotFoundError(f"SoundFont file not found: {SOUNDFONT_PATH}")
    dll_handle = os.add_dll_directory(FLUIDSYNTH_DLL_DIR)
    import fluidsynth
    synth = fluidsynth.Synth(gain=FLUIDSYNTH_GAIN)
    synth.start(driver="dsound", midi_driver="")
    sfid = synth.sfload(SOUNDFONT_PATH)
    if sfid < 0:
        synth.delete()
        raise RuntimeError("FluidSynth could not load the GeneralUser SoundFont.")
    synth.program_select(0, sfid, 0, HARP_PROGRAM)
    synth.cc(0, 7, 100)
    return synth, dll_handle


def choose_string(pitch_deg, current_string):
    distances = {i: abs(circular_delta(pitch_deg, centre))
                 for i, centre in STRING_PITCH_CENTRES_DEG.items()}
    candidate = min(distances, key=distances.get)
    d = distances[candidate]
    if d > PITCH_ACCEPT_RADIUS_DEG:
        return None
    if current_string is not None and candidate != current_string:
        if d + PITCH_SWITCH_MARGIN_DEG >= distances[current_string]:
            return current_string
    return candidate


def midi_note_for(string_index, pad_index):
    if string_index is None:
        return None
    octave = PAD_OCTAVE[pad_index]
    # MIDI C3 = 48. Scale degree 7 is B; degree 8 is the next C.
    return 48 + (octave - 3) * 12 + SCALE_SEMITONES[string_index - 1]


def main():
    print("=" * 72)
    print("              GESTURE MUSIC CONTROLLER — HARP v1.5 NEUTRAL CALIBRATION")
    print("=" * 72)
    print(f"Bluetooth serial: {SERIAL_PORT} @ {BAUD_RATE}")
    print("Neutral-reference mode: pitch selects the 8 C-major strings; yaw is ignored.")
    print("The shared no-instrument neutral posture is the relative zero. Pads 1–4 select octaves 3–6.")
    print("Hold multiple pads for octave-spread chords.")
    print("\nBEFORE STARTING:")
    print("  1. Close Arduino Serial Monitor and every other program using COM11.")
    print("  2. Hold the controller in the shared NEUTRAL NO-INSTRUMENTS posture — not the harp playing posture.")
    print("  3. Keep it completely still for the 25-second calibration. This pose becomes relative zero.")
    print("  4. After calibration, move into the harp playing posture. Pitch selects strings; yaw is ignored.")
    print("  5. Press ENTER when ready; Ctrl+C stops all active notes.")
    input()

    ser = None
    synth = None
    dll_handle = None
    active_notes = {}  # pad index -> currently sounding MIDI note

    try:
        print("\nConnecting to ESP32...")
        ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=1.0)
        time.sleep(1.0)
        ser.reset_input_buffer()

        print("Loading FluidSynth and Orchestral Harp preset...")
        synth, dll_handle = load_fluidsynth()
        print("FluidSynth ready.")

        first = None
        deadline = time.monotonic() + 8.0
        while time.monotonic() < deadline and first is None:
            first = parse_sensor_line(ser.readline())
        if first is None:
            raise RuntimeError("No valid 9-column CSV sensor data received on COM11.")

        print(f"\nCalibrating gyro bias for {BIAS_CALIBRATION_SECONDS:.1f} seconds.")
        print("Keep the controller completely still in the shared NEUTRAL NO-INSTRUMENTS posture...")
        gyro_samples, accel_samples = [], []
        start = time.monotonic()
        pending = first
        while time.monotonic() - start < BIAS_CALIBRATION_SECONDS:
            s = pending or parse_sensor_line(ser.readline())
            pending = None
            if s is not None:
                gyro_samples.append(s["gyro"])
                accel_samples.append(s["acc"])
        if len(gyro_samples) < MIN_BIAS_SAMPLES:
            raise RuntimeError(f"Not enough calibration samples ({len(gyro_samples)}; need {MIN_BIAS_SAMPLES}). Check COM11 data.")

        gyro_array = np.asarray(gyro_samples)
        accel_array = np.asarray(accel_samples)
        gyro_bias = np.mean(gyro_array, axis=0)
        gyro_spread = float(np.max(np.std(gyro_array, axis=0)))
        accel_spread = float(np.max(np.std(accel_array, axis=0)))
        accel_norm = np.linalg.norm(accel_array, axis=1)
        gravity_ok = 8.0 <= float(np.mean(accel_norm)) <= 11.5
        still_ok = gyro_spread < 0.025 and accel_spread < 0.35 and gravity_ok
        if not still_ok:
            raise RuntimeError(
                "Startup calibration was not sufficiently still. Rerun and keep the controller still. "
                f"(gyro spread {gyro_spread:.4f}, accel spread {accel_spread:.3f}, "
                f"mean accel magnitude {np.mean(accel_norm):.2f} m/s^2)"
            )
        print("Gyro bias captured: " + " / ".join(f"{x:+.4f}" for x in gyro_bias) + " rad/s")

        first_after = None
        while first_after is None:
            first_after = parse_sensor_line(ser.readline())
        filt = Madgwick(frequency=FILTER_NOMINAL_FREQUENCY, beta=MADGWICK_BETA)
        q = initialize_quaternion_from_accel(first_after["acc"])
        q_zero = q.copy()  # shared no-instrument neutral pose becomes relative zero for harp
        last_ms = first_after["t_ms"]

        current_string = None
        pending_string = None
        pending_count = 0
        smooth_pitch = None
        pitch_history = deque(maxlen=PITCH_MEDIAN_WINDOW)

        raw_pad_mask = None
        raw_pad_since = time.monotonic()
        stable_pad_mask = 0
        last_status = 0.0

        print("\n" + "=" * 72)
        print("HARP READY — sweep left/right to select a note; touch a pad to pluck.")
        print("Pitch controls string selection. Roll handling and all other controls are unchanged; yaw is ignored.")
        print("No selected string = silent.")
        print("=" * 72)
        print(f"{'STRING':<9} {'RAW YAW':>13} {'SMOOTH YAW':>13} {'PADS':>8}  ACTIVE NOTES")
        print("-" * 72)

        while True:
            sample = parse_sensor_line(ser.readline())
            if sample is None:
                continue

            now = time.monotonic()
            incoming = sample["pads"]
            if incoming != raw_pad_mask:
                raw_pad_mask = incoming
                raw_pad_since = now
                # Fail silent during pad transitions to avoid transient notes.
                stable_pad_mask = 0
            elif now - raw_pad_since >= PAD_CONFIRM_SECONDS:
                stable_pad_mask = raw_pad_mask

            dt = (sample["t_ms"] - last_ms) / 1000.0
            if dt < 0:
                dt += 4294967.296
            last_ms = sample["t_ms"]
            if 0.001 <= dt <= 0.15:
                gyro = sample["gyro"] - gyro_bias
                try:
                    q = q_normalize(filt.updateIMU(q, gyr=gyro, acc=sample["acc"], dt=dt))
                except Exception:
                    continue

            # Same relative quaternion + sensor/model remap as the proven viewer pipeline.
            q_rel = q_multiply(q_conjugate(q_zero), q)
            sensor_matrix = q_to_matrix(q_rel)
            model_matrix = SENSOR_TO_MODEL @ sensor_matrix @ SENSOR_TO_MODEL.T
            rel_q = matrix_to_quaternion(model_matrix)
            _, pitch_deg, _ = q_to_euler(rel_q)
            pitch_deg = wrap_signed(pitch_deg)

            # Reject isolated spikes with a short circular median, then apply
            # a gentler low-pass filter. This smooths readout without changing
            # the underlying v5 attitude calculation.
            pitch_history.append(pitch_deg)
            if len(pitch_history) == 1:
                median_pitch = pitch_deg
            else:
                # Unwrap samples around the newest reading before taking median.
                anchor = pitch_history[-1]
                unwrapped = [anchor + circular_delta(v, anchor) for v in pitch_history]
                median_pitch = wrap_signed(float(np.median(unwrapped)))

            if smooth_pitch is None:
                smooth_pitch = median_pitch
            else:
                smooth_pitch = wrap_signed(
                    smooth_pitch + PITCH_SMOOTHING * circular_delta(median_pitch, smooth_pitch)
                )

            proposed = choose_string(smooth_pitch, current_string)
            if proposed == current_string:
                pending_string = None
                pending_count = 0
            else:
                if proposed == pending_string:
                    pending_count += 1
                else:
                    pending_string = proposed
                    pending_count = 1
                if pending_count >= PITCH_CONFIRM_SAMPLES:
                    current_string = proposed
                    pending_string = None
                    pending_count = 0

            # Reconcile each held pad with the current pitch-selected scale degree.
            desired_by_pad = {}
            for pad_index in range(4):
                if stable_pad_mask & (1 << pad_index):
                    note = midi_note_for(current_string, pad_index)
                    if note is not None:
                        desired_by_pad[pad_index] = note

            for pad_index in range(4):
                old_note = active_notes.get(pad_index)
                new_note = desired_by_pad.get(pad_index)
                if old_note == new_note:
                    continue
                if old_note is not None:
                    synth.noteoff(0, old_note)
                    del active_notes[pad_index]
                if new_note is not None:
                    synth.noteon(0, int(new_note), NOTE_VELOCITY)
                    active_notes[pad_index] = int(new_note)

            if now - last_status >= STATUS_INTERVAL_SECONDS:
                label = "NO STRING" if current_string is None else f"{current_string}: {STRING_NOTES[current_string-1]}"
                pad_labels = [str(i+1) for i in range(4) if stable_pad_mask & (1 << i)]
                active_label = ", ".join(f"P{i+1}:M{n}" for i, n in sorted(active_notes.items())) or "SILENT"
                print(f"\r{label:<9} pitch {pitch_deg:>7.1f}°  smooth {smooth_pitch:>7.1f}° {','.join(pad_labels) or '-':>8}  {active_label:<32}", end="", flush=True)
                last_status = now

    except KeyboardInterrupt:
        print("\n\nStopping harp controller...")
    except serial.SerialException as exc:
        print(f"\nBluetooth serial error: {exc}")
    except Exception as exc:
        print(f"\nController error: {exc}")
        print("Check COM11, the SoundFont path, and the startup posture.")
    finally:
        if synth is not None:
            for note in list(active_notes.values()):
                try:
                    synth.noteoff(0, note)
                except Exception:
                    pass
            try:
                synth.delete()
            except Exception:
                pass
        if ser is not None:
            try:
                ser.close()
            except Exception:
                pass
        print("Serial connection closed; active notes released.")


if __name__ == "__main__":
    main()
