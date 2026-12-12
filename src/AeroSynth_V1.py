"""
AeroSynth V1
Unified ESP32-WROOM-32 + MPU6050-compatible IMU + FluidSynth controller.

INSTRUMENTS (cycle with the physical ESP32 button):
  1. VIOLIN: roll selects 5 strings; corrected gyro X detects bowing;
     the 4 touch pads select exact Sargam combinations; bow intensity controls volume.
  2. HARP: relative yaw selects 8 C-major scale positions; pads 1-4 select
     octaves 3-6. Multiple pads can play octave-spread chords.
  3. DRUMS: move pitch negative to charge; return through zero to trigger one
     drum hit. Peak negative pitch controls velocity; pads select the drum.

The program opens COM11 once, calibrates once in the shared neutral posture,
uses one Madgwick filter and one FluidSynth instance, and keeps the three
instrument gesture engines separate. Button cycles VIOLIN -> HARP -> DRUMS.

CSV: t_ms,ax,ay,az,gx,gy,gz,pad_mask,button
Pad 1 = bit 0 ... Pad 4 = bit 3. Button: 0 released, 1 pressed.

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
FLUIDSYNTH_GAIN = 0.65
MADGWICK_BETA = 0.075
FILTER_NOMINAL_FREQUENCY = 100.0
BIAS_CALIBRATION_SECONDS = 25.0
MIN_BIAS_SAMPLES = 850
PAD_CONFIRM_SECONDS = 0.075
PAD_MASK_ALL = 0x0F
STATUS_INTERVAL_SECONDS = 0.12
BUTTON_COOLDOWN_SECONDS = 0.35

# Shared raw-sensor-to-model remap from the proven v5 viewer.
SENSOR_TO_MODEL = np.array([
    [0.0,  0.0, 1.0],
    [0.0, -1.0, 0.0],
    [1.0,  0.0, 0.0],
], dtype=float)

# ----------------------------- VIOLIN SETTINGS ----------------------------
VIOLIN_PROGRAM = 40  # GM Violin (zero-based)
VIOLIN_NOTE_VELOCITY = 105
BOW_ON_THRESHOLD = 0.20
BOW_OFF_THRESHOLD = 0.12
ON_CONFIRM_SAMPLES = 3
OFF_CONFIRM_SAMPLES = 4
SPEED_MIN = 0.15
SPEED_MAX = 1.20
VOLUME_SMOOTHING = 0.22
STRING_ROLL_CENTRES_DEG = {
    1: 112.07,
    2: 145.28,
    3: 176.05,
    4: 223.69,
    5: 251.22,
}
STRING_NAMES = {
    1: "STRING 1 — lower SA",
    2: "STRING 2 — middle PA",
    3: "STRING 3 — middle SA",
    4: "STRING 4 — high PA",
    5: "STRING 5 — high SA",
}
STRING_MIDI_NOTES = {1: 48, 2: 55, 3: 60, 4: 67, 5: 72}
STRING_ACCEPT_RADIUS_DEG = 22.0
STRING_SWITCH_MARGIN_DEG = 5.0
STRING_CONFIRM_SAMPLES = 3
ROLL_SMOOTHING = 0.25

# ------------------------------ HARP SETTINGS -----------------------------
HARP_PROGRAM = 46  # GM Orchestral Harp (zero-based)
HARP_NOTE_VELOCITY = 100
STRING_YAW_CENTRES_DEG = {
    1: 52.5, 2: 37.5, 3: 22.5, 4: 7.5,
    5: -7.5, 6: -22.5, 7: -37.5, 8: -52.5,
}
STRING_NOTES = ["C", "D", "E", "F", "G", "A", "B", "C"]
SCALE_SEMITONES = [0, 2, 4, 5, 7, 9, 11, 12]
YAW_ACCEPT_RADIUS_DEG = 7.0
YAW_SWITCH_MARGIN_DEG = 2.0
YAW_CONFIRM_SAMPLES = 3
YAW_SMOOTHING = 0.16
YAW_MEDIAN_WINDOW = 5
PAD_OCTAVE = {0: 3, 1: 4, 2: 5, 3: 6}

# ----------------------------- DRUM SETTINGS ------------------------------
MAX_CHARGE_DEG = 75.0
MIN_CHARGE_DEG = 7.0
ZERO_CROSSING_DEG = 1.5
PITCH_SMOOTHING = 0.28
PITCH_MEDIAN_WINDOW = 3
DRUM_NOTES = {0: 36, 1: 38, 2: 42, 3: 45}
DRUM_NAMES = {0: "KICK", 1: "SNARE", 2: "CLOSED HI-HAT", 3: "LOW TOM"}
DRUM_CHANNEL = 9  # MIDI channel 10 (zero-based index 9)

INSTRUMENTS = ["VIOLIN", "HARP", "DRUMS"]

# ----------------------------- MATH HELPERS -------------------------------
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
    return q_normalize(np.array([cr*cp, sr*cp, cr*sp, -sr*sp], dtype=float))


def wrap_signed(angle):
    return (float(angle) + 180.0) % 360.0 - 180.0


def wrap_360(angle):
    return float(angle) % 360.0


def circular_delta(a, b):
    return (float(a) - float(b) + 180.0) % 360.0 - 180.0


def circular_distance(a, b):
    return abs(circular_delta(a, b))


def parse_sensor_line(raw):
    try:
        line = raw.decode("ascii", errors="ignore").strip()
        if not line or line.startswith("#"):
            return None
        parts = line.split(",")
        if len(parts) != 9:
            return None
        values = [float(x) for x in parts]
        if not all(math.isfinite(x) for x in values):
            return None
        pads = int(values[7])
        button = int(values[8])
        if not 0 <= pads <= PAD_MASK_ALL or button not in (0, 1):
            return None
        return {
            "t_ms": values[0],
            "acc": np.array(values[1:4], dtype=float),
            "gyro": np.array(values[4:7], dtype=float),
            "pads": pads,
            "button": button,
        }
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
    synth.program_select(0, sfid, 0, VIOLIN_PROGRAM)
    synth.cc(0, 7, 100)
    synth.program_select(DRUM_CHANNEL, sfid, 128, 0)
    synth.cc(DRUM_CHANNEL, 7, 110)
    return synth, dll_handle, sfid

# ---------------------------- INSTRUMENT HELPERS --------------------------
def choose_violin_string(roll_deg, current_string):
    roll = wrap_360(roll_deg)
    distances = {i: circular_distance(roll, centre)
                 for i, centre in STRING_ROLL_CENTRES_DEG.items()}
    candidate = min(distances, key=distances.get)
    candidate_distance = distances[candidate]
    if candidate_distance > STRING_ACCEPT_RADIUS_DEG:
        return None, candidate_distance
    if current_string is not None and candidate != current_string:
        if candidate_distance + STRING_SWITCH_MARGIN_DEG >= distances[current_string]:
            return current_string, distances[current_string]
    return candidate, candidate_distance


def note_for_string_and_pad(string_index, pad_mask):
    if string_index is None:
        return None
    if string_index in (1, 3, 5):
        offsets = {
            0b0001: 0, 0b0010: 2, 0b0011: 1,
            0b0100: 4, 0b0110: 3, 0b1000: 5, 0b1100: 6,
        }
    else:
        offsets = {
            0b0001: 0, 0b0010: 2, 0b0011: 1,
            0b0100: 4, 0b0110: 3, 0b1000: 5,
        }
    offset = offsets.get(pad_mask)
    return None if offset is None else STRING_MIDI_NOTES[string_index] + offset


def sargam_label_for_string_and_pad(string_index, pad_mask):
    if string_index is None or pad_mask == 0:
        return "—"
    if string_index in (1, 3, 5):
        labels = {
            0b0001: "Sa", 0b0010: "Re", 0b0011: "komal Re",
            0b0100: "Ga", 0b0110: "komal Ga", 0b1000: "Ma",
            0b1100: "tivra Ma",
        }
    else:
        labels = {
            0b0001: "Pa", 0b0010: "Dha", 0b0011: "komal Dha",
            0b0100: "Ni", 0b0110: "komal Ni", 0b1000: "Sa",
        }
    return labels.get(pad_mask, "INVALID COMBO")


def choose_harp_string(yaw_deg, current_string):
    distances = {i: abs(circular_delta(yaw_deg, centre))
                 for i, centre in STRING_YAW_CENTRES_DEG.items()}
    candidate = min(distances, key=distances.get)
    distance = distances[candidate]
    if distance > YAW_ACCEPT_RADIUS_DEG:
        return None
    if current_string is not None and candidate != current_string:
        if distance + YAW_SWITCH_MARGIN_DEG >= distances[current_string]:
            return current_string
    return candidate


def harp_midi_note(string_index, pad_index):
    if string_index is None:
        return None
    octave = PAD_OCTAVE[pad_index]
    return 48 + (octave - 3) * 12 + SCALE_SEMITONES[string_index - 1]


def release_sustained_notes(synth, active_violin_note, active_harp_notes):
    if active_violin_note is not None:
        try:
            synth.noteoff(0, int(active_violin_note))
        except Exception:
            pass
    for note in list(active_harp_notes.values()):
        try:
            synth.noteoff(0, int(note))
        except Exception:
            pass
    active_harp_notes.clear()


def reset_instrument_state():
    return {
        # Shared pad debounce
        "raw_pad_mask": None,
        "raw_pad_since": time.monotonic(),
        "stable_pad_mask": 0,
        # Violin
        "violin_string": None,
        "violin_pending_string": None,
        "violin_pending_count": 0,
        "smooth_roll": None,
        "bowing": False,
        "bow_on_count": 0,
        "bow_off_count": 0,
        "smooth_volume": 0.0,
        "last_volume_sent": None,
        "active_violin_note": None,
        # Harp
        "harp_string": None,
        "harp_pending_string": None,
        "harp_pending_count": 0,
        "smooth_yaw": None,
        "yaw_history": deque(maxlen=YAW_MEDIAN_WINDOW),
        "active_harp_notes": {},
        # Drums
        "pitch_history": deque(maxlen=PITCH_MEDIAN_WINDOW),
        "smooth_pitch": None,
        "previous_pitch": 0.0,
        "charge_active": False,
        "max_negative_pitch": 0.0,
        "last_status": 0.0,
    }

# ---------------------------------- MAIN ----------------------------------
def main():
    print("=" * 72)
    print("                         AeroSynth V1")
    print("=" * 72)
    print(f"Bluetooth: {SERIAL_PORT} @ {BAUD_RATE}")
    print("Instruments: 1) Violin  2) Harp  3) Drums")
    print("Physical button: cycle to the next instrument")
    print("Startup: hold the controller still in the shared NO-INSTRUMENT neutral posture for 25 seconds.")
    print("Close Arduino Serial Monitor and every other program using COM11.")
    input("\nPress ENTER when the controller is in the neutral posture... ")

    ser = None
    synth = None
    dll_handle = None
    sfid = None
    active_instrument_index = 0
    state = reset_instrument_state()
    last_button = 0
    last_button_switch = 0.0
    last_sensor_ms = None
    active_gyro_bias = None

    try:
        print("\nConnecting to ESP32 on COM11...")
        ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=1.0)
        time.sleep(1.0)
        ser.reset_input_buffer()

        print("Loading FluidSynth and GeneralUser SoundFont...")
        synth, dll_handle, sfid = load_fluidsynth()
        print("FluidSynth ready.")

        first = None
        deadline = time.monotonic() + 8.0
        while time.monotonic() < deadline and first is None:
            first = parse_sensor_line(ser.readline())
        if first is None:
            raise RuntimeError("No valid 9-column CSV sensor data received on COM11.")

        print(f"\nCalibrating gyro bias for {BIAS_CALIBRATION_SECONDS:.0f} seconds...")
        print("KEEP THE CONTROLLER STILL in the shared neutral, no-instrument posture.")
        gyro_samples, accel_samples = [], []
        start = time.monotonic()
        pending = first
        while time.monotonic() - start < BIAS_CALIBRATION_SECONDS:
            sample = pending or parse_sensor_line(ser.readline())
            pending = None
            if sample is None:
                continue
            gyro_samples.append(sample["gyro"])
            accel_samples.append(sample["acc"])
        if len(gyro_samples) < MIN_BIAS_SAMPLES:
            raise RuntimeError(
                f"Not enough calibration samples ({len(gyro_samples)}; need {MIN_BIAS_SAMPLES}). "
                "Check the COM11 stream and rerun."
            )
        gyro_array = np.asarray(gyro_samples)
        accel_array = np.asarray(accel_samples)
        gyro_bias = np.mean(gyro_array, axis=0)
        gyro_spread = float(np.max(np.std(gyro_array, axis=0)))
        accel_spread = float(np.max(np.std(accel_array, axis=0)))
        accel_norm = np.linalg.norm(accel_array, axis=1)
        gravity_ok = 8.0 <= float(np.mean(accel_norm)) <= 11.5
        if not (gyro_spread < 0.025 and accel_spread < 0.35 and gravity_ok):
            raise RuntimeError(
                "Startup calibration was not sufficiently still. Rerun and hold still. "
                f"(gyro spread {gyro_spread:.4f}, accel spread {accel_spread:.3f}, "
                f"mean accel magnitude {np.mean(accel_norm):.2f} m/s^2)"
            )
        print("Gyro bias captured: " + " / ".join(f"{v:+.4f}" for v in gyro_bias) + " rad/s")
        print(f"Calibration accepted ({len(gyro_samples)} samples).")

        first_after = None
        while first_after is None:
            first_after = parse_sensor_line(ser.readline())
        attitude_filter = Madgwick(frequency=FILTER_NOMINAL_FREQUENCY, beta=MADGWICK_BETA)
        q = initialize_quaternion_from_accel(first_after["acc"])
        q_zero = q.copy()
        last_sensor_ms = first_after["t_ms"]
        last_button = first_after["button"]

        synth.program_select(0, sfid, 0, VIOLIN_PROGRAM)
        print("\n" + "=" * 72)
        print("AEROSYNTH READY — CURRENT INSTRUMENT: VIOLIN")
        print("Press the physical button to cycle: VIOLIN -> HARP -> DRUMS -> VIOLIN")
        print("=" * 72)

        while True:
            sample = parse_sensor_line(ser.readline())
            if sample is None:
                continue
            now = time.monotonic()

            # Physical button: one instrument change per press (rising edge).
            button = sample["button"]
            if button == 1 and last_button == 0 and now - last_button_switch >= BUTTON_COOLDOWN_SECONDS:
                old_name = INSTRUMENTS[active_instrument_index]
                release_sustained_notes(synth, state["active_violin_note"], state["active_harp_notes"])
                active_instrument_index = (active_instrument_index + 1) % len(INSTRUMENTS)
                new_name = INSTRUMENTS[active_instrument_index]
                state = reset_instrument_state()
                if new_name == "VIOLIN":
                    synth.program_select(0, sfid, 0, VIOLIN_PROGRAM)
                    synth.cc(0, 7, 100)
                elif new_name == "HARP":
                    synth.program_select(0, sfid, 0, HARP_PROGRAM)
                    synth.cc(0, 7, 100)
                print(f"\n\nINSTRUMENT CHANGED: {old_name} -> {new_name}")
                last_button_switch = now
            last_button = button

            # One shared attitude filter and relative-neutral coordinate frame.
            dt = (sample["t_ms"] - last_sensor_ms) / 1000.0
            if dt < 0:
                dt += 4294967.296
            last_sensor_ms = sample["t_ms"]
            corrected_gyro = sample["gyro"] - gyro_bias
            if 0.001 <= dt <= 0.15:
                try:
                    q = q_normalize(attitude_filter.updateIMU(
                        q, gyr=corrected_gyro, acc=sample["acc"], dt=dt
                    ))
                except Exception:
                    continue

            q_relative = q_multiply(q_conjugate(q_zero), q)
            sensor_matrix = q_to_matrix(q_relative)
            model_matrix = SENSOR_TO_MODEL @ sensor_matrix @ SENSOR_TO_MODEL.T
            relative_q = matrix_to_quaternion(model_matrix)
            roll_deg, pitch_deg, yaw_deg = [float(v) for v in q_to_euler(relative_q)]
            roll_360 = wrap_360(roll_deg)
            pitch_signed = wrap_signed(pitch_deg)
            yaw_signed = wrap_signed(yaw_deg)

            # Shared touch-pad debounce, identical fail-silent behaviour.
            incoming_pads = sample["pads"]
            if incoming_pads != state["raw_pad_mask"]:
                state["raw_pad_mask"] = incoming_pads
                state["raw_pad_since"] = now
                state["stable_pad_mask"] = 0
            elif now - state["raw_pad_since"] >= PAD_CONFIRM_SECONDS:
                state["stable_pad_mask"] = incoming_pads
            pads = state["stable_pad_mask"]

            instrument = INSTRUMENTS[active_instrument_index]

            # ------------------------------- VIOLIN -------------------------------
            if instrument == "VIOLIN":
                if state["smooth_roll"] is None:
                    state["smooth_roll"] = roll_360
                else:
                    delta = circular_delta(roll_360, state["smooth_roll"])
                    state["smooth_roll"] = wrap_360(state["smooth_roll"] + ROLL_SMOOTHING * delta)

                proposed, _ = choose_violin_string(state["smooth_roll"], state["violin_string"])
                if proposed == state["violin_string"]:
                    state["violin_pending_string"] = None
                    state["violin_pending_count"] = 0
                else:
                    if proposed == state["violin_pending_string"]:
                        state["violin_pending_count"] += 1
                    else:
                        state["violin_pending_string"] = proposed
                        state["violin_pending_count"] = 1
                    if state["violin_pending_count"] >= STRING_CONFIRM_SAMPLES:
                        state["violin_string"] = proposed
                        state["violin_pending_string"] = None
                        state["violin_pending_count"] = 0

                bow_signal = abs(float(corrected_gyro[0]))
                if not state["bowing"]:
                    if bow_signal >= BOW_ON_THRESHOLD:
                        state["bow_on_count"] += 1
                    else:
                        state["bow_on_count"] = 0
                    if state["bow_on_count"] >= ON_CONFIRM_SAMPLES:
                        state["bowing"] = True
                        state["bow_on_count"] = 0
                        state["bow_off_count"] = 0
                else:
                    if bow_signal <= BOW_OFF_THRESHOLD:
                        state["bow_off_count"] += 1
                    else:
                        state["bow_off_count"] = 0
                    if state["bow_off_count"] >= OFF_CONFIRM_SAMPLES:
                        state["bowing"] = False
                        state["bow_off_count"] = 0
                        state["bow_on_count"] = 0

                if state["bowing"]:
                    raw_intensity = ((bow_signal - SPEED_MIN) / (SPEED_MAX - SPEED_MIN)) * 100.0
                    raw_intensity = max(0.0, min(100.0, raw_intensity))
                else:
                    raw_intensity = 0.0
                state["smooth_volume"] += VOLUME_SMOOTHING * (raw_intensity - state["smooth_volume"])
                state["smooth_volume"] = max(0.0, min(100.0, state["smooth_volume"]))
                midi_volume = int(round(state["smooth_volume"] * 127.0 / 100.0))

                desired_note = note_for_string_and_pad(state["violin_string"], pads) if state["bowing"] else None
                if desired_note != state["active_violin_note"]:
                    if state["active_violin_note"] is not None:
                        synth.noteoff(0, int(state["active_violin_note"]))
                        state["active_violin_note"] = None
                    if desired_note is not None:
                        volume = max(1, midi_volume)
                        synth.cc(0, 7, volume)
                        synth.noteon(0, int(desired_note), VIOLIN_NOTE_VELOCITY)
                        state["active_violin_note"] = int(desired_note)
                        state["last_volume_sent"] = volume
                if state["active_violin_note"] is not None:
                    volume = max(1, midi_volume)
                    if volume != state["last_volume_sent"]:
                        synth.cc(0, 7, volume)
                        state["last_volume_sent"] = volume

                if now - state["last_status"] >= STATUS_INTERVAL_SECONDS:
                    string_label = "NO STRING" if state["violin_string"] is None else STRING_NAMES[state["violin_string"]]
                    sargam = sargam_label_for_string_and_pad(state["violin_string"], pads)
                    note_label = "SILENT" if desired_note is None else f"{sargam} / MIDI {desired_note}"
                    bow_label = "BOWING" if state["bowing"] else "RESTING"
                    print(f"\rVIOLIN | {string_label:<23} roll {state['smooth_roll']:>6.1f}° | {bow_label:<7} | vol {midi_volume:>3}/127 | pads {pads:04b} | {note_label:<22}", end="", flush=True)
                    state["last_status"] = now

            # -------------------------------- HARP --------------------------------
            elif instrument == "HARP":
                state["yaw_history"].append(yaw_signed)
                anchor = state["yaw_history"][-1]
                unwrapped = [anchor + circular_delta(v, anchor) for v in state["yaw_history"]]
                median_yaw = wrap_signed(float(np.median(unwrapped)))
                if state["smooth_yaw"] is None:
                    state["smooth_yaw"] = median_yaw
                else:
                    state["smooth_yaw"] = wrap_signed(
                        state["smooth_yaw"] + YAW_SMOOTHING * circular_delta(median_yaw, state["smooth_yaw"])
                    )

                proposed = choose_harp_string(state["smooth_yaw"], state["harp_string"])
                if proposed == state["harp_string"]:
                    state["harp_pending_string"] = None
                    state["harp_pending_count"] = 0
                else:
                    if proposed == state["harp_pending_string"]:
                        state["harp_pending_count"] += 1
                    else:
                        state["harp_pending_string"] = proposed
                        state["harp_pending_count"] = 1
                    if state["harp_pending_count"] >= YAW_CONFIRM_SAMPLES:
                        state["harp_string"] = proposed
                        state["harp_pending_string"] = None
                        state["harp_pending_count"] = 0

                desired_by_pad = {}
                for pad_index in range(4):
                    if pads & (1 << pad_index):
                        note = harp_midi_note(state["harp_string"], pad_index)
                        if note is not None:
                            desired_by_pad[pad_index] = note
                for pad_index in range(4):
                    old_note = state["active_harp_notes"].get(pad_index)
                    new_note = desired_by_pad.get(pad_index)
                    if old_note == new_note:
                        continue
                    if old_note is not None:
                        synth.noteoff(0, int(old_note))
                        del state["active_harp_notes"][pad_index]
                    if new_note is not None:
                        synth.noteon(0, int(new_note), HARP_NOTE_VELOCITY)
                        state["active_harp_notes"][pad_index] = int(new_note)

                if now - state["last_status"] >= STATUS_INTERVAL_SECONDS:
                    label = "NO STRING" if state["harp_string"] is None else f"{state['harp_string']}: {STRING_NOTES[state['harp_string']-1]}"
                    active_label = ", ".join(f"P{i+1}:M{n}" for i, n in sorted(state["active_harp_notes"].items())) or "SILENT"
                    print(f"\rHARP   | {label:<9} yaw {yaw_signed:>6.1f}° smooth {state['smooth_yaw']:>6.1f}° | pads {pads:04b} | {active_label:<32}", end="", flush=True)
                    state["last_status"] = now

            # ------------------------------- DRUMS --------------------------------
            else:
                state["pitch_history"].append(pitch_signed)
                anchor = state["pitch_history"][-1]
                unwrapped = [anchor + circular_delta(v, anchor) for v in state["pitch_history"]]
                median_pitch = wrap_signed(float(np.median(unwrapped)))
                if state["smooth_pitch"] is None:
                    state["smooth_pitch"] = median_pitch
                else:
                    state["smooth_pitch"] = wrap_signed(
                        state["smooth_pitch"] + PITCH_SMOOTHING * circular_delta(median_pitch, state["smooth_pitch"])
                    )
                current_pitch = state["smooth_pitch"]

                if current_pitch <= -MIN_CHARGE_DEG:
                    if not state["charge_active"]:
                        state["charge_active"] = True
                        state["max_negative_pitch"] = current_pitch
                    else:
                        state["max_negative_pitch"] = min(state["max_negative_pitch"], current_pitch)

                if state["charge_active"] and state["previous_pitch"] < -ZERO_CROSSING_DEG <= current_pitch:
                    if pads:
                        pad_index = next((i for i in range(4) if pads & (1 << i)), None)
                        if pad_index is not None:
                            charge = min(MAX_CHARGE_DEG, max(0.0, abs(state["max_negative_pitch"])))
                            strength = max(0.0, min(1.0, charge / MAX_CHARGE_DEG))
                            velocity = int(round(35 + strength * 92))
                            synth.noteon(DRUM_CHANNEL, DRUM_NOTES[pad_index], velocity)
                            print(f"\nDRUM HIT | {DRUM_NAMES[pad_index]} | peak {state['max_negative_pitch']:.1f}° | velocity {velocity}")
                        else:
                            print(f"\nSTRIKE IGNORED | no valid pad | peak {state['max_negative_pitch']:.1f}°")
                    else:
                        print(f"\nSTRIKE IGNORED | no pad selected | peak {state['max_negative_pitch']:.1f}°")
                    state["charge_active"] = False
                    state["max_negative_pitch"] = 0.0

                state["previous_pitch"] = current_pitch
                if now - state["last_status"] >= STATUS_INTERVAL_SECONDS:
                    pad_labels = [str(i+1) for i in range(4) if pads & (1 << i)]
                    charge_label = f"CHARGING peak {state['max_negative_pitch']:.1f}°" if state["charge_active"] else "READY"
                    print(f"\rDRUMS  | {charge_label:<23} pitch {current_pitch:>6.1f}° | roll {roll_deg:>6.1f}° | pads {','.join(pad_labels) or '-':<7} | yaw ignored", end="", flush=True)
                    state["last_status"] = now

    except KeyboardInterrupt:
        print("\n\nStopping AeroSynth...")
    except serial.SerialException as exc:
        print(f"\nBluetooth serial error: {exc}")
    except Exception as exc:
        print(f"\nAeroSynth error: {exc}")
        raise
    finally:
        if synth is not None:
            try:
                if state["active_violin_note"] is not None:
                    synth.noteoff(0, int(state["active_violin_note"]))
                for note in list(state["active_harp_notes"].values()):
                    synth.noteoff(0, int(note))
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
        print("AeroSynth stopped. Serial closed and sustained notes released.")


if __name__ == "__main__":
    main()
