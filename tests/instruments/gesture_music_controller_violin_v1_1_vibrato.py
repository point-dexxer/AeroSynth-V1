"""
GESTURE MUSIC CONTROLLER — VIOLIN v1.1 (VIBRATO)
ESP32-WROOM-32 + MPU sensor over Bluetooth COM11 + FluidSynth.

Controls:
  - Roll selects one of five calibrated strings.
  - Corrected gyro X detects bowing.
  - Bow intensity controls channel volume.
  - Gyroscope Z detects wrist vibrato and adds pitch modulation.
  - Stop bowing releases the note.
  - Changing string while bowing changes the sustained note.

IMPORTANT:
  Start the program while holding the controller in the same REST / neutral
  posture used for violin_calibration_v1.json.
  The touch pads and physical button are intentionally unused in this
  first fixed-string violin version.

Dependencies:
  py -m pip install pyserial numpy ahrs pyfluidsynth

This program uses the same Madgwick attitude calculation, quaternion-relative
roll extraction, and sensor-to-model axis remap as the working v5 viewer.
"""

import os
import sys
import time
import math
import statistics

import numpy as np
import serial
from ahrs.filters import Madgwick

# ----------------------------- USER SETTINGS -----------------------------

SERIAL_PORT = "COM11"
BAUD_RATE = 115200

FLUIDSYNTH_DLL_DIR = r"C:\FluidSynth\bin"
SOUNDFONT_PATH = r"C:\FluidSynth\soundfonts\GeneralUser_GS.sf2"

# Same attitude-filter settings as the working v5 orientation viewer.
MADGWICK_BETA = 0.075
FILTER_NOMINAL_FREQUENCY = 100.0

# Startup stillness / gyro-bias calibration.
BIAS_CALIBRATION_SECONDS = 3.0
MIN_BIAS_SAMPLES = 50

# Bow detection values validated in the successful bow detector test.
BOW_ON_THRESHOLD = 0.20       # corrected |gyro X| in rad/s
BOW_OFF_THRESHOLD = 0.12
ON_CONFIRM_SAMPLES = 3
OFF_CONFIRM_SAMPLES = 4

# Bow intensity -> volume mapping (validated in the bow-speed test).
SPEED_MIN = 0.15
SPEED_MAX = 1.20
VOLUME_SMOOTHING = 0.22

# Vibrato detection: calibrated from violin_vibrato_calibration_v1.json.
# The recording showed a strong ~4.2 Hz component on gyro Z during
# vibrato, while steady bowing had very little 2-8 Hz gyro-Z energy.
VIBRATO_HP_HZ = 2.0
VIBRATO_LP_HZ = 8.0
VIBRATO_ENVELOPE_HZ = 1.5
VIBRATO_ON_THRESHOLD = 0.045   # filtered gyro-Z envelope, rad/s
VIBRATO_CENTS_PER_RAD = 8000.0
VIBRATO_MAX_CENTS = 100.0      # +/- 1 semitone, within +/- 2-semitone range
VIBRATO_INTEGRATOR_LEAK = 0.35
VIBRATO_RELEASE_RATE = 5.0
PITCH_BEND_UPDATE_EPSILON = 2

# String selection.
# These are the five measured roll centres derived from the uploaded
# violin_calibration_v1.json accelerometer means, using the v5 viewer's
# quaternion initialization and sensor-to-model transform.
STRING_ROLL_CENTRES_DEG = {
    1: 112.07,
    2: 145.28,
    3: 176.05,
    4: 223.69,   # equivalent to -136.31 degrees
    5: 251.22,   # equivalent to -108.78 degrees
}
STRING_NAMES = {
    1: "STRING 1 — lower SA",
    2: "STRING 2 — middle PA",
    3: "STRING 3 — middle SA",
    4: "STRING 4 — high PA",
    5: "STRING 5 — high SA",
}
# C-root Sa–Pa–Sa–Pa–Sa. MIDI note numbers:
# C3, G3, C4, G4, C5.
STRING_MIDI_NOTES = {
    1: 48,
    2: 55,
    3: 60,
    4: 67,
    5: 72,
}

# A string is considered selected only within this angular distance.
# Nearest-centre selection plus hysteresis prevents rapid switching.
STRING_ACCEPT_RADIUS_DEG = 22.0
STRING_SWITCH_MARGIN_DEG = 5.0
STRING_CONFIRM_SAMPLES = 3
ROLL_SMOOTHING = 0.25

# General MIDI program numbers are zero-based in FluidSynth.
# 40 = Violin (GM program 41).
VIOLIN_PROGRAM = 40
FLUIDSYNTH_GAIN = 0.65
NOTE_VELOCITY = 105

STATUS_INTERVAL_SECONDS = 0.10

# The viewer's raw-sensor-to-model transform. Do NOT apply the display-only
# 3D model correction from the viewer; the numeric roll readout is uncorrected.
SENSOR_TO_MODEL = np.array([
    [0.0,  0.0, 1.0],
    [0.0, -1.0, 0.0],
    [1.0,  0.0, 0.0],
], dtype=float)

# -------------------------------------------------------------------------


def q_normalize(q):
    q = np.asarray(q, dtype=float)
    n = float(np.linalg.norm(q))
    if n < 1e-12:
        return np.array([1.0, 0.0, 0.0, 0.0])
    return q / n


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
    """Same matrix-to-quaternion conversion used by the v5 viewer."""
    m = np.asarray(m, dtype=float)
    tr = float(np.trace(m))
    if tr > 0.0:
        scale = math.sqrt(tr + 1.0) * 2.0
        q = np.array([
            0.25*scale,
            (m[2,1]-m[1,2])/scale,
            (m[0,2]-m[2,0])/scale,
            (m[1,0]-m[0,1])/scale,
        ])
    elif m[0,0] > m[1,1] and m[0,0] > m[2,2]:
        scale = math.sqrt(1.0+m[0,0]-m[1,1]-m[2,2])*2.0
        q = np.array([
            (m[2,1]-m[1,2])/scale, 0.25*scale,
            (m[0,1]+m[1,0])/scale, (m[0,2]+m[2,0])/scale,
        ])
    elif m[1,1] > m[2,2]:
        scale = math.sqrt(1.0+m[1,1]-m[0,0]-m[2,2])*2.0
        q = np.array([
            (m[0,2]-m[2,0])/scale, (m[0,1]+m[1,0])/scale,
            0.25*scale, (m[1,2]+m[2,1])/scale,
        ])
    else:
        scale = math.sqrt(1.0+m[2,2]-m[0,0]-m[1,1])*2.0
        q = np.array([
            (m[1,0]-m[0,1])/scale, (m[0,2]+m[2,0])/scale,
            (m[1,2]+m[2,1])/scale, 0.25*scale,
        ])
    return q_normalize(q)


def q_to_euler(q):
    w, x, y, z = q_normalize(q)
    roll = math.atan2(2*(w*x+y*z), 1-2*(x*x+y*y))
    sinp = 2*(w*y-z*x)
    sinp = max(-1.0, min(1.0, sinp))
    pitch = math.asin(sinp)
    yaw = math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))
    return np.degrees([roll, pitch, yaw])


def initialize_quaternion_from_accel(acc):
    """Exact initial roll/pitch quaternion construction used in viewer v5."""
    ax, ay, az = [float(v) for v in acc]
    roll0 = math.atan2(ay, az)
    pitch0 = math.atan2(-ax, math.sqrt(ay*ay + az*az))
    cr, sr = math.cos(roll0/2), math.sin(roll0/2)
    cp, sp = math.cos(pitch0/2), math.sin(pitch0/2)
    return q_normalize(np.array([
        cr*cp, sr*cp, cr*sp, -sr*sp
    ], dtype=float))


def wrap_360(angle):
    return angle % 360.0


def circular_distance(a, b):
    return abs((a - b + 180.0) % 360.0 - 180.0)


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
        # t_ms, ax, ay, az, gx, gy, gz, pad_mask, button
        return {
            "t_ms": values[0],
            "acc": np.array(values[1:4], dtype=float),
            "gyro_raw": np.array(values[4:7], dtype=float),
        }
    except (ValueError, IndexError):
        return None


def load_fluidsynth():
    if not os.path.isdir(FLUIDSYNTH_DLL_DIR):
        raise FileNotFoundError(
            f"FluidSynth DLL folder not found: {FLUIDSYNTH_DLL_DIR}"
        )
    if not os.path.isfile(SOUNDFONT_PATH):
        raise FileNotFoundError(
            f"SoundFont file not found: {SOUNDFONT_PATH}"
        )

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
    return synth, dll_handle


def choose_string(roll_deg, current_string):
    """Nearest calibrated roll centre with an acceptance radius and hysteresis."""
    roll = wrap_360(roll_deg)
    distances = {
        idx: circular_distance(roll, centre)
        for idx, centre in STRING_ROLL_CENTRES_DEG.items()
    }
    candidate = min(distances, key=distances.get)
    candidate_distance = distances[candidate]

    if candidate_distance > STRING_ACCEPT_RADIUS_DEG:
        return None, candidate_distance

    if current_string is not None:
        current_distance = distances[current_string]
        if candidate != current_string:
            # Require the new centre to be clearly closer before switching.
            if candidate_distance + STRING_SWITCH_MARGIN_DEG >= current_distance:
                return current_string, current_distance

    return candidate, candidate_distance


def main():
    print("=" * 72)
    print("              GESTURE MUSIC CONTROLLER — VIOLIN v1")
    print("=" * 72)
    print(f"Bluetooth serial: {SERIAL_PORT} @ {BAUD_RATE}")
    print("Instrument: Violin")
    print("String selection: calibrated roll only")
    print("Bowing: corrected gyroscope X")
    print("Volume: bow intensity (gyro X)")
    print("Vibrato: wrist oscillation (filtered gyro Z)")
    print()
    print("BEFORE STARTING:")
    print("  1. Close Arduino Serial Monitor and all other programs using COM11.")
    print("  2. Put the controller in the same REST / neutral posture used")
    print("     when you recorded violin_calibration_v1.json.")
    print("  3. Keep it still during the 3-second gyro calibration.")
    print()
    print("The touch pads and instrument button are not used in this version.")
    print("Press Ctrl+C to stop the controller and release any playing note.")
    input("\nPress ENTER when ready... ")

    # Open serial first.
    try:
        ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=1.0)
        time.sleep(1.0)
        ser.reset_input_buffer()
    except Exception as exc:
        print(f"\nCould not open {SERIAL_PORT}: {exc}")
        print("Check Bluetooth pairing and close other programs using COM11.")
        input("\nPress ENTER to exit...")
        return 1

    synth = None
    dll_handle = None
    active_note = None

    try:
        print("\nLoading FluidSynth and violin SoundFont...")
        try:
            synth, dll_handle = load_fluidsynth()
        except Exception as exc:
            print(f"Audio initialization failed: {exc}")
            print("Check the FluidSynth and SoundFont paths at the top of the file.")
            return 1

        print("FluidSynth ready. Violin preset selected.")
        # Configure MIDI pitch bend sensitivity to +/- 2 semitones.
        # RPN 0,0 = pitch-bend sensitivity; then deselect the RPN.
        synth.cc(0, 101, 0)
        synth.cc(0, 100, 0)
        synth.cc(0, 6, 2)
        synth.cc(0, 38, 0)
        synth.cc(0, 101, 127)
        synth.cc(0, 100, 127)
        synth.pitch_bend(0, 8192)

        # Wait for fresh sensor samples.
        first_sample = None
        wait_start = time.monotonic()
        while time.monotonic() - wait_start < 8.0:
            first_sample = parse_sensor_line(ser.readline())
            if first_sample is not None:
                break
        if first_sample is None:
            print("No valid 9-column sensor data received from COM11.")
            return 1

        # Gyroscope bias calibration: hold still for the full interval.
        print(f"\nCalibrating gyro bias for {BIAS_CALIBRATION_SECONDS:.1f} seconds...")
        print("Keep the controller completely still in REST / neutral.")
        gyro_samples = []
        accel_samples = []
        start = time.monotonic()
        pending = first_sample

        while time.monotonic() - start < BIAS_CALIBRATION_SECONDS:
            sample = pending or parse_sensor_line(ser.readline())
            pending = None
            if sample is None:
                continue
            gyro_samples.append(sample["gyro_raw"])
            accel_samples.append(sample["acc"])

        if len(gyro_samples) < MIN_BIAS_SAMPLES:
            print(f"Not enough calibration samples: {len(gyro_samples)}.")
            print("Check the Bluetooth data stream and run the program again.")
            return 1

        gyro_array = np.asarray(gyro_samples)
        accel_array = np.asarray(accel_samples)
        gyro_bias = np.mean(gyro_array, axis=0)
        gyro_spread = np.max(np.std(gyro_array, axis=0))
        accel_spread = np.max(np.std(accel_array, axis=0))

        if gyro_spread > 0.10 or accel_spread > 0.70:
            print("\nThe controller moved during startup calibration.")
            print(f"Gyro spread: {gyro_spread:.3f}; accel spread: {accel_spread:.3f}")
            print("Please rerun and keep the controller still for 3 seconds.")
            return 1

        print("Gyro bias captured:")
        print("  X {:+.4f}  Y {:+.4f}  Z {:+.4f} rad/s".format(*gyro_bias))

        # Reinitialize the attitude filter from the first fresh post-calibration
        # sample. The current pose is the REST reference (q_zero), as in viewer v5.
        first_after_cal = None
        while first_after_cal is None:
            first_after_cal = parse_sensor_line(ser.readline())

        attitude_filter = Madgwick(
            frequency=FILTER_NOMINAL_FREQUENCY,
            beta=MADGWICK_BETA
        )
        q = initialize_quaternion_from_accel(first_after_cal["acc"])
        q_zero = q.copy()
        last_sensor_ms = first_after_cal["t_ms"]

        # Start the live loop.
        current_string = None
        pending_string = None
        pending_string_count = 0
        smoothed_roll = None

        bowing = False
        on_count = 0
        off_count = 0
        smoothed_volume = 0.0
        last_volume_sent = None
        last_status = 0.0

        # Vibrato filter states. These run on corrected gyro Z, leaving
        # gyro X bow detection and bow-speed/volume mapping untouched.
        vib_hp_previous_input = 0.0
        vib_hp_state = 0.0
        vib_lp_state = 0.0
        vib_envelope = 0.0
        vib_angle = 0.0
        last_pitch_bend = 8192
        vibrato_active = False

        print("\n" + "=" * 72)
        print("VIOLIN READY — move to one of the five string positions.")
        print("Hold a string position still for silence; bow to play.")
        print("Add a small wrist oscillation while bowing for vibrato.")
        print("=" * 72)
        print(f"{'STRING':<23} {'ROLL':>8} {'BOW':>9} {'VOL':>7}  NOTE")
        print("-" * 72)

        while True:
            sample = parse_sensor_line(ser.readline())
            if sample is None:
                continue

            acc = sample["acc"]
            gyro = sample["gyro_raw"] - gyro_bias
            t_ms = sample["t_ms"]

            dt = (t_ms - last_sensor_ms) / 1000.0
            if dt < 0:
                dt += 4294967.296
            last_sensor_ms = t_ms

            if 0.001 <= dt <= 0.15:
                try:
                    q = attitude_filter.updateIMU(
                        q, gyr=gyro, acc=acc, dt=dt
                    )
                    q = q_normalize(np.asarray(q, dtype=float))
                except Exception:
                    continue

            # Exact relative-attitude and axis-remap sequence from viewer v5.
            q_relative = q_multiply(q_conjugate(q_zero), q)
            sensor_matrix = q_to_matrix(q_relative)
            model_matrix = (
                SENSOR_TO_MODEL @ sensor_matrix @ SENSOR_TO_MODEL.T
            )
            relative_q = matrix_to_quaternion(model_matrix)
            roll_deg = float(q_to_euler(relative_q)[0])
            roll_deg = wrap_360(roll_deg)

            # Circular low-pass filtering of roll, avoiding the +/-180 seam.
            if smoothed_roll is None:
                smoothed_roll = roll_deg
            else:
                delta = (roll_deg - smoothed_roll + 180.0) % 360.0 - 180.0
                smoothed_roll = wrap_360(
                    smoothed_roll + ROLL_SMOOTHING * delta
                )

            # Debounced string selection.
            proposed_string, string_distance = choose_string(
                smoothed_roll, current_string
            )

            if proposed_string == current_string:
                pending_string = None
                pending_string_count = 0
            else:
                if proposed_string == pending_string:
                    pending_string_count += 1
                else:
                    pending_string = proposed_string
                    pending_string_count = 1

                if pending_string_count >= STRING_CONFIRM_SAMPLES:
                    current_string = proposed_string
                    pending_string = None
                    pending_string_count = 0

            # Bowing detector: same gyro-X threshold/hysteresis approach
            # as the successful standalone detector.
            bow_signal = abs(float(gyro[0]))

            if not bowing:
                if bow_signal >= BOW_ON_THRESHOLD:
                    on_count += 1
                else:
                    on_count = 0
                if on_count >= ON_CONFIRM_SAMPLES:
                    bowing = True
                    on_count = 0
                    off_count = 0
            else:
                if bow_signal <= BOW_OFF_THRESHOLD:
                    off_count += 1
                else:
                    off_count = 0
                if off_count >= OFF_CONFIRM_SAMPLES:
                    bowing = False
                    off_count = 0
                    on_count = 0

            # Vibrato signal processing from corrected gyro Z.
            # A 2 Hz high-pass removes slow pose changes; an 8 Hz
            # low-pass keeps the wrist-oscillation band. The calibration
            # recording showed a clear ~4.2 Hz vibrato component.
            sample_dt = max(0.001, min(0.15, dt if dt > 0 else 0.025))
            gz_signal = float(gyro[2])
            hp_rc = 1.0 / (2.0 * math.pi * VIBRATO_HP_HZ)
            hp_alpha = hp_rc / (hp_rc + sample_dt)
            vib_hp_state = hp_alpha * (
                vib_hp_state + gz_signal - vib_hp_previous_input
            )
            vib_hp_previous_input = gz_signal

            lp_rc = 1.0 / (2.0 * math.pi * VIBRATO_LP_HZ)
            lp_alpha = sample_dt / (lp_rc + sample_dt)
            vib_lp_state += lp_alpha * (vib_hp_state - vib_lp_state)

            env_rc = 1.0 / (2.0 * math.pi * VIBRATO_ENVELOPE_HZ)
            env_alpha = sample_dt / (env_rc + sample_dt)
            vib_envelope += env_alpha * (abs(vib_lp_state) - vib_envelope)
            vibrato_active = bool(
                bowing and vib_envelope >= VIBRATO_ON_THRESHOLD
            )

            if vibrato_active:
                # Integrating angular velocity converts the oscillating
                # gyro signal into a signed, back-and-forth pitch motion.
                # A small leak prevents residual bias from accumulating.
                vib_angle += vib_lp_state * sample_dt
                vib_angle *= math.exp(-VIBRATO_INTEGRATOR_LEAK * sample_dt)
            else:
                # Smoothly return pitch to centre when vibrato stops.
                vib_angle *= math.exp(-VIBRATO_RELEASE_RATE * sample_dt)

            bend_cents = max(
                -VIBRATO_MAX_CENTS,
                min(VIBRATO_MAX_CENTS, vib_angle * VIBRATO_CENTS_PER_RAD)
            )
            bend_value = int(round(
                8192 + (bend_cents / 200.0) * 8191
            ))
            bend_value = max(0, min(16383, bend_value))

            # Bow intensity -> smoothed channel volume.
            if bowing:
                raw_intensity = (
                    (bow_signal - SPEED_MIN) / (SPEED_MAX - SPEED_MIN)
                ) * 100.0
                raw_intensity = max(0.0, min(100.0, raw_intensity))
            else:
                raw_intensity = 0.0

            smoothed_volume += VOLUME_SMOOTHING * (
                raw_intensity - smoothed_volume
            )
            smoothed_volume = max(0.0, min(100.0, smoothed_volume))
            midi_volume = int(round(smoothed_volume * 127.0 / 100.0))

            # Audio state machine:
            # - no bow => note off
            # - bow + valid string => play/sustain selected note
            # - string changes during bow => swap notes cleanly
            desired_note = (
                STRING_MIDI_NOTES[current_string]
                if bowing and current_string is not None
                else None
            )

            if desired_note != active_note:
                if active_note is not None:
                    synth.pitch_bend(0, 8192)
                    synth.noteoff(0, active_note)
                    active_note = None
                    last_pitch_bend = 8192
                    vib_angle = 0.0

                if desired_note is not None:
                    synth.cc(0, 7, max(1, midi_volume))
                    synth.pitch_bend(0, 8192)
                    synth.noteon(0, desired_note, NOTE_VELOCITY)
                    active_note = desired_note
                    last_volume_sent = max(1, midi_volume)
                    last_pitch_bend = 8192
                    vib_angle = 0.0

            if active_note is not None:
                volume_to_send = max(1, midi_volume)
                if volume_to_send != last_volume_sent:
                    synth.cc(0, 7, volume_to_send)
                    last_volume_sent = volume_to_send
                if abs(bend_value - last_pitch_bend) >= PITCH_BEND_UPDATE_EPSILON:
                    synth.pitch_bend(0, bend_value)
                    last_pitch_bend = bend_value

            now = time.monotonic()
            if now - last_status >= STATUS_INTERVAL_SECONDS:
                if current_string is None:
                    string_label = "NO STRING"
                    note_label = "—"
                else:
                    string_label = STRING_NAMES[current_string]
                    note_label = f"MIDI {STRING_MIDI_NOTES[current_string]}"

                bow_label = "BOWING" if bowing else "RESTING"
                vib_label = "VIB" if vibrato_active else "---"
                print(
                    f"\r{string_label:<23} {smoothed_roll:>7.1f}° "
                    f"{bow_label:>9} {midi_volume:>6}/127 "
                    f"{vib_label:>4} {bend_cents:+6.1f}c  {note_label:<10}",
                    end="",
                    flush=True
                )
                last_status = now

    except KeyboardInterrupt:
        print("\n\nStopping violin controller...")
    except serial.SerialException as exc:
        print(f"\nBluetooth serial error: {exc}")
    except Exception as exc:
        print(f"\nController error: {exc}")
        raise
    finally:
        if synth is not None:
            try:
                synth.pitch_bend(0, 8192)
                if active_note is not None:
                    synth.noteoff(0, active_note)
                synth.delete()
            except Exception:
                pass
        try:
            ser.close()
        except Exception:
            pass
        print("Serial connection closed. Any active note has been released.")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
