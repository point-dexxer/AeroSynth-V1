"""
GESTURE MUSIC CONTROLLER — DRUMS v1.4 NEGATIVE-PITCH CHARGE
ESP32-WROOM-32 + MPU6050-compatible IMU over Bluetooth COM11 + FluidSynth.

DRUM GESTURE:
  Shared no-instrument neutral posture: relative pitch/roll zero at startup calibration.
  Drum playing orientation: roll approximately -180 degrees; yaw is ignored.
  Charge: move pitch into negative angles.
  Strike: when returning through 0 degrees from the negative side, play once.
  Loudness: absolute distance from 0 to the most-negative pitch (up to -75 degrees).
  Positive overshoot after crossing 0 does not cancel the hit; it is ignored.
  A new charge can begin after the controller returns through 0 and moves negative again.

Pads: 1 Kick, 2 Snare, 3 Closed Hi-hat, 4 Low Tom.
After startup calibration, move into the drum playing posture. Roll is not used as a trigger.
Yaw is ignored.

CSV: t_ms,ax,ay,az,gx,gy,gz,pad_mask,button
Dependencies: py -m pip install pyserial numpy ahrs pyfluidsynth
"""
import math
import os
import time
from collections import deque
import numpy as np
import serial
from ahrs.filters import Madgwick

SERIAL_PORT = "COM11"
BAUD_RATE = 115200
FLUIDSYNTH_DLL_DIR = r"C:\FluidSynth\bin"
SOUNDFONT_PATH = r"C:\FluidSynth\soundfonts\GeneralUser_GS.sf2"
MADGWICK_BETA = 0.075
FILTER_NOMINAL_FREQUENCY = 100.0
BIAS_CALIBRATION_SECONDS = 25.0
MIN_BIAS_SAMPLES = 850
FLUIDSYNTH_GAIN = 0.65

# Charge/strike tuning. The -75 degree motion is the initial full-scale reference.
MAX_CHARGE_DEG = 75.0
MIN_CHARGE_DEG = 7.0       # ignore tiny accidental pitch movements
ZERO_CROSSING_DEG = 1.5    # fire when rising back through the near-zero boundary
PITCH_SMOOTHING = 0.28
PITCH_MEDIAN_WINDOW = 3
PAD_CONFIRM_SECONDS = 0.075
PAD_MASK_ALL = 0x0F
STATUS_INTERVAL_SECONDS = 0.10

# GM percussion notes: kick, acoustic snare, closed hi-hat, low tom.
DRUM_NOTES = {0: 36, 1: 38, 2: 42, 3: 45}
DRUM_NAMES = {0: "KICK", 1: "SNARE", 2: "CLOSED HI-HAT", 3: "LOW TOM"}

SENSOR_TO_MODEL = np.array([
    [0.0,  0.0, 1.0],
    [0.0, -1.0, 0.0],
    [1.0,  0.0, 0.0],
], dtype=float)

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
    # Explicitly select the General MIDI percussion bank on channel 10 (index 9).
    # Bank 128 is the standard SoundFont drum bank.
    synth.program_select(9, sfid, 128, 0)
    synth.cc(9, 7, 110)
    return synth, dll_handle



def main():
    print("=" * 72)
    print("             GESTURE MUSIC CONTROLLER — DRUMS v1.4 NEGATIVE-PITCH CHARGE")
    print("=" * 72)
    print(f"Bluetooth serial: {SERIAL_PORT} @ {BAUD_RATE}")
    print("Shared no-instrument neutral posture is the relative zero.")
    print("Drum playing orientation: roll approximately -180 degrees; yaw is ignored.")
    print("Charge by moving pitch negative; drum plays when pitch returns through 0 degrees.")
    print("Pads: 1 Kick | 2 Snare | 3 Closed Hi-hat | 4 Low Tom")
    print("Maximum charge reference: -75 degrees; positive overshoot after the hit is ignored.")
    print("\nBEFORE STARTING:")
    print("  1. Close Arduino Serial Monitor and any other program using COM11.")
    print("  2. Hold the controller in the shared NEUTRAL NO-INSTRUMENTS posture — not the drum playing posture.")
    print("  3. Keep it completely still for the 25-second calibration. This pose becomes relative zero.")
    print("  4. After calibration, move into the drum playing posture and move to the drum orientation (roll about -180 degrees), then perform the negative-pitch charge/return gesture.")
    print("  5. Press ENTER when ready; Ctrl+C exits.")
    input()

    ser = synth = dll_handle = None
    try:
        print("\nConnecting to ESP32...")
        ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=1.0)
        time.sleep(1.0)
        ser.reset_input_buffer()
        print("Loading FluidSynth percussion channel...")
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
            raise RuntimeError(f"Not enough calibration samples ({len(gyro_samples)}; need {MIN_BIAS_SAMPLES}). Check COM11.")

        gyro_array = np.asarray(gyro_samples)
        accel_array = np.asarray(accel_samples)
        gyro_bias = np.mean(gyro_array, axis=0)
        gyro_spread = float(np.max(np.std(gyro_array, axis=0)))
        accel_spread = float(np.max(np.std(accel_array, axis=0)))
        accel_norm = np.linalg.norm(accel_array, axis=1)
        gravity_ok = 8.0 <= float(np.mean(accel_norm)) <= 11.5
        if not (gyro_spread < 0.025 and accel_spread < 0.35 and gravity_ok):
            raise RuntimeError(
                "Startup calibration was not sufficiently still. "
                f"(gyro spread {gyro_spread:.4f}, accel spread {accel_spread:.3f}, "
                f"mean accel magnitude {np.mean(accel_norm):.2f} m/s^2)"
            )
        print("Gyro bias captured: " + " / ".join(f"{x:+.4f}" for x in gyro_bias) + " rad/s")

        first_after = None
        while first_after is None:
            first_after = parse_sensor_line(ser.readline())
        filt = Madgwick(frequency=FILTER_NOMINAL_FREQUENCY, beta=MADGWICK_BETA)
        q = initialize_quaternion_from_accel(first_after["acc"])
        q_zero = q.copy()  # shared no-instrument neutral pose becomes relative zero for drums
        last_ms = first_after["t_ms"]

        pitch_history = deque(maxlen=PITCH_MEDIAN_WINDOW)
        smooth_pitch = None
        previous_pitch = 0.0
        charge_active = False
        max_negative_pitch = 0.0
        raw_pad_mask = None
        raw_pad_since = time.monotonic()
        stable_pad_mask = 0
        last_status = 0.0
        print("\n" + "=" * 72)
        print("DRUMS READY — roll about -180 degrees; charge negative, return through 0 degrees to strike.")
        print("One hit per charge. Positive overshoot after crossing zero does not cancel the hit.")
        print("=" * 72)

        while True:
            sample = parse_sensor_line(ser.readline())
            now = time.monotonic()
            if sample is None:
                continue

            incoming = sample["pads"]
            if incoming != raw_pad_mask:
                raw_pad_mask = incoming
                raw_pad_since = now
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

            q_rel = q_multiply(q_conjugate(q_zero), q)
            sensor_matrix = q_to_matrix(q_rel)
            model_matrix = SENSOR_TO_MODEL @ sensor_matrix @ SENSOR_TO_MODEL.T
            rel_q = matrix_to_quaternion(model_matrix)
            roll_deg, pitch_deg, yaw_deg = q_to_euler(rel_q)
            pitch_deg = wrap_signed(pitch_deg)
            pitch_history.append(pitch_deg)
            anchor = pitch_history[-1]
            unwrapped = [anchor + circular_delta(v, anchor) for v in pitch_history]
            median_pitch = wrap_signed(float(np.median(unwrapped)))
            if smooth_pitch is None:
                smooth_pitch = median_pitch
            else:
                smooth_pitch = wrap_signed(smooth_pitch + PITCH_SMOOTHING * circular_delta(median_pitch, smooth_pitch))

            # Charge only on the negative side. Track the most-negative pitch.
            if smooth_pitch <= -MIN_CHARGE_DEG:
                if not charge_active:
                    charge_active = True
                    max_negative_pitch = smooth_pitch
                else:
                    max_negative_pitch = min(max_negative_pitch, smooth_pitch)

            # Trigger once when rising from negative charge back through zero.
            # The current sample may already be positive (hand overshoot); that
            # does not cancel the strike. Clearing charge_active prevents duplicates.
            if charge_active and previous_pitch < -ZERO_CROSSING_DEG <= smooth_pitch:
                if stable_pad_mask:
                    pad_index = next((i for i in range(4) if stable_pad_mask & (1 << i)), None)
                    if pad_index is not None:
                        charge = min(MAX_CHARGE_DEG, max(0.0, abs(max_negative_pitch)))
                        strength = max(0.0, min(1.0, charge / MAX_CHARGE_DEG))
                        velocity = int(round(35 + strength * 92))
                        note = DRUM_NOTES[pad_index]
                        # Percussion samples are one-shots: do not send a short
                        # note-off, which can choke/cut off the drum sample.
                        synth.noteon(9, note, velocity)
                        print(f"DRUM HIT | {DRUM_NAMES[pad_index]} | peak {max_negative_pitch:.1f}° | velocity {velocity}")
                    else:
                        print(f"STRIKE IGNORED | no pad selected | peak {max_negative_pitch:.1f}°")
                else:
                    print(f"STRIKE IGNORED | no pad selected | peak {max_negative_pitch:.1f}°")
                charge_active = False
                max_negative_pitch = 0.0

            previous_pitch = smooth_pitch
            if now - last_status >= STATUS_INTERVAL_SECONDS:
                pads = [str(i + 1) for i in range(4) if stable_pad_mask & (1 << i)]
                state = f"CHARGING peak {max_negative_pitch:.1f}°" if charge_active else "READY"
                print(f"\r{state:<23} pitch {smooth_pitch:>7.1f}° | roll {roll_deg:>7.1f}° | pads {','.join(pads) or '-':<7} | yaw ignored", end="", flush=True)
                last_status = now

    except KeyboardInterrupt:
        print("\n\nStopping drum controller...")
    except Exception as exc:
        print(f"\nController error: {exc}")
    finally:
        if synth is not None:
            try: synth.delete()
            except Exception: pass
        if ser is not None:
            try: ser.close()
            except Exception: pass
        print("Serial connection closed; drum controller stopped.")


if __name__ == "__main__":
    main()
