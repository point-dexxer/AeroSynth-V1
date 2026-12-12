# Instrument controls

This document summarizes the controls implemented in the unified Python application. Gesture thresholds and calibration values are defined in `src/AeroSynth_V1.py`.

## Shared inputs

- Four touch pads are encoded in `pad_mask`.
- Pad 1 corresponds to bit 0, pad 2 to bit 1, pad 3 to bit 2 and pad 4 to bit 3.
- The physical button cycles the active instrument: Violin → Harp → Drums.

## Violin

- Roll selects one of five strings.
- Corrected gyroscope X detects bow movement.
- Touch-pad combinations select Sargam notes.
- Bow intensity controls volume.

## Harp

- Relative yaw selects one of eight C-major scale positions.
- Touch pads select octaves 3–6.
- Multiple pads can produce octave-spread chords.

## Drums

- Negative pitch movement charges a strike.
- Returning through the strike plane triggers a drum hit.
- Peak charge controls velocity.
- Touch pads select the drum sound.

Veena and other prototypes are currently retained as experiments under `tests/`; they are not selected by the integrated application's instrument cycle.
