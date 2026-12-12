# AeroSynth V1

**Project status: Ongoing**

AeroSynth V1 is an ongoing gesture-controlled digital musical instrument project built around an ESP32, an MPU6050 motion sensor, touch inputs and a Python audio engine. It translates hand and arm movements into musical controls, allowing one motion-sensing controller to operate multiple virtual instruments.

The ESP32 streams motion and input data to a Python application over Bluetooth Classic. The application processes the sensor data and generates instrument sounds through FluidSynth.

## Current implementation

The integrated application in `src/AeroSynth_V1.py` currently supports three instruments:

- **Violin:** roll selects strings, gyroscope X detects bowing, and touch-pad combinations select Sargam notes. Bow intensity controls volume.
- **Harp:** relative yaw selects notes and touch pads select octaves. Multiple pads can be used for octave-spread chords.
- **Drums:** pitch movement charges a strike; returning through the strike plane triggers a drum sound. Touch pads select drum sounds.

Standalone instrument versions, calibration utilities, sensor diagnostics and Veena experiments are retained in `tests/`. Veena is experimental and is not yet part of the integrated instrument cycle.

## Hardware

- ESP32 DevKit with Bluetooth Classic support (ESP32-WROOM-32 class board)
- MPU6050 inertial measurement unit (IMU)
- Four digital touch-pad outputs
- One push button
- Suitable power supply and wiring

### Reference pin connections

| Signal | ESP32 pin |
|---|---:|
| MPU6050 SDA | GPIO 21 |
| MPU6050 SCL | GPIO 22 |
| Touch pad 1 | GPIO 25 |
| Touch pad 2 | GPIO 26 |
| Touch pad 3 | GPIO 27 |
| Touch pad 4 | GPIO 32 |
| Instrument button | GPIO 33 |

The pin assignments are defined near the top of `firmware/esp32/AeroSynth_ESP32.ino` and can be changed to match another compatible wiring layout. The current firmware assumes active-HIGH touch-pad outputs and an active-LOW button using the ESP32 internal pull-up. Connect the MPU6050 and ESP32 grounds together and check the module's power requirements before wiring.

Use a regular ESP32 board with Bluetooth Classic SPP support. ESP32-C3 boards do not support Bluetooth Classic SPP.

## Data protocol

The firmware sends one comma-separated line per sample over Bluetooth Classic, without a header:

```text
t_ms,ax,ay,az,gx,gy,gz,pad_mask,button
```

- `t_ms`: ESP32 uptime in milliseconds
- `ax`, `ay`, `az`: acceleration in m/s², including gravity
- `gx`, `gy`, `gz`: angular velocity in rad/s
- `pad_mask`: four-bit touch-pad mask; pad 1 is bit 0 and pad 4 is bit 3
- `button`: `0` released, `1` pressed

The firmware is configured for approximately 40 samples per second. The Python application currently defaults to `COM11` at `115200` baud; change `SERIAL_PORT` in `src/AeroSynth_V1.py` to the outgoing Bluetooth serial port assigned by Windows.

## Software requirements

- Python 3.10 or newer recommended
- Arduino IDE with an ESP32 board package
- FluidSynth installed on Windows, with its DLL directory available to the Python process
- A compatible SoundFont file (the source currently points to GeneralUser GS)
- Python packages listed in `requirements.txt`

## Setup

1. Install Python and the Arduino IDE.
2. Install ESP32 board support in Arduino IDE and select a Bluetooth Classic-capable ESP32 board.
3. Install FluidSynth and obtain a compatible SoundFont.
4. Install the Python dependencies from the repository root:

   ```bash
   py -m pip install -r requirements.txt
   ```

5. Open `firmware/esp32/AeroSynth_ESP32.ino` in Arduino IDE, select the board and USB upload port, then upload the firmware.
6. Pair Windows with the Bluetooth device named `AeroSynth_V1`. Find the outgoing Bluetooth serial COM port in Windows and update `SERIAL_PORT` in `src/AeroSynth_V1.py` if it is not `COM11`.
7. Update `FLUIDESYNTH_DLL_DIR` and `SOUNDFONT_PATH` near the top of `src/AeroSynth_V1.py` to match the local FluidSynth and SoundFont locations.
8. Run the application from the repository root:

   ```bash
   py src/AeroSynth_V1.py
   ```

Keep the controller still in its shared neutral, no-instrument posture during the application's 25-second startup calibration. Close Arduino Serial Monitor and any other program using the Bluetooth COM port before launching the Python application.

## Controls

The physical button cycles through the integrated instruments in this order: **Violin → Harp → Drums**. See [`docs/controls.md`](docs/controls.md) for the current gesture mapping and [`docs/hardware.md`](docs/hardware.md) for wiring details.

## Repository structure

```text
AeroSynth-V1/
├── README.md
├── requirements.txt
├── .gitignore
├── src/
│   ├── AeroSynth_V1.py
│   └── instruments/
├── firmware/
│   └── esp32/
├── tests/
│   ├── instruments/
│   ├── diagnostics/
│   ├── calibration/
│   └── data/
├── assets/
└── docs/
```

## Development roadmap

AeroSynth V1 is still under development. Current and potential next steps include:

- Continue refining gesture detection, calibration and instrument response.
- Develop the Veena prototype and evaluate its integration into the main application.
- Explore overlapping notes and more expressive note transitions.
- Revisit additional instrument prototypes, including brass and wind instruments.
- Improve setup documentation and add demonstration media.

These are development goals, not features currently promised by the integrated application.

## Development files

The `tests/` directory intentionally retains useful experimental instrument versions, sensor diagnostics, calibration scripts and recorded CSV/JSON data. These files document the development process; they are not all required to run the main application. The separate files in `src/instruments/` are standalone instrument implementations/reference versions, while `src/AeroSynth_V1.py` is the integrated application.

The `assets/` directory currently contains project photographs. Demonstration videos, audio samples and diagrams can be added as they become available.

## License

No license has been added yet. Until a license is chosen and included, the repository should not be presented as open-source software with reuse permissions.
