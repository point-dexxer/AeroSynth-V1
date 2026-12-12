# Development notes

## Project state

AeroSynth V1 is an ongoing project. The integrated Python application currently cycles between Violin, Harp and Drums. Veena work and other experiments remain in the test folders and are not yet part of the integrated instrument cycle.

The repository retains standalone instrument versions, calibration utilities, diagnostics and captured calibration data to document development and support future tuning.

## ESP32 firmware

The original ESP32 `.ino` source was not present in the uploaded project. `firmware/esp32/AeroSynth_ESP32.ino` is a reconstructed implementation that follows the nine-field CSV protocol consumed by the supplied Python application. The current firmware and pin layout have been tested in the project's working setup, but the file is a reconstruction rather than a byte-for-byte recovery of the original source.

## Before changing hardware or making a release

- Confirm Bluetooth pairing and the outgoing COM port.
- Confirm that the ESP32 emits exactly nine numeric CSV fields per line.
- Confirm acceleration is in m/s² and gyroscope data is in rad/s.
- Verify touch-pad bit order and button polarity.
- Check MPU6050 axis orientation against the Python gesture mapping.
- Test each integrated instrument and confirm audio output.
- Record any changes to wiring, board/core versions or dependencies.
