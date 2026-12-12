# Hardware and connections

## Controller

The current build uses a regular ESP32 DevKit with Bluetooth Classic support and an MPU6050 IMU.

## Pin map

| Device signal | ESP32 GPIO |
|---|---:|
| MPU6050 SDA | 21 |
| MPU6050 SCL | 22 |
| Touch pad 1 output | 25 |
| Touch pad 2 output | 26 |
| Touch pad 3 output | 27 |
| Touch pad 4 output | 32 |
| Button | 33 |

The pin definitions are at the top of `firmware/esp32/AeroSynth_ESP32.ino` and can be changed to match the physical wiring. The firmware reads touch-pad outputs as active HIGH and the button as active LOW with `INPUT_PULLUP`. The MPU6050 communicates over I2C at address `0x68` in the current firmware. Check the actual module's supply requirements and connect grounds together.

Use a regular ESP32 board with Bluetooth Classic SPP support; ESP32-C3 boards do not support Bluetooth Classic SPP.

## Sensor scaling and stream

The firmware configures the MPU6050 for ±2 g and ±250 degrees/second. It converts acceleration to m/s² and angular velocity to rad/s before sending the nine-field CSV record:

```text
t_ms,ax,ay,az,gx,gy,gz,pad_mask,button
```

The sample interval is configured for approximately 40 Hz. The current pin map and firmware have been tested as part of the project's working setup. If the hardware, sensor breakout, input modules or board are changed, verify I2C communication, input polarity, axis orientation and output values again.
