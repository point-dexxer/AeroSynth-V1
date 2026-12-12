/*
  AeroSynth V1 - ESP32 DevKit + MPU6050 firmware

  Serial-over-Bluetooth Classic CSV stream:
  t_ms,ax,ay,az,gx,gy,gz,pad_mask,button

  Accelerometer: m/s^2 (including gravity)
  Gyroscope: rad/s
  Pad bits: pad 1 = bit 0 ... pad 4 = bit 3
  Button: 0 released, 1 pressed

  NOTE: Reconstructed from the Python receiver's documented protocol.
  Verify wiring and test sensor axes before relying on instrument controls.
*/

#include <Arduino.h>
#include <Wire.h>
#include "BluetoothSerial.h"

#if !defined(CONFIG_BT_ENABLED) || !defined(CONFIG_BLUEDROID_ENABLED)
#error Bluetooth Classic is not enabled. Select a classic ESP32 board/core.
#endif

// ------------------------- USER-CONFIGURABLE PINS -------------------------
static const int I2C_SDA_PIN = 21;
static const int I2C_SCL_PIN = 22;
static const int PAD_PINS[4] = {25, 26, 27, 32};
static const int BUTTON_PIN = 33; // active LOW, internal pull-up
// ---------------------------------------------------------------------------

static const uint8_t MPU6050_ADDRESS = 0x68;
static const uint32_t SAMPLE_INTERVAL_US = 25000; // 40 Hz
static const float ACCEL_SCALE = 9.80665f / 16384.0f; // +/-2 g
static const float GYRO_SCALE = (PI / 180.0f) / 131.0f; // +/-250 deg/s

BluetoothSerial SerialBT;
uint32_t nextSampleUs = 0;

bool writeRegister(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(MPU6050_ADDRESS);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool readRegisters(uint8_t startReg, uint8_t *buffer, size_t length) {
  Wire.beginTransmission(MPU6050_ADDRESS);
  Wire.write(startReg);
  if (Wire.endTransmission(false) != 0) return false;
  size_t received = Wire.requestFrom((int)MPU6050_ADDRESS, (int)length, (int)true);
  if (received != length) return false;
  for (size_t i = 0; i < length; ++i) buffer[i] = Wire.read();
  return true;
}

int16_t readInt16(const uint8_t *p) {
  return (int16_t)(((uint16_t)p[0] << 8) | p[1]);
}

uint8_t readPadMask() {
  uint8_t mask = 0;
  for (int i = 0; i < 4; ++i) {
    // Assumes touch modules are active HIGH (e.g. TTP223 default mode).
    if (digitalRead(PAD_PINS[i]) == HIGH) mask |= (1U << i);
  }
  return mask;
}

bool readMpu(float &ax, float &ay, float &az,
             float &gx, float &gy, float &gz) {
  uint8_t data[14];
  if (!readRegisters(0x3B, data, sizeof(data))) return false;
  ax = readInt16(&data[0]) * ACCEL_SCALE;
  ay = readInt16(&data[2]) * ACCEL_SCALE;
  az = readInt16(&data[4]) * ACCEL_SCALE;
  // Temperature occupies bytes 6-7.
  gx = readInt16(&data[8]) * GYRO_SCALE;
  gy = readInt16(&data[10]) * GYRO_SCALE;
  gz = readInt16(&data[12]) * GYRO_SCALE;
  return true;
}

void setup() {
  for (int i = 0; i < 4; ++i) pinMode(PAD_PINS[i], INPUT);
  pinMode(BUTTON_PIN, INPUT_PULLUP);

  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  Wire.setClock(400000);

  // Wake MPU6050; select +/-2g and +/-250 degrees/second ranges.
  if (!writeRegister(0x6B, 0x00) ||
      !writeRegister(0x1C, 0x00) ||
      !writeRegister(0x1B, 0x00)) {
    while (true) delay(1000);
  }
  delay(100);

  // Bluetooth Classic SPP device name.
  SerialBT.begin("AeroSynth_V1");
  nextSampleUs = micros();
}

void loop() {
  uint32_t nowUs = micros();
  if ((int32_t)(nowUs - nextSampleUs) < 0) return;
  nextSampleUs += SAMPLE_INTERVAL_US;
  if ((int32_t)(nowUs - nextSampleUs) > (int32_t)SAMPLE_INTERVAL_US) {
    nextSampleUs = nowUs + SAMPLE_INTERVAL_US;
  }

  float ax, ay, az, gx, gy, gz;
  if (!readMpu(ax, ay, az, gx, gy, gz)) return;

  uint8_t padMask = readPadMask();
  uint8_t button = (digitalRead(BUTTON_PIN) == LOW) ? 1 : 0;

  // No header: the existing Python parser expects exactly nine CSV values.
  SerialBT.printf("%lu,%.5f,%.5f,%.5f,%.6f,%.6f,%.6f,%u,%u\n",
                  (unsigned long)millis(), ax, ay, az, gx, gy, gz,
                  padMask, button);
}
