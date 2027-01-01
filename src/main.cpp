// Golf swing sensor - milestone 0 and 1
// Reads the IMU at 500 Hz and streams it over USB as CSV.
// No libraries needed, I just talk to the registers with Wire.
//
// Wiring (ESP32-C3):  VCC -> 3V3, GND -> GND, SDA -> GPIO6,
//                     SCL -> GPIO7, AD0 -> GND

#include <Arduino.h>
#include <Wire.h>

const int SDA_PIN = 6;
const int SCL_PIN = 7;
const uint8_t IMU_ADDR = 0x68;

const uint32_t SAMPLE_PERIOD_US = 2000;   // 500 Hz

// widest ranges so a fast swing clips as little as possible
const float ACC_LSB_PER_G = 2048.0f;      // +-16 g
const float GYRO_LSB_PER_DPS = 16.4f;     // +-2000 deg/s

float gyroBias[3] = {0, 0, 0};
uint32_t nextSample = 0;

void writeReg(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(IMU_ADDR);
  Wire.write(reg);
  Wire.write(value);
  Wire.endTransmission();
}

bool readRegs(uint8_t reg, uint8_t *buf, uint8_t len) {
  Wire.beginTransmission(IMU_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(IMU_ADDR, len) != len) return false;
  for (uint8_t i = 0; i < len; i++) buf[i] = Wire.read();
  return true;
}

// raw order is ax, ay, az, temperature, gx, gy, gz
bool readImu(int16_t *acc, int16_t *gyro) {
  uint8_t b[14];
  if (!readRegs(0x3B, b, 14)) return false;
  for (int i = 0; i < 3; i++) {
    acc[i] = (int16_t)((b[2 * i] << 8) | b[2 * i + 1]);
    gyro[i] = (int16_t)((b[8 + 2 * i] << 8) | b[9 + 2 * i]);
  }
  return true;
}

void setupImu() {
  uint8_t id = 0;
  while (!readRegs(0x75, &id, 1)) {
    Serial.println("# IMU not responding, check the wiring");
    delay(1000);
  }
  // 0x68 = MPU6050, 0x70 = MPU6500, 0x71 = MPU9250
  Serial.printf("# WHO_AM_I = 0x%02X\n", id);

  writeReg(0x6B, 0x80);   // reset
  delay(100);
  writeReg(0x6B, 0x01);   // wake up, use gyro clock
  delay(50);
  writeReg(0x1A, 0x01);   // low pass filter, about 185 Hz
  writeReg(0x19, 0x01);   // 1 kHz / (1 + 1) = 500 Hz
  writeReg(0x1B, 0x18);   // gyro +-2000 deg/s
  writeReg(0x1C, 0x18);   // accel +-16 g
  if (id == 0x70 || id == 0x71) {
    writeReg(0x1D, 0x01); // the newer chips have a separate accel filter
  }
  delay(100);
}

void calibrateGyro() {
  // keep it dead still while this runs (about 2 seconds)
  Serial.println("# Calibrating gyro, keep still...");
  const int N = 1000;
  float sum[3] = {0, 0, 0};
  int good = 0;
  int16_t acc[3], gyro[3];
  for (int n = 0; n < N; n++) {
    if (readImu(acc, gyro)) {
      for (int i = 0; i < 3; i++) sum[i] += gyro[i];
      good++;
    }
    delay(2);
  }
  if (good > 0) {
    for (int i = 0; i < 3; i++) gyroBias[i] = sum[i] / good;
  }
  Serial.println("# Done");
}

void setup() {
  Serial.begin(921600);
  delay(2000);            // give the USB port time to show up
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);
  setupImu();
  calibrateGyro();
  Serial.println("# t_us,ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps,clipped");
  nextSample = micros();
}

void loop() {
  if ((int32_t)(micros() - nextSample) < 0) return;
  uint32_t now = micros();
  nextSample += SAMPLE_PERIOD_US;
  // if we fell far behind (PC not reading), don't try to catch up
  if ((int32_t)(now - nextSample) > 20000) nextSample = now;

  int16_t acc[3], gyro[3];
  if (!readImu(acc, gyro)) return;

  // flag samples that hit the sensor's limit
  int clipped = 0;
  for (int i = 0; i < 3; i++) {
    if (abs((int)acc[i]) >= 32700 || abs((int)gyro[i]) >= 32700) clipped = 1;
  }

  Serial.printf("%lu,%.3f,%.3f,%.3f,%.2f,%.2f,%.2f,%d\n",
                (unsigned long)now,
                acc[0] / ACC_LSB_PER_G,
                acc[1] / ACC_LSB_PER_G,
                acc[2] / ACC_LSB_PER_G,
                (gyro[0] - gyroBias[0]) / GYRO_LSB_PER_DPS,
                (gyro[1] - gyroBias[1]) / GYRO_LSB_PER_DPS,
                (gyro[2] - gyroBias[2]) / GYRO_LSB_PER_DPS,
                clipped);
}