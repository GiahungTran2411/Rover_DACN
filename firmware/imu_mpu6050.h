#pragma once
#include <Wire.h>
#include "config.h"

class Mpu6050 {
public:
  float gx = 0, gy = 0, gz = 0;     // rad/s, đã trừ bias; gz đã nhân IMU_YAW_SIGN (quay trái = dương)
  float ax = 0, ay = 0, az = 0;     // m/s^2
  float yaw = 0;                    // rad, [-pi, pi]
  bool ok = false;

  bool begin() {
    Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, 400000);
    uint8_t who = readReg(0x75);
    if (who == 0x00 || who == 0xFF) { ok = false; return false; }   // không thấy chip
    writeReg(0x6B, 0x01); delay(100);                       // thoát sleep, clock = PLL gyro X
    writeReg(0x1A, 0x03);                                   // DLPF ~44 Hz
    writeReg(0x1B, 0x08);                                   // gyro ±500 dps (65.5 LSB/dps)
    writeReg(0x1C, 0x08);                                   // accel ±4 g (8192 LSB/g)
    delay(50);
    ok = true; return true;
  }

  // Giữ xe đứng yên khi gọi (~2 s). Trả về độ lệch gyro Z (rad/s) để in kiểm tra.
  float calibrate(int n = 500) {
    double sx = 0, sy = 0, sz = 0; int cnt = 0;
    for (int i = 0; i < n; i++) {
      float a[3], g[3];
      if (readRaw(a, g)) { sx += g[0]; sy += g[1]; sz += g[2]; cnt++; }
      delay(4);
    }
    if (cnt) { bx = sx / cnt; by = sy / cnt; bz = sz / cnt; }
    yaw = 0;
    return bz;
  }

  // dt: giây. still: true nếu xe không được lệnh chạy (đứng yên)
  bool update(float dt, bool still) {
    float a[3], g[3];
    if (!readRaw(a, g)) return false;
    ax = a[0]; ay = a[1]; az = a[2];
    float rx = g[0] - bx, ry = g[1] - by, rz = g[2] - bz;
    if (still && fabsf(rx) < 0.03f && fabsf(ry) < 0.03f && fabsf(rz) < 0.03f) {
      bx += BIAS_RATE * rx; by += BIAS_RATE * ry; bz += BIAS_RATE * rz;   // theo dõi trôi bias khi đứng yên
      rx = ry = rz = 0;                                                     // đóng băng góc
    }
    gx = rx; gy = ry;
    gz = IMU_YAW_SIGN * rz;
    if (fabsf(gz) < 0.003f) gz = 0;                         // deadband chống trôi
    yaw += gz * dt;
    while (yaw > PI) yaw -= 2 * PI;
    while (yaw < -PI) yaw += 2 * PI;
    return true;
  }

  float biasZ() const { return bz; }

private:
  static const uint8_t ADDR = 0x68;
  static constexpr float BIAS_RATE = 0.005f;
  float bx = 0, by = 0, bz = 0;

  void writeReg(uint8_t r, uint8_t v) { Wire.beginTransmission(ADDR); Wire.write(r); Wire.write(v); Wire.endTransmission(); }
  uint8_t readReg(uint8_t r) {
    Wire.beginTransmission(ADDR); Wire.write(r); Wire.endTransmission(false);
    Wire.requestFrom((int)ADDR, 1); return Wire.available() ? Wire.read() : 0xFF;
  }
  bool readRaw(float a[3], float g[3]) {
    Wire.beginTransmission(ADDR); Wire.write(0x3B);
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom((int)ADDR, 14) != 14) return false;
    int16_t v[7];
    for (int i = 0; i < 7; i++) { uint8_t h = Wire.read(), l = Wire.read(); v[i] = (int16_t)((h << 8) | l); }
    for (int i = 0; i < 3; i++) a[i] = v[i] / 8192.0f * 9.80665f;
    for (int i = 0; i < 3; i++) g[i] = v[4 + i] / 65.5f * (PI / 180.0f);
    return true;
  }
};
