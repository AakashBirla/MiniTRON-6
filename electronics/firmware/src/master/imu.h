// MPU-6050 family on I2C, 400 kHz, address 0x68 (AD0 low). Registers from the InvenSense register
// map RM-MPU-6000A: filter setting 1 gives 188 Hz gyro and 184 Hz accelerometer bandwidth with about 2 ms delay.
#pragma once
#include <Arduino.h>
#include <Wire.h>
#include "mt6_imu_filter.h"

class Imu {
 public:
  mt6::Vec3 gyro = {0, 0, 0}, accel = {0, 0, 1};        // body frame, rad/s and g
  bool calibrated = false;
  uint8_t chip = 0;

  bool begin(int sda, int scl) {
    Wire.begin(sda, scl, 400000); Wire.setTimeOut(3); delay(50);
    write(0x6B, 0x80); delay(100);                       // reset
    write(0x6B, 0x01); delay(20);                        // clock from the X gyro
    write(0x1A, 1); write(0x19, 0);                      // filter 1, 1 kHz samples
    write(0x1B, 2 << 3); write(0x1C, 2 << 3);            // +-1000 deg/s, +-8 g
    write(0x1D, 1);                                      // accelerometer filter of the MPU-6500, ignored by the 6050
    uint8_t v;
    if (!read(0x75, &chip, 1) || !read(0x1B, &v, 1)) return false;
    return v == (2 << 3);                                // the setting reads back: a real chip is there
  }
  bool update() {
    uint8_t b[14];
    if (!read(0x3B, b, 14)) { if (bad_ < 255) bad_++; return false; }
    bool same = !memcmp(b, last_, 14); memcpy(last_, b, 14);
    bad_ = same ? uint8_t(bad_ < 255 ? bad_ + 1 : 255) : 0;   // a frozen chip repeats itself, noise never does
    auto s = [&](int i) { return float(int16_t(b[i] << 8 | b[i + 1])); };
    // The chip's own axes: X along the arrow, Y left, Z out of the parts side. The CAD places the arrow
    // forward and the parts side up. A different mounting is corrected here and nowhere else.
    accel = {s(0) / 4096, s(2) / 4096, s(4) / 4096};
    const float k = 0.0174532925f / 32.8f;
    gyro = {s(8) * k - bias_.x, s(10) * k - bias_.y, s(12) * k - bias_.z};
    if (!calibrated) calibrate();
    return true;
  }
  bool ok() const { return bad_ < 10; }

 private:
  // Gyro zero: one second without movement, repeated until it succeeds.
  void calibrate() {
    if (!n_) { sum_ = {0, 0, 0}; lo_ = hi_ = gyro; }
    sum_.x += gyro.x; sum_.y += gyro.y; sum_.z += gyro.z; n_++;
    lo_ = {fminf(lo_.x, gyro.x), fminf(lo_.y, gyro.y), fminf(lo_.z, gyro.z)};
    hi_ = {fmaxf(hi_.x, gyro.x), fmaxf(hi_.y, gyro.y), fmaxf(hi_.z, gyro.z)};
    if (n_ < 400) return;
    bool still = hi_.x - lo_.x < 0.06f && hi_.y - lo_.y < 0.06f && hi_.z - lo_.z < 0.06f;
    if (still) { bias_ = {sum_.x / n_, sum_.y / n_, sum_.z / n_}; calibrated = true; }
    n_ = 0;
  }
  bool write(uint8_t r, uint8_t v) { Wire.beginTransmission(0x68); Wire.write(r); Wire.write(v); return Wire.endTransmission() == 0; }
  bool read(uint8_t r, uint8_t *b, int n) {
    Wire.beginTransmission(0x68); Wire.write(r);
    if (Wire.endTransmission(false) != 0 || Wire.requestFrom(0x68, n) != n) return false;
    for (int i = 0; i < n; i++) b[i] = uint8_t(Wire.read());
    return true;
  }
  mt6::Vec3 bias_ = {0, 0, 0}, sum_ = {0, 0, 0}, lo_ = {0, 0, 0}, hi_ = {0, 0, 0};
  int n_ = 0;
  uint8_t bad_ = 0, last_[14] = {0};
};
