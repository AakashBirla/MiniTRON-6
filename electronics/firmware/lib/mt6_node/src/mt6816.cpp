#include "mt6816.h"
#include "mt6_angle.h"
namespace mt6 {
uint8_t MT6816::reg(uint8_t address) {
  digitalWrite(cs_, LOW);                                     // at least 100 ns before the first clock edge
  uint16_t r = spi_.transfer16(uint16_t(0x8000 | (uint16_t(address) << 8)));
  digitalWrite(cs_, HIGH);
  return uint8_t(r);
}
bool MT6816::read(uint16_t &angle14, bool &no_magnet) {
  spi_.beginTransaction(set_);
  uint8_t hi = reg(0x03), lo = reg(0x04);
  spi_.endTransaction();
  uint16_t w = uint16_t(hi << 8 | lo);
  angle14 = w >> 2; no_magnet = w & 0x02;
  // An unplugged cable reads all ones or all zeros. All zeros has valid parity, and the axis
  // code catches that case.
  return !__builtin_parity(w) && w != 0xFFFF;
}
bool MT6816::begin() {
  pinMode(cs_, OUTPUT); digitalWrite(cs_, HIGH);
  spi_.begin(sck_, miso_, mosi_, -1);                         // chip select is driven by hand
  pinMode(miso_, INPUT_PULLUP);                               // a broken wire then reads 0xFFFF
  delay(20);                                                  // 16 ms power-up time
  int good = 0; bool nm = false; uint16_t a;
  for (int i = 0; i < 20; i++) { bool n; if (read(a, n)) good++; nm |= n; delay(1); }
  if (good < 18) return false;
  Sensor::init();
  return !nm;
}
float MT6816::getSensorAngle() {
  uint16_t a; bool nm;
  if (!read(a, nm)) { errors_++; if (bad_ < 255) bad_++; return -1; }
  magnet_ = nm ? uint8_t(magnet_ < 255 ? magnet_ + 1 : 255) : 0;
  float x = a * (TWO_PI_F / 16384);
  if (last_ >= 0 && fabsf(wrap_pi(x - last_)) > max_step && jumps_ < 3) {   // the two registers were read around a change
    jumps_++; errors_++; if (bad_ < 255) bad_++;
    return -1;
  }
  jumps_ = 0; bad_ = 0; last_ = x;
  return x;
}
}  // namespace mt6
