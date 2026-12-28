// MagnTek MT6816 on 4-wire SPI, mode 3, MSB first. Datasheet Rev 2.0, sections 8.6.2 to 8.6.5.
// Frame: 1 read bit, 7 address bits, 8 data bits. Register 0x03 holds angle bits 13..6, register
// 0x04 holds bits 5..0, the No_Mag_Warning bit and an even parity bit. HVPP must be tied to VDD.
#pragma once
#include <SPI.h>
#include <SimpleFOC.h>
namespace mt6 {
class MT6816 : public Sensor {
 public:
  MT6816(SPIClass &spi, int sck, int miso, int mosi, int cs, uint32_t hz) : spi_(spi), sck_(sck), miso_(miso), mosi_(mosi), cs_(cs), set_(hz, MSBFIRST, SPI_MODE3) {}
  bool begin();                                     // false when no plausible sensor answers
  bool read(uint16_t &angle14, bool &no_magnet);    // one raw read, false on a parity error
  bool failed() const { return bad_ >= 5; }         // five bad reads in a row
  bool no_magnet() const { return magnet_ >= 5; }
  uint32_t errors() const { return errors_; }
  float max_step = 0.35f;                           // rad per loop, far above what the motor can do
 protected:
  float getSensorAngle() override;                  // negative tells SimpleFOC to skip this sample
 private:
  uint8_t reg(uint8_t address);
  SPIClass &spi_;
  int sck_, miso_, mosi_, cs_;
  SPISettings set_;
  float last_ = -1;
  uint8_t bad_ = 0, magnet_ = 0, jumps_ = 0;
  uint32_t errors_ = 0;
};
}  // namespace mt6
