// 1 Mbit/s CAN through the ESP32 TWAI peripheral and an SN65HVD230 transceiver.
#pragma once
#include <Arduino.h>
#include "mt6_protocol.h"
namespace mt6 {
class Can {
 public:
  bool begin(int tx, int rx, bool master);
  bool send(const Frame &f);                        // never blocks the caller
  bool receive(Frame &f, uint32_t wait_ms);
  void service();                                   // call every few ms: recovers from bus-off
  bool bus_off() const { return off_; }
  uint32_t dropped() const { return dropped_; }
 private:
  volatile bool off_ = false;
  uint32_t dropped_ = 0;
};
}  // namespace mt6
