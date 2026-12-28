// Two in-line shunts (phases A and B) with INA240A2 amplifiers, read by the ESP32 ADC1.
// SimpleFOC's own InlineCurrentSense assumes a perfectly straight ADC (raw * 3.3 / 4095). This class
// uses the factory eFuse curve plus a per-board zero and gain, which matters with 1 mOhm shunts:
// 1 A is only 50 mV.
#pragma once
#include <SimpleFOC.h>
#include "mt6_current_cal.h"
namespace mt6 {
class ShuntSense : public CurrentSense {
 public:
  ShuntSense(int pin_a, int pin_b, float shunt_ohm) : pa_(pin_a), pb_(pin_b), mv_per_a_(shunt_ohm * 50.f * 1000.f) {}
  int init() override;                              // measures the zero, phases must be shorted and still
  int driverAlign(float volts) override;            // checks that each sensor belongs to its phase and sign
  PhaseCurrent_s getPhaseCurrents() override;
  PhaseCal cal[2];
  PhaseCurrent_s last = {0, 0, 0};
  float last_mv[2] = {0, 0};
  bool zero_ok = false;
  static const AdcCurve &curve(int unit);           // unit 1 or 2
 private:
  int pa_, pb_;
  float mv_per_a_;
};
float adc_millivolt(int pin);                       // ADC1 or ADC2 pin, factory curve applied
}  // namespace mt6
