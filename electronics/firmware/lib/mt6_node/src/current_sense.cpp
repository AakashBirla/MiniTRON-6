#include "current_sense.h"
#include <esp_adc_cal.h>
#include <current_sense/hardware_specific/esp32/esp32_adc_driver.h>   // fast register-level adcRead()
namespace mt6 {
static AdcCurve make_curve(adc_unit_t unit) {
  esp_adc_cal_characteristics_t c; AdcCurve t;
  esp_adc_cal_characterize(unit, ADC_ATTEN_DB_12, ADC_WIDTH_BIT_12, 1100, &c);
  for (int i = 0; i < AdcCurve::N; i++) { int raw = i * AdcCurve::STEP; t.mv[i] = esp_adc_cal_raw_to_voltage(raw > 4095 ? 4095 : raw, &c); }
  return t;
}
const AdcCurve &ShuntSense::curve(int unit) {
  static const AdcCurve a = make_curve(ADC_UNIT_1), b = make_curve(ADC_UNIT_2);
  return unit == 1 ? a : b;
}
float adc_millivolt(int pin) { return ShuntSense::curve(digitalPinToAnalogChannel(pin) > 9 ? 2 : 1)(adcRead(pin)); }

int ShuntSense::init() {
  curve(1); __adcAttachPin(uint8_t(pa_)); __adcAttachPin(uint8_t(pb_));
  double s[2] = {0, 0}; const int n = 2000;
  for (int i = 0; i < n; i++) { s[0] += adc_millivolt(pa_); s[1] += adc_millivolt(pb_); delayMicroseconds(100); }
  zero_ok = true;
  for (int i = 0; i < 2; i++) { cal[i].zero_mv = float(s[i] / n); zero_ok &= fabsf(cal[i].zero_mv - 1650) < 150; }
  initialized = true;
  return zero_ok;
}
PhaseCurrent_s ShuntSense::getPhaseCurrents() {
  last_mv[0] = adc_millivolt(pa_); last_mv[1] = adc_millivolt(pb_);
  last.a = cal[0].amps(last_mv[0], mv_per_a_); last.b = cal[1].amps(last_mv[1], mv_per_a_); last.c = 0;
  return last;                                      // c = 0 tells SimpleFOC to use the two-sensor transform
}
// Drive phase A against B and C, then B against A and C. The driven phase must show the largest
// current and the other sensor about minus half of it, after the direction of each amplifier is taken
// into account. Anything else means a wrong pin map, a bad shunt joint or an open phase. The order of
// the motor wires does not matter: shunts and outputs sit on the same board.
int ShuntSense::driverAlign(float volts) {
  if (skip_align) return 1;
  float i[2][2];
  cal[0].sign = cal[1].sign = 1;
  for (int k = 0; k < 2; k++) {
    driver->setPwm(k == 0 ? volts : 0, k == 1 ? volts : 0, 0); delay(150);
    float a = 0, b = 0;
    for (int n = 0; n < 200; n++) { PhaseCurrent_s c = getPhaseCurrents(); a += c.a / 200; b += c.b / 200; delayMicroseconds(200); }
    driver->setPwm(0, 0, 0); delay(100);
    i[k][0] = a; i[k][1] = b;
    SimpleFOCDebug::print(k ? "ALIGN B: " : "ALIGN A: "); SimpleFOCDebug::print(a); SimpleFOCDebug::print(" / "); SimpleFOCDebug::println(b);
  }
  return align_signs(i, cal[0].sign, cal[1].sign);
}
}  // namespace mt6
