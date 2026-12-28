// ADC count -> millivolt -> ampere. The ESP32 ADC bends above about 2.45 V, so the board code fills
// a table from the factory eFuse curve once at boot and this class interpolates in it.
#pragma once
#include <stdint.h>
namespace mt6 {
struct AdcCurve {
  static constexpr int STEP = 64, N = 65;
  float mv[N];
  float operator()(uint16_t raw) const {
    int i = raw / STEP; if (i > N - 2) i = N - 2;
    return mv[i] + (mv[i + 1] - mv[i]) * float(raw - i * STEP) / STEP;
  }
};
struct PhaseCal {
  float zero_mv = 1650;          // measured at every start with zero current
  float gain_pos = 1, gain_neg = 1;   // from the bench calibration, 1 = nominal
  float sign = 1;                // +1 or -1, which way round the amplifier sits. Found by the align command
  float amps(float mv, float mv_per_amp) const {
    float i = sign * (mv - zero_mv) / mv_per_amp;
    return i * (i >= 0 ? gain_pos : gain_neg);
  }
};
// i[k][s]: current shown by sensor s while phase k is driven against the other two. Finds the sign of both
// sensors and checks that the undriven sensor shows about minus half of the driven current.
inline bool align_signs(const float i[2][2], float &sign_a, float &sign_b) {
  sign_a = i[0][0] < 0 ? -1.f : 1.f; sign_b = i[1][1] < 0 ? -1.f : 1.f;
  float da = i[0][0] * sign_a, db = i[1][1] * sign_b;
  if (!(da > 0.8f) || !(db > 0.8f)) return false;
  float ra = i[0][1] * sign_b / da, rb = i[1][0] * sign_a / db;
  return ra < -0.3f && ra > -0.7f && rb < -0.3f && rb > -0.7f;
}
// Largest positive current that stays below a voltage.
constexpr float range_pos(float shunt_ohm, float gain, float top_mv) { return (top_mv - 1650.f) / 1000.f / (shunt_ohm * gain); }
}  // namespace mt6
