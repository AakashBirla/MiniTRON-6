// Rotor angle to gearbox angle. The encoder sits on the rotor, so it repeats every 360/5.5 = 65.5
// degrees of the joint. The thigh and shin ranges are 81.4 degrees: near both ends of the range one
// rotor reading fits two joint angles. Homing against the stop removes the doubt.
#pragma once
#include <math.h>
#include "mt6_design.h"
namespace mt6 {
constexpr float TWO_PI_F = 6.28318531f;
inline float wrap_pi(float a) { a = fmodf(a + TWO_PI_F / 2, TWO_PI_F); return (a < 0 ? a + TWO_PI_F : a) - TWO_PI_F / 2; }

struct TurnResolver {
  float home_rotor = 0;     // rotor angle stored at commissioning with the joint on its stop, 0..2pi
  float home_output = 0;    // joint angle of that stop
  float sign = 1;           // +1 or -1, encoder direction against the joint convention
  float offset = 0;         // rotor turns resolved at homing
  bool homed = false;

  // Called with the joint resting on the stop. rotor is the continuous rotor angle.
  // Fails when the single-turn angle does not match the stored one: wrong stop, slipped magnet,
  // an obstacle or a changed motor.
  bool home(float rotor, float tolerance_output, float *error_output = nullptr) {
    float e = wrap_pi(rotor - home_rotor);
    if (error_output) *error_output = sign * e / RATIO;
    homed = fabsf(e) <= tolerance_output * RATIO;
    if (homed) offset = rotor - e;                         // rotor angle that corresponds to home_output
    return homed;
  }
  float output(float rotor) const { return home_output + sign * (rotor - offset) / RATIO; }

  // Joint angles inside [lo, hi] that explain one single-turn reading. Returns 0, 1 or 2.
  int candidates(float rotor_single, float lo, float hi, float out[2]) const {
    int n = 0; float e = wrap_pi(rotor_single - home_rotor);
    for (int k = -3; k <= 3 && n < 2; k++) {
      float q = home_output + sign * (e + k * TWO_PI_F) / RATIO;
      if (q >= lo - 0.001f && q <= hi + 0.001f) out[n++] = q;
    }
    return n;
  }
};
}  // namespace mt6
