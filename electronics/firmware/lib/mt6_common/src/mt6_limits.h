// Protective limits. Pure functions of their inputs so the host tests can check them.
#pragma once
#include <math.h>
#include "mt6_design.h"
namespace mt6 {
inline float clampf(float x, float lo, float hi) { return x < lo ? lo : x > hi ? hi : x; }

// I2t reservoir, same law as the training environment: full after 0.3 s at the peak, then the
// limit slides down to the continuous current. Units are equivalent DC ampere.
struct I2t {
  float peak, cont, capacity, heat;
  I2t(float peak_dc, float cont_dc, float seconds) : peak(peak_dc), cont(cont_dc), capacity((peak_dc * peak_dc - cont_dc * cont_dc) * seconds), heat(0) {}
  void update(float i_dc, float dt) { heat = clampf(heat + (i_dc * i_dc - cont * cont) * dt, 0, capacity); }
  float limit() const {                       // starts to fold back when 80 % is used
    float used = heat / capacity;
    return used < 0.8f ? peak : peak + (cont - peak) * clampf((used - 0.8f) / 0.2f, 0, 1);
  }
  float percent() const { return 100 * heat / capacity; }
};

// Winding temperature from copper loss. A second barrier next to the thermistor. Heat is collected and
// applied in 50 ms steps: at 10 kHz the single steps are smaller than the resolution of a float.
struct ThermalModel {
  float rise = 0;                             // K above ambient
  float square_time = 0, time = 0;
  void update(float i_dc, float dt) {
    square_time += i_dc * i_dc * dt; time += dt;
    if (time < 0.05f) return;
    rise += (square_time * WINDING_OHM * (1 + 0.0039f * rise) - time * rise / MOTOR_K_PER_W) / MOTOR_J_PER_K;
    square_time = time = 0;
    if (rise < 0) rise = 0;
  }
};

inline float derate(float x, float start, float stop) { return clampf((stop - x) / (stop - start), 0, 1); }

// Scale for the current command. Bus too high: only braking current is reduced, because only that
// pushes energy into the bus. Bus too low: only motoring current is reduced.
struct BusLimits { float ov_start = 18.0f, ov_full = 19.5f, uv_start = 11.0f, uv_full = 10.0f; };
inline float bus_scale(float iq, float speed, float vbus, const BusLimits &b) {
  bool braking = iq * speed < 0;
  return braking ? derate(vbus, b.ov_start, b.ov_full) : derate(-vbus, -b.uv_start, -b.uv_full);
}

// Battery protection in the master. Scales all six currents so that copper loss plus mechanical power
// stays below max_w. Currents are Iq amplitudes, speeds are gearbox outputs.
inline float power_scale(const float iq[6], const float speed[6], float max_w) {
  float mech = 0, copper = 0;
  for (int i = 0; i < 6; i++) {
    float i_dc = iq[i] * DC_PER_PHASE;
    mech += i_dc * KT_DC * RATIO * speed[i]; copper += i_dc * i_dc * WINDING_OHM;
  }
  if (mech + copper <= max_w || copper <= 0) return 1;
  return clampf((-mech + sqrtf(mech * mech + 4 * copper * max_w)) / (2 * copper), 0, 1);   // copper*s^2 + mech*s = max_w
}

// Trips after n bad samples in a row.
struct Debounce {
  int need, count;
  explicit Debounce(int n) : need(n), count(0) {}
  bool operator()(bool bad) { count = bad ? count + 1 : 0; return count >= need; }
};

// NTC to ground, series resistor to 3.3 V, measured by the ADC in millivolt.
inline float ntc_celsius(float mv, float supply_mv = 3300, float r_series = 10000, float r25 = 10000, float beta = 3950) {
  if (mv < 20 || mv > supply_mv - 20) return NAN;                       // shorted or not connected
  float r = r_series * mv / (supply_mv - mv);
  return 1.f / (1.f / 298.15f + logf(r / r25) / beta) - 273.15f;
}
}  // namespace mt6
