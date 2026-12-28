// Gravity-vector filter. The gyro rotates the last gravity estimate, the accelerometer pulls it back
// slowly, and only while the measured acceleration is close to 1 g. Body frame: x forward, y left, z up.
#pragma once
#include <math.h>
namespace mt6 {
struct Vec3 { float x, y, z; };
struct GravityFilter {
  Vec3 g = {0, 0, -1};                 // direction of gravity in the body frame, upright = (0, 0, -1)
  float time_constant = 1.0f;          // s, larger trusts the gyro more. TUNE on the robot
  bool ready = false;
  void update(Vec3 w, Vec3 a, float dt) {   // rad/s, any unit proportional to g (reads +1 on z at rest)
    float n = sqrtf(a.x * a.x + a.y * a.y + a.z * a.z);
    if (!ready) { if (n > 0.5f && n < 1.5f) { g = {-a.x / n, -a.y / n, -a.z / n}; ready = true; } return; }
    Vec3 d = {-(w.y * g.z - w.z * g.y), -(w.z * g.x - w.x * g.z), -(w.x * g.y - w.y * g.x)};
    g.x += d.x * dt; g.y += d.y * dt; g.z += d.z * dt;
    float trust = 1 - fabsf(n - 1) / 0.15f;                        // jumps and landings are ignored
    if (trust > 0 && n > 0) {
      float k = trust * dt / time_constant;
      g.x += k * (-a.x / n - g.x); g.y += k * (-a.y / n - g.y); g.z += k * (-a.z / n - g.z);
    }
    float m = 1 / sqrtf(g.x * g.x + g.y * g.y + g.z * g.z); g.x *= m; g.y *= m; g.z *= m;
  }
  float pitch() const { return atan2f(g.x, -g.z); }                // + leans forward (nose down)
  float roll() const { return atan2f(-g.y, -g.z); }
};
}  // namespace mt6
