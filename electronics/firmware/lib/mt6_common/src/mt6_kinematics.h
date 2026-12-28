// Joint space (hip, knee) <-> motor space (A, B). Motor A turns the thigh. Motor B turns the
// shin's absolute angle through the parallelogram, so the knee motor does not feel the hip move.
//   q_A = hip            tau_hip  = tau_A + tau_B      tau_A = tau_hip - tau_knee
//   q_B = hip + knee     tau_knee = tau_B              tau_B = tau_knee
#pragma once
#include <math.h>
#include "mt6_design.h"
namespace mt6 {
struct Leg { float a, b; };
struct Joints { float hip, knee; };
inline Leg motor_angles(Joints q) { return {q.hip, q.hip + q.knee}; }
inline Joints joint_angles(Leg m) { return {m.a, m.b - m.a}; }
inline Leg motor_torques(Joints t) { return {t.hip - t.knee, t.knee}; }
inline Joints joint_torques(Leg m) { return {m.a + m.b, m.b}; }

// Torque of one gearbox output to motor current. The torque constant droops 10 % at 20 A DC.
inline float iq_from_torque(float nm) {
  float i = nm / (KT_DC * RATIO * EFFICIENCY);                      // equivalent DC ampere
  for (int n = 0; n < 3; n++) i = nm / (KT_DC * (1 - 0.1f * (i / 20) * (i / 20)) * RATIO * EFFICIENCY);
  return i / DC_PER_PHASE;
}
inline float torque_from_iq(float iq) {
  float i = iq * DC_PER_PHASE;
  return i * KT_DC * (1 - 0.1f * (i / 20) * (i / 20)) * RATIO * EFFICIENCY;
}

// Knee spring, extension torque at flexion K = -knee. Same geometry as CAD and engineering/model.py.
inline float spring_length(float K) {
  const float r = SPRING_LEVER, k0 = SPRING_LEVER_DEG * float(M_PI) / 180;            // lever pin in the shin frame
  float lx = -r * cosf(k0), lz = r * sinf(k0);
  float x = cosf(K) * lx - sinf(K) * lz - SPRING_ANCHOR_X, z = sinf(K) * lx + cosf(K) * lz - THIGH + SPRING_ANCHOR_Z;
  return sqrtf(x * x + z * z);
}
inline float spring_torque(float knee) {
  float K = -knee, e = 1e-3f, free = spring_length(SPRING_FREE_DEG * float(M_PI) / 180);
  float F = SPRING_PRELOAD + SPRING_RATE * (spring_length(K) - free);
  return F > 0 ? F * (spring_length(K + e) - spring_length(K - e)) / (2 * e) : 0;
}

// Pose that puts the axle len below the hip axis and ahead of it by x. The body's mass sits about
// 18 mm in front of the hips, and the wheel has to stand under it: the design.json poses do the same.
constexpr float WHEEL_AHEAD = 0.018f;
inline Joints pose_for_length(float len, float x = WHEEL_AHEAD) {
  float c = (x * x + len * len - THIGH * THIGH - SHANK * SHANK) / (2 * THIGH * SHANK);
  c = c > 1 ? 1 : c < -1 ? -1 : c;
  float k = -acosf(c);
  return {atan2f(-x, len) - atan2f(SHANK * sinf(k), THIGH + SHANK * cosf(k)), k};
}
}  // namespace mt6
