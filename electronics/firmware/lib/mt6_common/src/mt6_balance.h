// Simple balance controller: wheels keep the body upright, legs hold a pose like springs.
// It is a starting point for the bench, not a tuned product. Gains come from tools/lqr_gains.py.
#pragma once
#include "mt6_kinematics.h"
#include "mt6_limits.h"
namespace mt6 {

struct BalanceGains {
  // ============ TUNE THESE ON THE ROBOT, in this order ============
  // Sum of both wheels, Nm per unit. From tools/lqr_gains.py at the standing height.
  float pitch = 8.3f;         // Nm/rad          raise until it stands, lower if it buzzes
  float pitch_rate = 1.2f;    // Nm/(rad/s)      raise if it overshoots, lower if the wheels chatter
  float speed = 1.94f;        // Nm/(m/s)        holds the speed command
  float position = 1.10f;     // Nm/m            keeps the spot, set to 0 for the first tests
  float yaw_rate = 0.5f;      // Nm/(rad/s)      turning, per wheel, opposite signs
  float trim = 0.0f;          // rad             lean that makes it stand still, find by test
  // Legs, motor space, Nm/rad and Nm/(rad/s) at the gearbox output. Same values as engineering/jump_sim.py
  float leg_kp = 9.0f, leg_kd = 0.25f;
  // ================================================================
  float wheel_max = 0.587f;   // Nm per wheel, design.json effort
  float position_window = 0.3f;   // m, position error is clamped to this
  float upper_mass = 3.0f;    // kg carried by the knees, body plus most of the thighs, for feed-forward
};

struct BalanceInput {
  float pitch, pitch_rate, yaw_rate;      // rad, rad/s
  Joints q[2], dq[2];                     // left, right
  float dw[2];                            // wheel joint speed, rad/s, relative to the shin
  float speed_ref, yaw_ref;               // m/s, rad/s
  float leg_length;                       // m, hip axis to axle
  float dt;
};
struct AxisTorques { Leg leg[2]; float wheel[2]; };

struct Balance {
  BalanceGains g;
  float x_error = 0;
  void reset() { x_error = 0; }

  // Speed of the axle over the ground. The wheel encoder measures against the shin, so the shin's
  // own absolute rotation (body pitch + hip + knee) is added.
  static float ground_speed(const BalanceInput &in) {
    float v = 0;
    for (int s = 0; s < 2; s++) v += 0.5f * WHEEL_RADIUS * (in.dw[s] + in.pitch_rate + in.dq[s].hip + in.dq[s].knee);
    return v;
  }
  AxisTorques step(const BalanceInput &in) {
    AxisTorques t;
    float v = ground_speed(in);
    x_error = clampf(x_error + (v - in.speed_ref) * in.dt, -g.position_window, g.position_window);
    // Leaning forward needs a forward wheel torque, so every term is positive.
    float u = g.pitch * (in.pitch - g.trim) + g.pitch_rate * in.pitch_rate + g.speed * (v - in.speed_ref) + g.position * x_error;
    float turn = g.yaw_rate * (in.yaw_ref - in.yaw_rate);
    t.wheel[0] = clampf(0.5f * u - turn, -g.wheel_max, g.wheel_max);
    t.wheel[1] = clampf(0.5f * u + turn, -g.wheel_max, g.wheel_max);
    Joints want = pose_for_length(in.leg_length);
    Leg ref = motor_angles(want);
    for (int s = 0; s < 2; s++) {
      Leg m = motor_angles(in.q[s]), dm = motor_angles(in.dq[s]);
      float knee = 0.5f * g.upper_mass * 9.81f * THIGH * sinf(-in.q[s].knee / 2) - spring_torque(in.q[s].knee);
      Leg ff = motor_torques({0.0f, knee});
      t.leg[s].a = g.leg_kp * (ref.a - m.a) - g.leg_kd * dm.a + ff.a;
      t.leg[s].b = g.leg_kp * (ref.b - m.b) - g.leg_kd * dm.b + ff.b;
    }
    return t;
  }
};
}  // namespace mt6
