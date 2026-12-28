// C interface so test_host/sim_balance.py can run the real controller, filter and protocol code.
#include "mt6_balance.h"
#include "mt6_imu_filter.h"
#include "mt6_protocol.h"
#include "mt6_limits.h"
using namespace mt6;
static Balance bal; static GravityFilter flt;
extern "C" void shim_reset() { bal = Balance(); flt = GravityFilter(); }
// q, dq: left hip, knee, wheel, right hip, knee, wheel (encoder values). iq_out: LA LB RA RB LW RW, ampere amplitude
extern "C" float shim_step(const float *gyro, const float *acc, const float *q, const float *dq, const float *cmd, float dt, float *iq_out) {
  flt.update({gyro[0], gyro[1], gyro[2]}, {acc[0], acc[1], acc[2]}, dt);
  BalanceInput in; in.pitch = flt.pitch(); in.pitch_rate = gyro[1]; in.yaw_rate = gyro[2];
  for (int s = 0; s < 2; s++) { in.q[s] = {q[3 * s], q[3 * s + 1]}; in.dq[s] = {dq[3 * s], dq[3 * s + 1]}; in.dw[s] = dq[3 * s + 2]; }
  in.speed_ref = cmd[0]; in.yaw_ref = cmd[1]; in.leg_length = cmd[2]; in.dt = dt;
  AxisTorques t = bal.step(in);
  for (int s = 0; s < 2; s++) {
    Command c = {}; c.iq_a = iq_from_torque(t.leg[s].a); c.iq_b = iq_from_torque(t.leg[s].b); c.iq_w = iq_from_torque(t.wheel[s]); c.mode = MODE_TORQUE;
    Command d; bool right; if (!unpack(pack(c, s == 1), d, right)) return NAN;      // through the CAN scaling
    iq_out[2 * s] = d.iq_a; iq_out[2 * s + 1] = d.iq_b; iq_out[4 + s] = d.iq_w;
  }
  return in.pitch;
}
extern "C" float shim_torque(float iq) { return torque_from_iq(iq); }
extern "C" float shim_spring(float knee) { return spring_torque(knee); }
