// Host tests of the shared firmware logic. No hardware involved. Run test_host/run_tests.sh
#include <cstdio>
#include <cstdlib>
#include <cmath>
#include <vector>
#include "mt6_angle.h"
#include "mt6_balance.h"
#include "mt6_current_cal.h"
#include "mt6_imu_filter.h"
#include "mt6_limits.h"
#include "mt6_policy.h"
#include "mt6_protocol.h"
#include "mt6_state.h"
using namespace mt6;

static int checks = 0, failures = 0; static const char *group = "";
#define CHECK(x) do { checks++; if (!(x)) { failures++; printf("FAIL %s line %d: %s\n", group, __LINE__, #x); } } while (0)
#define NEAR(a, b, tol) do { checks++; double _a = (a), _b = (b); if (!(std::fabs(_a - _b) <= (tol))) { failures++; printf("FAIL %s line %d: %s = %.6g, expected %.6g\n", group, __LINE__, #a, _a, _b); } } while (0)
static float rnd(float lo, float hi) { return lo + (hi - lo) * float(rand()) / float(RAND_MAX); }

// ---------------------------------------------------------------- protocol
static void test_protocol() {
  group = "protocol";
  Command c = {17.321f, -17.321f, 5.4964f, MODE_TORQUE, 9, false}, c2; bool right;
  Frame f = pack(c, true);
  const uint8_t golden[8] = {0xA9, 0x43, 0x57, 0xBC, 0x78, 0x15, 0x13, 0x69};   // worked example in COMMUNICATION.md
  CHECK(f.id == 0x021 && f.len == 8 && !memcmp(f.data, golden, 8));
  CHECK(unpack(f, c2, right) && right); NEAR(c2.iq_a, 17.321, 1e-4); NEAR(c2.iq_b, -17.321, 1e-4); NEAR(c2.iq_w, 5.496, 1e-4); CHECK(c2.seq == 9 && c2.mode == MODE_TORQUE && !c2.clear_faults);
  for (int i = 0; i < 20000; i++) {
    c = {rnd(-20, 20), rnd(-20, 20), rnd(-20, 20), uint8_t(rand() % 4), uint8_t(rand() % 16), rand() % 2 == 1}; bool r = rand() % 2;
    CHECK(unpack(pack(c, r), c2, right)); CHECK(right == r && c2.mode == c.mode && c2.seq == c.seq && c2.clear_faults == c.clear_faults);
    NEAR(c2.iq_a, c.iq_a, 5.1e-4); NEAR(c2.iq_b, c.iq_b, 5.1e-4); NEAR(c2.iq_w, c.iq_w, 5.1e-4);
    Feedback b = {rnd(-3, 3), rnd(-100, 100), rnd(-20, 20), uint8_t(rand() % 6), rand() % 2 == 1, rand() % 2 == 1, rand() % 2 == 1, uint8_t(rand() % 16)}, b2; uint8_t ax, axis = uint8_t(1 + rand() % 6);
    CHECK(unpack(pack(b, axis), b2, ax) && ax == axis && b2.state == b.state && b2.homed == b.homed && b2.limiting == b.limiting && b2.fault == b.fault && b2.seq == b.seq);
    NEAR(b2.angle, b.angle, 5.1e-5); NEAR(b2.speed, b.speed, 2.6e-3); NEAR(b2.iq, b.iq, 5.1e-4);
    Health h = {rnd(0, 25), rnd(-20, 120), rnd(-20, 120), uint16_t(rand()), uint8_t(rand() % 101), uint8_t(rand())}, h2;
    CHECK(unpack(pack(h, axis), h2, ax) && ax == axis && h2.faults == h.faults && h2.i2t_percent == h.i2t_percent && h2.loop_khz_x10 == h.loop_khz_x10);
    NEAR(h2.vbus, h.vbus, 6e-4); NEAR(h2.t_motor, h.t_motor, 0.51); NEAR(h2.t_board, h.t_board, 0.51);
  }
  // damaged or foreign command frames never become a torque
  f = pack(Command{5, 5, 5, MODE_TORQUE, 3, false}, false);
  Frame g = f; g.data[7] ^= 0x01; CHECK(!unpack(g, c2, right));
  g = f; g.data[6] = uint8_t((g.data[6] & 0x0F) | 0x20); CHECK(!unpack(g, c2, right));     // other protocol version
  g = f; g.len = 7; CHECK(!unpack(g, c2, right)); g = f; g.id = 0x022; CHECK(!unpack(g, c2, right));
  g = f; memset(g.data, 0, 8); CHECK(!unpack(g, c2, right)); memset(g.data, 0xFF, 8); CHECK(!unpack(g, c2, right));
  CHECK(unpack(pack(Command{NAN, INFINITY, -INFINITY, MODE_TORQUE, 0, false}, false), c2, right)); CHECK(c2.iq_a == 0); NEAR(c2.iq_b, 32.767, 1e-3); NEAR(c2.iq_w, -32.767, 1e-3);
  // stop: only the exact go pattern releases
  Safety s; int go = 0; Frame q; q.id = ID_SAFETY; q.len = 2;
  for (int i = 0; i < 65536; i++) { q.data[0] = uint8_t(i); q.data[1] = uint8_t(i >> 8); CHECK(unpack(q, s)); go += !s.stop; }
  CHECK(go == 1); CHECK(unpack(pack(Safety{false}), s) && !s.stop); CHECK(unpack(pack(Safety{true}), s) && s.stop);
  Home h = {uint8_t(mask(LEFT_A) | mask(RIGHT_A)), -2.0f, 0.6f, 60}, h2; CHECK(unpack(pack(h), h2) && h2.axes == 5 && h2.timeout_100ms == 60); NEAR(h2.iq, -2, 1e-3); NEAR(h2.speed, .6, 3e-3);
  MasterStatus m = {M_ARMED, true, false, true, 15.123f, 14.987f, FAULT_STOP}, m2; CHECK(unpack(pack(m), m2) && m2.state == M_ARMED && m2.relay && !m2.stop_pressed && m2.homed && m2.faults == FAULT_STOP); NEAR(m2.vbat, 15.123, 1e-3); NEAR(m2.vbus, 14.987, 1e-3);
  // bus load, worst-case bit stuffing
  CHECK(frame_bits(8) == 111 && frame_bits_worst(8) == 135);
  double fast = 400 * 8 * frame_bits_worst(8) / 1e6, slow = (20 * frame_bits_worst(2) + 10 * 7 * frame_bits_worst(8)) / 1e6;
  printf("bus load: fast %.1f %%, with slow frames %.1f %% (worst-case stuffing)\n", 100 * fast, 100 * (fast + slow)); CHECK(fast + slow < 0.5);
}

// ---------------------------------------------------------------- mechanics
static void test_mechanics() {
  group = "mechanics";
  for (int i = 0; i < 1000; i++) {
    Joints q = {rnd(-1, 1), rnd(-2, 0)}, dq = {rnd(-5, 5), rnd(-5, 5)}, t = {rnd(-2, 2), rnd(-2, 2)};
    Joints q2 = joint_angles(motor_angles(q)), t2 = joint_torques(motor_torques(t)); NEAR(q2.hip, q.hip, 1e-5); NEAR(q2.knee, q.knee, 1e-5); NEAR(t2.hip, t.hip, 1e-5); NEAR(t2.knee, t.knee, 1e-5);
    Leg m = motor_torques(t), w = motor_angles(dq); NEAR(m.a * w.a + m.b * w.b, t.hip * dq.hip + t.knee * dq.knee, 1e-4);   // power must be equal in both spaces
    float n = rnd(-1.7f, 1.7f); NEAR(torque_from_iq(iq_from_torque(n)), n, 2e-4);
  }
  NEAR(torque_from_iq(LEG_PEAK_DC / DC_PER_PHASE), 1.7561, 1e-3);        // design.json effort of the legs
  NEAR(torque_from_iq(WHEEL_PEAK_DC / DC_PER_PHASE), 0.5869, 1e-3);      // and of the wheels
  for (float len = 0.15f; len < 0.29f; len += 0.01f) {
    Joints q = pose_for_length(len); float x = -THIGH * sinf(q.hip) - SHANK * sinf(q.hip + q.knee), z = THIGH * cosf(q.hip) + SHANK * cosf(q.hip + q.knee);
    NEAR(z, len, 1e-4); NEAR(x, WHEEL_AHEAD, 1e-4); CHECK(q.knee > KNEE_MIN && q.knee < KNEE_MAX && q.hip > HIP_MIN && q.hip < HIP_MAX);
  }
#include "spring_reference.inc"
}

// ---------------------------------------------------------------- encoder turns
static void test_turns() {
  group = "turns";
  for (int side = 0; side < 2; side++) for (int joint = 0; joint < 2; joint++) for (float home_rotor = 0; home_rotor < 6.2f; home_rotor += 0.37f) {
    TurnResolver t; t.home_rotor = home_rotor; t.home_output = joint ? HIP_MAX + KNEE_MIN : HIP_MAX; t.sign = side ? -1 : 1;
    float lo = joint ? SHIN_MIN : HIP_MIN, hi = joint ? SHIN_MAX : HIP_MAX;
    // the board starts anywhere: its continuous angle has an unknown number of turns
    int turns = rand() % 7 - 3; float base = home_rotor + turns * TWO_PI_F;
    CHECK(t.home(base + rnd(-0.3f, 0.3f), 0.10f));
    for (float q = lo; q <= hi; q += 0.05f) {
      float rotor = base + t.sign * (q - t.home_output) * RATIO; NEAR(t.output(rotor), q, 1e-4);
      float c[2], single = fmodf(rotor + 20 * TWO_PI_F, TWO_PI_F); int n = t.candidates(single, lo, hi, c); CHECK(n >= 1); bool found = false; for (int i = 0; i < n; i++) found |= fabsf(c[i] - q) < 1e-3f; CHECK(found);
    }
    CHECK(!t.home(base + 0.2f * RATIO, 0.10f)); CHECK(!t.homed);           // 0.2 rad away from the stop is refused
  }
  TurnResolver t; t.home_output = HIP_MAX; int two = 0, all = 0; float c[2];
  for (float q = HIP_MIN; q <= HIP_MAX; q += 0.001f) { all++; two += t.candidates(fmodf((q - HIP_MAX) * RATIO + 20 * TWO_PI_F, TWO_PI_F), HIP_MIN, HIP_MAX, c) == 2; }
  printf("encoder: %.0f %% of the hip range has two possible turns before homing\n", 100. * two / all); CHECK(two > 0);
}

// ---------------------------------------------------------------- limits
static void test_limits() {
  group = "limits";
  I2t k(15, 4, 0.3f); int n = 0; float dt = 1e-4f, i_dc = 15;
  while (k.limit() >= 15 && n < 100000) { k.update(15, dt); n++; } NEAR(n * dt, 0.24, 0.002);     // full current until 80 % of the reservoir
  for (int i = 0; i < 100000; i++) { i_dc = fminf(15, k.limit()); k.update(i_dc, dt); } NEAR(i_dc, 4, 0.05);   // settles at the continuous current
  for (int i = 0; i < 100000; i++) k.update(0, dt);
  CHECK(k.heat == 0 && k.limit() == 15);
  k.heat = k.capacity * 2; k.update(0, dt); CHECK(k.limit() <= 15 && k.limit() >= 4);
  ThermalModel m; for (int i = 0; i < 40000000; i++) m.update(4, 1e-4f); NEAR(m.rise, 64 / (1 - 0.0039 * 64), 0.5);   // 4 A forever, copper resistance grows with heat
  BusLimits b; NEAR(bus_scale(5, -10, 17.9f, b), 1, 1e-6); NEAR(bus_scale(5, -10, 18.75f, b), 0.5, 1e-3); NEAR(bus_scale(5, -10, 20, b), 0, 1e-6); NEAR(bus_scale(5, 10, 20, b), 1, 1e-6);
  NEAR(bus_scale(5, 10, 10.5f, b), 0.5, 1e-3); NEAR(bus_scale(5, 10, 9, b), 0, 1e-6); NEAR(bus_scale(5, -10, 9, b), 1, 1e-6);
  for (int i = 0; i < 2000; i++) {
    float iq[6], w[6], p = 0; for (int j = 0; j < 6; j++) { iq[j] = rnd(-17, 17); w[j] = rnd(-40, 40); }
    float s = power_scale(iq, w, 600); CHECK(s >= 0 && s <= 1);
    for (int j = 0; j < 6; j++) { float a = s * iq[j] * DC_PER_PHASE; p += a * a * WINDING_OHM + a * KT_DC * RATIO * w[j]; } CHECK(p <= 600.5f); if (s < 1) NEAR(p, 600, 0.5);
  }
  Debounce d(3); CHECK(!d(true) && !d(true) && !d(false) && !d(true) && !d(true) && d(true));
  NEAR(ntc_celsius(1650), 25, 0.01); NEAR(ntc_celsius(3300 * 3588.f / 13588), 50, 0.8); CHECK(ntc_celsius(3295) != ntc_celsius(3295)); CHECK(ntc_celsius(3) != ntc_celsius(3));
  AdcCurve a; for (int i = 0; i < AdcCurve::N; i++) a.mv[i] = 142 + i * 64 * 0.8f; NEAR(a(1000), 942, 0.1); NEAR(a(4095), 142 + 4095 * 0.8, 0.2);
  PhaseCal pc; pc.zero_mv = 1640; pc.gain_pos = 1.1f; pc.gain_neg = 0.9f; NEAR(pc.amps(2140, 50), 11, 1e-3); NEAR(pc.amps(1140, 50), -9, 1e-3);
  pc.sign = -1; NEAR(pc.amps(2140, 50), -9, 1e-3); NEAR(pc.amps(1140, 50), 11, 1e-3);
  for (int sa = -1; sa <= 1; sa += 2) for (int sb = -1; sb <= 1; sb += 2) {
    float good[2][2] = {{4.0f * sa, -2.1f * sb}, {-1.9f * sa, 3.9f * sb}}, x, y; CHECK(align_signs(good, x, y) && x == sa && y == sb);
    float swapped[2][2] = {{-2.1f * sa, 4.0f * sb}, {3.9f * sa, -1.9f * sb}}; CHECK(!align_signs(swapped, x, y));     // sensors belong to the wrong phases
    float open_phase[2][2] = {{4.0f * sa, -0.1f * sb}, {-1.9f * sa, 3.9f * sb}}; CHECK(!align_signs(open_phase, x, y));
  }
  NEAR(range_pos(0.001f, 50, 2450), 16, 0.01); NEAR(range_pos(0.005f, 50, 2450), 3.2, 0.01); NEAR(range_pos(0.002f, 50, 2450), 8, 0.01); NEAR(range_pos(0.010f, 50, 2450), 1.6, 0.01);
}

// ---------------------------------------------------------------- tilt filter
static void test_filter() {
  group = "filter"; GravityFilter f; float dt = 0.0025f, worst = 0; double t = 0;
  auto lean = [](double x) { return 0.3 * sin(2 * x); };
  for (int i = 0; i < 8000; i++, t += dt) {
    float p = float(lean(t)), w = float((lean(t + 1e-4) - lean(t - 1e-4)) / 2e-4);
    // nose down by p: gravity direction in the body is (sin p, 0, -cos p), the sensor reads the opposite
    f.update({0.002f, w, 0}, {-sinf(p) + rnd(-.03f, .03f), rnd(-.03f, .03f), cosf(p) + rnd(-.03f, .03f)}, dt);
    if (t > 3) worst = fmaxf(worst, fabsf(f.pitch() - p));
  }
  CHECK(worst < 0.02f); NEAR(f.roll(), 0, 0.02);
  GravityFilter g; g.update({0, 0, 0}, {0, 0, 1}, dt); for (int i = 0; i < 200; i++) g.update({0, 0, 0}, {2, 0, 1}, dt); NEAR(g.pitch(), 0, 1e-4);   // hard acceleration is ignored
  GravityFilter r; r.update({0, 0, 0}, {0, -sinf(0.2f), cosf(0.2f)}, dt); NEAR(r.roll(), -0.2, 1e-3);   // left side up and right side down gives a negative y reading
  Balance b; BalanceInput in = {}; in.dt = dt; in.leg_length = 0.2518f; Joints s = pose_for_length(0.2518f); in.q[0] = in.q[1] = s;
  in.pitch = 0.05f; AxisTorques o = b.step(in); CHECK(o.wheel[0] > 0 && o.wheel[1] > 0); NEAR(o.wheel[0], o.wheel[1], 1e-6);   // leans forward, wheels drive forward
  b.reset(); in.pitch = 0; in.yaw_ref = 0.5f; o = b.step(in); CHECK(o.wheel[1] > 0 && o.wheel[0] < 0);                          // left turn
}

// ---------------------------------------------------------------- policy
static void test_policy() {
  group = "policy";
  static float w0[29 * 3], b0[3] = {0.1f, -0.2f, 0}, w1[3 * 6], b1[6]; for (float &x : w0) x = rnd(-1, 1); for (float &x : w1) x = rnd(-.3f, .3f); for (float &x : b1) x = rnd(-.1f, .1f);
  PolicyNet p = {2, {29, 3, 6}, {w0, w1}, {b0, b1}, DESIGN_CRC, 8}; CHECK(p.valid()); CHECK(p.macs() == 29 * 3 + 18);
  float obs[29], act[6]; for (float &x : obs) x = rnd(-1, 1); p.run(obs, act);
  for (int a = 0; a < 6; a++) { double s = b1[a]; for (int h = 0; h < 3; h++) { double z = b0[h]; for (int i = 0; i < 29; i++) z += double(w0[29 * h + i]) * obs[i]; s += w1[3 * a + h] * (z > 0 ? z : exp(z) - 1); } NEAR(act[a], s > 1 ? 1 : s < -1 ? -1 : s, 1e-5); }
  PolicyNet e = {0, {0}, {nullptr}, {nullptr}, 0, 8}; CHECK(!e.valid()); p.size[0] = 28; CHECK(!p.valid());
  PolicyInput in = {{.5f, 1, -.5f}, {0, 0, -1}, {STAND_HIP + .1f, STAND_KNEE, STAND_HIP, STAND_KNEE - .2f}, {40, 0, 60, 0, -20, -30}, {.3f, .2f, stand_height() + .05f, .1f}, {0, 1, .5f}}; float last[6] = {1, 2, 3, 4, 5, 6}; build_observation(in, last, obs);
  const float want[29] = {.1f, .2f, -.1f, 0, 0, -1, .1f, 0, 0, -.2f, 1, 0, 1, 0, -.5f, -.5f, 1, 2, 3, 4, 5, 6, .3f, .2f, .5f, .5f, 0, 1, .5f}; for (int i = 0; i < 29; i++) NEAR(obs[i], want[i], 1e-5);
NEAR(torque_from_iq(action_to_iq(1, 0)), 1.7561, 1e-3); NEAR(torque_from_iq(action_to_iq(-1, 2)), -0.5869, 1e-3); NEAR(action_to_iq(0.5f, 4), 8.660, 1e-3);
}

// ---------------------------------------------------------------- a virtual robot: one master, six nodes, frames in between
struct Net {
  Supervisor s; NodeMachine n[7]; AxisStatus st[7] = {}; MasterInputs m = {}; Supervisor::Out o = {};
  uint32_t now = 1000, cmd_ms[7] = {0}; bool homed[7] = {false}, moving[7] = {false}, cable[7], node_stop[7] = {false}; uint32_t home_at[7] = {0}; uint16_t node_fault[7] = {0}; bool home_ok = true, master_alive = true;
  Net() { for (bool &c : cable) c = true; homed[5] = homed[6] = true; m.bus_ready = m.imu_ok = m.upright = true; }
  void run(int ms) {
    for (int k = 0; k < ms * 2 / 5 + 1; k++, now += (k & 1) ? 3 : 2) {               // 2.5 ms ticks
      if (master_alive) { o = s.step(m, st, now); m.ask_home = m.ask_arm = m.ask_sit = m.ask_disarm = m.ask_clear = false; }
      for (int i = 1; i <= 6; i++) {
        NodeInputs x = {}; Command c; Safety q; bool right;
        if (master_alive && cable[i]) { cmd_ms[i] = now; if (unpack(pack(Command{0, 0, 0, o.mode, 1, o.clear}, false), c, right)) { x.mode = c.mode; x.clear = c.clear_faults; } if (unpack(pack(Safety{o.stop}), q)) node_stop[i] = q.stop; }
        else { x.mode = s.machine.torque() ? MODE_TORQUE : MODE_OFF; }
        x.stop = node_stop[i]; x.faults_now = node_fault[i]; x.command_age_ms = now - cmd_ms[i]; x.homed = homed[i];
        x.home_request = i <= 4 && o.mode == MODE_HOME && !homed[i];
        x.home_done = moving[i] && home_ok && now - home_at[i] > 500; x.home_failed = moving[i] && !home_ok && now - home_at[i] > 500;
        NodeState before = n[i].state; n[i].step(x, now);
        if (n[i].state == NODE_HOMING && before != NODE_HOMING) { moving[i] = true; home_at[i] = now; }
        if (n[i].state != NODE_HOMING && moving[i]) { homed[i] = homed[i] || (x.home_done); moving[i] = false; }
        if (cable[i]) { Feedback b = {}, d; uint8_t ax; b.state = n[i].state; b.homed = homed[i]; b.fault = n[i].faults != 0; if (unpack(pack(b, uint8_t(i)), d, ax)) st[ax] = {d, now}; }
      }
    }
  }
  bool all(NodeState q) { for (int i = 1; i <= 6; i++) if (n[i].state != q) return false; return true; }
  bool any_torque() { for (int i = 1; i <= 6; i++) if (n[i].torque()) return true; return false; }
  void to_ready() { run(100); m.ask_clear = true; run(50); m.ask_home = true; run(900); }
  void to_armed() { to_ready(); m.ask_arm = true; run(50); }
};
static void test_state() {
  group = "state";
  { Net t; t.run(200); CHECK(t.s.machine.state == M_FAULT && t.o.stop && t.all(NODE_FAULT) && !t.any_torque());   // safe after switch-on
    t.m.ask_arm = true; t.run(50); CHECK(!t.any_torque()); t.m.ask_clear = true; t.run(50); CHECK(t.s.machine.state == M_DISARMED && t.all(NODE_DISARMED) && !t.o.stop);
    t.m.ask_arm = true; t.run(50); CHECK(!t.any_torque());                                                       // not homed, so no arming
    t.m.ask_home = true; t.run(100); CHECK(t.s.machine.state == M_HOMING && t.n[1].state == NODE_HOMING && t.n[5].state == NODE_DISARMED);
    t.run(700); CHECK(t.s.machine.state == M_READY && t.all(NODE_BRAKING));
    t.m.upright = false; t.m.ask_arm = true; t.run(50); CHECK(t.s.machine.state == M_READY); t.m.upright = true;
    t.m.ask_arm = true; t.run(50); CHECK(t.s.machine.state == M_ARMED && t.all(NODE_ARMED));
    t.m.ask_sit = true; t.run(50); CHECK(t.s.machine.state == M_SITTING && t.all(NODE_ARMED)); t.m.seated = true; t.run(50); CHECK(!t.any_torque()); }
  { Net t; t.to_armed(); CHECK(t.all(NODE_ARMED)); t.m.stop_pressed = true; t.run(5); CHECK(!t.any_torque() && t.n[1].gate(t.now)); t.run(1200); CHECK(!t.n[1].gate(t.now));   // stop: at once off, brake 1 s, then gate supply off
    t.m.ask_clear = true; t.run(600); CHECK(t.s.machine.state == M_FAULT && t.all(NODE_FAULT));                    // cannot be cleared while pressed
    t.m.stop_pressed = false; t.run(700); CHECK(t.s.machine.state == M_FAULT && t.all(NODE_FAULT)); t.m.ask_arm = true; t.run(50); CHECK(!t.any_torque());   // release alone starts nothing
    t.m.ask_clear = true; t.run(600); CHECK(!t.any_torque() && t.s.machine.faults == 0); }
  { Net t; t.to_armed(); t.master_alive = false; t.run(18); CHECK(t.all(NODE_ARMED)); t.run(15); CHECK(!t.any_torque() && (t.n[3].faults & FAULT_CAN_TIMEOUT)); }   // master dies
  { Net t; t.to_armed(); t.cable[2] = false; t.run(60); CHECK(t.s.machine.state == M_FAULT && !t.any_torque()); }  // one cable breaks: everybody stops
  { Net t; t.to_armed(); t.node_fault[4] = FAULT_OVERCURRENT; t.run(10); CHECK(t.s.machine.state == M_FAULT && !t.any_torque()); t.m.ask_clear = true; t.run(600); CHECK(t.s.machine.state == M_FAULT); t.node_fault[4] = 0; t.m.ask_clear = true; t.run(600); CHECK(t.s.machine.state == M_READY); }
  { Net t; t.to_armed(); t.homed[1] = false; t.run(10); CHECK(t.s.machine.state == M_FAULT && (t.s.machine.faults & FAULT_HOMING)); }
  { Net t; t.to_armed(); t.m.upright = false; t.run(10); CHECK(t.s.machine.state == M_FAULT && !t.any_torque()); }
  { Net t; t.to_armed(); t.m.imu_ok = false; t.run(10); CHECK(!t.any_torque()); }
  { Net t; t.to_armed(); t.m.bus_ready = false; t.run(10); CHECK(!t.any_torque()); }
  { Net t; t.home_ok = false; t.to_ready(); CHECK(t.s.machine.state == M_FAULT && !t.any_torque()); }
}

int main() {
  srand(6);
  test_protocol(); test_mechanics(); test_turns(); test_limits(); test_filter(); test_policy(); test_state();
  printf("%d checks, %d failed\n", checks, failures);
  return failures ? 1 : 0;
}
