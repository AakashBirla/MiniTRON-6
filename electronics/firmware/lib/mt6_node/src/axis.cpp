#include "axis.h"
#include <Preferences.h>
#include "mt6_kinematics.h"
namespace mt6 {
NodeAxis::NodeAxis(uint8_t axis, const AxisPins &p, const AxisConfig &c, SPIClass &spi)
    : id(axis), pins(p), cfg(c), encoder(spi, p.enc_sck, p.enc_miso, p.enc_mosi, p.enc_cs, c.enc_hz), sense(p.sense_a, p.sense_b, c.shunt_ohm),
      driver(p.pwm_a, p.pwm_b, p.pwm_c),   // no enable pin here: M_EN switches the gate supply of the whole board
      motor(POLE_PAIRS), i2t(c.peak_dc, c.cont_dc, PEAK_SECONDS), trip_(2) {}

uint16_t NodeAxis::begin() {
  uint16_t f = 0;
  driver.voltage_power_supply = 15; driver.voltage_limit = 15; driver.pwm_frequency = 25000;
  driver.init(); driver.setPwm(0, 0, 0);
  encoder.min_elapsed_time = 0.0005f;               // speed from 0.5 ms steps: one count is then 0.14 rad/s at the joint
  if (!encoder.begin()) f |= FAULT_ENCODER;
  motor.linkSensor(&encoder); motor.linkDriver(&driver); motor.linkCurrentSense(&sense); sense.linkDriver(&driver);
  motor.controller = MotionControlType::torque;
  motor.torque_controller = TorqueControlType::foc_current;
  motor.foc_modulation = FOCModulationType::SpaceVectorPWM;
  motor.voltage_sensor_align = 1.2f;                 // 3 to 5 A in this motor (0.25 ohm per phase)
  motor.current_limit = cfg.peak_dc / DC_PER_PHASE;
  // ==== TUNE: start values for 0.25 ohm and an assumed 50 uH per phase, 300 Hz bandwidth ====
  motor.PID_current_q.P = motor.PID_current_d.P = 0.10f;
  motor.PID_current_q.I = motor.PID_current_d.I = 470.0f;
  motor.LPF_current_q.Tf = motor.LPF_current_d.Tf = 0.0002f;
  motor.LPF_velocity.Tf = 0.002f;
  // ==========================================================================================
  if (!sense.init()) f |= FAULT_CURRENT_SENSE;
  motor.init();
  if (!load()) f |= FAULT_NOT_CALIBRATED;
  if (!cal.foc_direction) return f;
  motor.sensor_direction = Direction(cal.foc_direction); motor.zero_electric_angle = cal.zero_electric;
  sense.skip_align = true;
  if (!motor.initFOC()) f |= FAULT_NOT_CALIBRATED;   // nothing moves: direction and zero are already known
  return f;
}

bool NodeAxis::load() {
  Preferences p; char key[4] = {'a', char('0' + id), 0};
  p.begin("mt6", true); size_t n = p.getBytes(key, &cal, sizeof cal); p.end();
  if (n != sizeof cal || cal.magic != AxisCalibration::MAGIC || cal.axis != id || cal.version != 2) { cal = AxisCalibration(); return false; }
  for (int i = 0; i < 2; i++) { sense.cal[i].gain_pos = cal.gain[i][0]; sense.cal[i].gain_neg = cal.gain[i][1]; sense.cal[i].sign = cal.sense_sign[i]; }
  turns.home_rotor = cal.home_rotor; turns.home_output = cfg.home_output; turns.sign = cal.joint_sign * cal.foc_direction;
  return cal.foc_direction != 0 && (cal.home_set || !cfg.needs_homing);
}
bool NodeAxis::save() {
  cal.magic = AxisCalibration::MAGIC; cal.axis = id;
  Preferences p; char key[4] = {'a', char('0' + id), 0};
  p.begin("mt6", false); bool ok = p.putBytes(key, &cal, sizeof cal) == sizeof cal; p.end();
  return ok && (load() || true);
}
// Finds the sensor direction and the electrical zero. The rotor turns one electrical revolution,
// 51 degrees, so the gearbox output moves about 9 degrees: leg free, wheels off the ground.
bool NodeAxis::align() {
  motor.sensor_direction = Direction::UNKNOWN; motor.zero_electric_angle = NOT_SET; sense.skip_align = false;
  if (!motor.initFOC()) return false;
  cal.foc_direction = int8_t(motor.sensor_direction); cal.zero_electric = motor.zero_electric_angle;
  for (int i = 0; i < 2; i++) cal.sense_sign[i] = sense.cal[i].sign < 0 ? -1 : 1;
  return motor.pp_check_result;
}
void NodeAxis::set_home_here() {
  encoder.update(); cal.home_rotor = encoder.getMechanicalAngle(); cal.home_set = true;
  turns.home_rotor = cal.home_rotor; turns.home_output = cfg.home_output; turns.sign = cal.joint_sign * cal.foc_direction;
  turns.home(encoder.getAngle(), 0.05f);
}
void NodeAxis::hold_vector(float volts, float electrical) { encoder.update(); sense.getPhaseCurrents(); motor.setPhaseVoltage(0, volts, electrical); }

void NodeAxis::start_homing(const Home &h) { home_ = h; home_state_ = HOME_MOVING; home_time_ = home_still_ = 0; turns.homed = false; }

// Creep towards the stop with a small current, wait until the joint is still, compare the rotor angle.
float NodeAxis::homing_current(float dt) {
  if (home_state_ != HOME_MOVING) return 0;
  home_time_ += dt;
  if (fabsf(angle_ - home_ref_) > 0.003f) { home_ref_ = angle_; home_still_ = 0; } else home_still_ += dt;   // position, speed is too noisy
  float limit = clampf(fabsf(home_.iq), 0, cfg.cont_dc / DC_PER_PHASE), dir = home_.iq < 0 ? -1.f : 1.f;
  if (home_time_ > 0.3f && home_still_ > 0.4f) {
    float err; bool ok = turns.home(encoder.getAngle(), 0.10f, &err);   // 0.10 rad = 5.7 degrees at the joint
    home_state_ = ok ? HOME_OK : HOME_BAD;
    return 0;
  }
  if (home_time_ > home_.timeout_100ms * 0.1f) { home_state_ = HOME_BAD; return 0; }
  float slow = clampf((home_.speed - dir * speed_) / (0.3f * home_.speed), -1, 1);   // speed cap
  return dir * limit * slow;
}

void NodeAxis::loop(float vbus, bool torque, float dt) {
  driver.voltage_power_supply = driver.voltage_limit = vbus > 6 ? vbus : 6;
  motor.voltage_limit = 0.95f * driver.voltage_limit * 0.57735f;       // space vector limit
  motor.PID_current_q.limit = motor.PID_current_d.limit = motor.voltage_limit;

  float iq = 0;
  if (torque) {
    iq = home_state_ == HOME_MOVING ? homing_current(dt) : iq_target_;
    float asked = iq;
    float cap = i2t.limit() / DC_PER_PHASE * derate(t_motor == t_motor ? t_motor : 25 + thermal.rise, 85, 105);
    iq = clampf(iq, -cap, cap) * bus_scale(iq, speed_, vbus, BusLimits());
    limiting = fabsf(iq - asked) > 0.05f;
    if (!motor.enabled) motor.enable();
    motor.loopFOC();
    motor.move(cal.joint_sign * iq);
  } else {
    if (motor.enabled) {                            // phases shorted while M_EN stays on
      motor.disable(); motor.current_sp = 0; motor.PID_current_q.reset(); motor.PID_current_d.reset();
    }
    encoder.update(); sense.getPhaseCurrents(); motor.move(0);
    motor.current = {0, 0}; limiting = false;
    if (home_state_ == HOME_MOVING) home_state_ = HOME_BAD;
  }

  speed_ = cal.joint_sign * motor.shaft_velocity / RATIO;
  angle_ = cfg.needs_homing ? turns.output(encoder.getAngle()) : wrap_pi(cal.joint_sign * cal.foc_direction * encoder.getAngle() / RATIO);
  float i_dc = sqrtf(motor.current.q * motor.current.q + motor.current.d * motor.current.d) * DC_PER_PHASE;
  i2t.update(i_dc, dt); thermal.update(i_dc, dt);

  // ---- faults of this pass
  float ia = sense.last.a, ib = sense.last.b, peak = fmaxf(fabsf(ia), fmaxf(fabsf(ib), fabsf(ia + ib)));
  if (trip_(peak > cfg.trip_iq)) pending_ |= FAULT_OVERCURRENT;
  if (encoder.failed()) pending_ |= FAULT_ENCODER;
  if (encoder.no_magnet()) pending_ |= FAULT_MAGNET;
  if (!(iq == iq)) pending_ |= FAULT_CONFIG;
  // A MISO line stuck low reads angle 0 with valid parity. A live sensor never sits on exactly 0.
  zero_time_ = encoder.getMechanicalAngle() == 0 ? zero_time_ + dt : 0;
  if (zero_time_ > 0.05f) pending_ |= FAULT_ENCODER;
  if (torque && cfg.needs_homing && turns.homed && home_state_ != HOME_MOVING && (angle_ < cfg.range_lo - 0.12f || angle_ > cfg.range_hi + 0.12f)) pending_ |= FAULT_RANGE;
  if (t_motor > 110 || thermal.rise > 90) pending_ |= FAULT_MOTOR_HOT;
}
uint16_t NodeAxis::faults() { uint16_t f = pending_; pending_ = 0; return f; }
Feedback NodeAxis::feedback() const {
  Feedback b = {}; b.angle = angle_; b.speed = speed_; b.iq = cal.joint_sign * motor.current.q; b.homed = homed(); b.limiting = limiting;
  return b;
}
}  // namespace mt6
