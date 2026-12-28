// One motor: FOC current loop, calibration, limits, homing. A leg board owns one, the wheel board two.
#pragma once
#include <SimpleFOC.h>
#include "current_sense.h"
#include "mt6816.h"
#include "mt6_angle.h"
#include "mt6_limits.h"
#include "mt6_protocol.h"
namespace mt6 {
struct AxisPins { int pwm_a, pwm_b, pwm_c, sense_a, sense_b, enc_sck, enc_miso, enc_mosi, enc_cs, ntc_motor; };
struct AxisConfig {
  float shunt_ohm, peak_dc, cont_dc, trip_iq;       // trip_iq in ampere phase amplitude
  uint32_t enc_hz;
  bool needs_homing;
  float home_output;                                // joint angle of the crouch stop, rad
  float range_lo, range_hi;                         // rad, ignored for wheels
};
// Stored in flash after commissioning. Belongs to one board + motor + magnet set.
struct AxisCalibration {
  uint32_t magic = 0;
  uint8_t axis = 0, version = 2;
  int8_t foc_direction = 0;                         // SimpleFOC sensor direction
  int8_t joint_sign = 1;                            // +1 when positive Iq moves the joint in its + direction
  float zero_electric = 0, home_rotor = 0;
  float gain[2][2] = {{1, 1}, {1, 1}};              // phase A/B, positive/negative
  int8_t sense_sign[2] = {1, 1};                    // direction of the current amplifiers
  bool home_set = false;
  static constexpr uint32_t MAGIC = 0x4D543643;     // "MT6C"
};

class NodeAxis {
 public:
  NodeAxis(uint8_t id, const AxisPins &p, const AxisConfig &c, SPIClass &spi);
  uint16_t begin();                                 // returns fault bits
  void loop(float vbus, bool torque, float dt);     // one FOC pass
  uint16_t faults();                                // faults seen since the last call
  void set_target(float iq) { iq_target_ = iq; }    // joint sign convention, ampere amplitude
  void start_homing(const Home &h);
  bool home_done() const { return home_state_ == HOME_OK; }
  bool home_failed() const { return home_state_ == HOME_BAD; }
  bool homed() const { return !cfg.needs_homing || turns.homed; }
  Feedback feedback() const;
  float speed() const { return speed_; }
  // commissioning, called from the serial console with the gate supply on
  bool align();
  void set_home_here();
  void hold_vector(float volts, float electrical);  // constant field for the current calibration
  bool save(); bool load();

  uint8_t id;
  AxisPins pins; AxisConfig cfg;
  MT6816 encoder; ShuntSense sense;
  BLDCDriver3PWM driver; BLDCMotor motor;
  AxisCalibration cal;
  TurnResolver turns; I2t i2t; ThermalModel thermal;
  float t_motor = NAN;
  bool limiting = false;
 private:
  enum HomeState { HOME_IDLE, HOME_MOVING, HOME_OK, HOME_BAD };
  float homing_current(float dt);
  float iq_target_ = 0, speed_ = 0, angle_ = 0;
  Home home_ = {};
  HomeState home_state_ = HOME_IDLE;
  float home_time_ = 0, home_still_ = 0, home_ref_ = 0;
  Debounce trip_;
  uint16_t pending_ = 0;
  float zero_time_ = 0;
};
}  // namespace mt6
