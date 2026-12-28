#include "node_app.h"
#include "mt6_kinematics.h"
#include <current_sense/hardware_specific/esp32/esp32_adc_driver.h>
namespace mt6 {
constexpr float VIN_RATIO = 8.5f;                   // 7.5k over 1k on both boards, official schematics

void NodeApp::gate(bool on) {
  // M_EN is the enable of the 10 V / 12 V gate-supply converter, not of the gate driver. Falling
  // edge: PWM is already at zero (phases shorted low), then the supply decays in about 40 to 100 ms
  // and all six FETs turn off.
  if (on == gate_on_) return;
  digitalWrite(pins_.gate_enable, on); gate_on_ = on;
  if (on) delay(15);                                // converter soft start and bootstrap charge
}

void NodeApp::begin(uint16_t extra) {
  digitalWrite(pins_.gate_enable, LOW); pinMode(pins_.gate_enable, OUTPUT);   // IO12 must also be low at reset
  __adcAttachPin(uint8_t(pins_.vbus));
  if (pins_.ntc_board >= 0) __adcAttachPin(uint8_t(pins_.ntc_board));
  for (int i = 0; i < count_; i++) if (axes_[i]->pins.ntc_motor >= 0) __adcAttachPin(uint8_t(axes_[i]->pins.ntc_motor));
  Serial.begin(115200);
  uint16_t f = extra;
  for (int i = 0; i < count_; i++) f |= axes_[i]->begin();
  if (!can_.begin(pins_.can_tx, pins_.can_rx, false)) f |= FAULT_CAN_BUS_OFF;
  boot_faults_ = f;
  Serial.printf("MiniTRON-6 node, axis %u%s, boot faults 0x%04X. Type ? for help.\n", axes_[0]->id, count_ > 1 ? " and next" : "", f);
  xTaskCreatePinnedToCore(can_task, "can", 4096, this, 10, nullptr, 0);
  last_us_ = micros();
}

void NodeApp::can_task(void *self) {
  NodeApp &n = *static_cast<NodeApp *>(self); Frame f; uint32_t t = 0;
  for (;;) {
    if (n.can_.receive(f, 5)) n.on_frame(f);
    if (millis() - t > 20) { t = millis(); n.can_.service(); }
  }
}
void NodeApp::on_frame(const Frame &f) {
  Command c; bool right; Safety s; Home h;
  if (unpack(f, c, right)) {
    portENTER_CRITICAL(&lock_); inbox_.cmd[right] = c; inbox_.cmd_ms = millis(); inbox_.seq = c.seq; if (right) inbox_.fresh = true; portEXIT_CRITICAL(&lock_);
  } else if (unpack(f, s)) {
    portENTER_CRITICAL(&lock_); inbox_.stop = s.stop; portEXIT_CRITICAL(&lock_);
  } else if (unpack(f, h)) {
    portENTER_CRITICAL(&lock_); inbox_.home = true; inbox_.home_frame = h; portEXIT_CRITICAL(&lock_);
  }
}

static float commanded(const Command &c, uint8_t id) {
  if (id == LEFT_W || id == RIGHT_W) return c.iq_w;
  return id == LEFT_A || id == RIGHT_A ? c.iq_a : c.iq_b;
}

// Kept apart from loop(): GCC 8.4 for the ESP32 crashes at -O2 when both are one function.
__attribute__((noinline)) void NodeApp::drive_axes(const Inbox &in, float dt) {
  for (int i = 0; i < count_; i++) {
    NodeAxis &a = *axes_[i];
    bool right = a.id == RIGHT_A || a.id == RIGHT_B || a.id == RIGHT_W;
    const Command &c = in.cmd[right];
    float want = commanded(c, a.id);
    if (machine_.state != NODE_ARMED) want = 0;
    a.set_target(want);
    a.loop(vbus_, machine_.torque(), dt);
    if (in.fresh) {                                 // answer the command pair, arbitration sorts the nodes
      Feedback b = a.feedback(); b.state = machine_.state; b.fault = machine_.faults != 0; b.seq = in.seq;
      can_.send(pack(b, a.id));
    }
  }
}

void NodeApp::loop() {
  uint32_t us = micros(); float dt = (us - last_us_) * 1e-6f; last_us_ = us; loops_++;
  if (dt > 0.01f) dt = 0.01f;                       // after a console command
  if (bench_) { console(); return; }                // commissioning owns the motor

  Inbox in;
  portENTER_CRITICAL(&lock_); in = inbox_; inbox_.fresh = false; inbox_.home = false; portEXIT_CRITICAL(&lock_);
  uint32_t now = millis();                          // after the copy, so that no time stamp lies in the future
  const Command &any = in.cmd[axes_[0]->id == RIGHT_A || axes_[0]->id == RIGHT_B];

  if ((loops_ & 7) == 0) vbus_ += 0.2f * (adc_millivolt(pins_.vbus) * VIN_RATIO * 1e-3f - vbus_);

  NodeInputs x = {};
  x.homed = true; x.home_done = true;
  uint16_t f = boot_faults_;
  for (int i = 0; i < count_; i++) {
    f |= axes_[i]->faults(); x.homed &= axes_[i]->homed();
    x.home_done &= axes_[i]->home_done(); x.home_failed |= axes_[i]->home_failed();
    if (in.home && (in.home_frame.axes & mask(axes_[i]->id))) { x.home_request = true; }
  }
  if (can_.bus_off()) f |= FAULT_CAN_BUS_OFF;
  if (ov_(vbus_ > 21.0f)) f |= FAULT_OVERVOLTAGE;
  if (machine_.torque() && uv_(vbus_ < 9.0f)) f |= FAULT_UNDERVOLTAGE;
  if (t_board_ > 95) f |= FAULT_BOARD_HOT;
  if (machine_.torque() && loop_hz_ && loop_hz_ < 2000) f |= FAULT_LOOP_SLOW;
  x.faults_now = f; x.mode = any.mode; x.clear = any.clear_faults; x.stop = in.stop;
  x.command_age_ms = in.cmd_ms ? now - in.cmd_ms : 0xFFFF;

  NodeState before = machine_.state;
  machine_.step(x, now);
  if (machine_.state == NODE_HOMING && before != NODE_HOMING) for (int i = 0; i < count_; i++) axes_[i]->start_homing(in.home_frame);
  if (before != machine_.state) Serial.printf("state %d -> %d, faults 0x%04X\n", before, machine_.state, machine_.faults);

  gate(machine_.gate(now));
  drive_axes(in, dt);
  if (now - last_slow_ >= 10) slow_checks(now);
  if (now - last_health_ >= 100) telemetry(now);
  console();
}

void NodeApp::slow_checks(uint32_t now) {
  last_slow_ = now;
  if (pins_.ntc_board >= 0) t_board_ = ntc_celsius(adc_millivolt(pins_.ntc_board));
  for (int i = 0; i < count_; i++) if (axes_[i]->pins.ntc_motor >= 0) axes_[i]->t_motor = ntc_celsius(adc_millivolt(axes_[i]->pins.ntc_motor));
}
void NodeApp::telemetry(uint32_t now) {
  loop_hz_ = loops_ * 1000 / (now - last_health_); loops_ = 0; last_health_ = now;
  for (int i = 0; i < count_; i++) {
    NodeAxis &a = *axes_[i]; Health h;
    h.vbus = vbus_; h.faults = machine_.faults; h.i2t_percent = uint8_t(a.i2t.percent());
    h.t_motor = a.t_motor == a.t_motor ? a.t_motor : 25 + a.thermal.rise;      // model when no thermistor is fitted
    h.t_board = t_board_ == t_board_ ? t_board_ : -40;                          // -40 means not measured
    h.loop_khz_x10 = uint8_t(loop_hz_ / 100 > 255 ? 255 : loop_hz_ / 100);
    can_.send(pack(h, a.id));
  }
}

// ================================ serial console =================================================
// Bench only: one board, motor free, current-limited supply. Refused while the robot is armed.
void NodeApp::console() {
  while (Serial.available()) {
    char ch = char(Serial.read());
    if (ch == '\n' || ch == '\r') { line_[len_] = 0; if (len_) run_command(line_); len_ = 0; }
    else if (len_ < int(sizeof line_) - 1) line_[len_++] = ch;
  }
}
static const char HELP[] =
    "i                show state, voltages, calibration\n"
    "bench            take the motor away from CAN (bench off to return)\n"
    "n <0|1>          choose the motor on the dual board\n"
    "align            encoder direction and electrical zero, rotor turns 51 degrees\n"
    "sign <1|-1>      joint sign, see the spin test\n"
    "spin <A> <s>     constant Iq, at most 3 A and 3 s, prints speed\n"
    "pulse <A> <s>    up to 17.3 A for 0.3 s, output arm fixed on a scale\n"
    "field <A|B> <V> <s>   steady current in one phase for the clamp-meter calibration\n"
    "gain <A|B> <+|-> <k>  measured current divided by shown current\n"
    "home             store this position as the crouch stop\n"
    "save             write calibration to flash\n";

void NodeApp::calibrate_current(NodeAxis &a, char phase, float volts, float seconds) {
  // Electrical angle 0 puts +I in A and -I/2 in B and C. 120 degrees puts +I in B.
  // Negative volts reverse the current, which checks the other half of the range.
  volts = clampf(volts, -4.0f, 4.0f); seconds = clampf(seconds, 0.05f, 2.0f);
  if (fabsf(volts) > 1.5f) seconds = fminf(seconds, 0.3f);                      // above about 6 A: short pulses only
  int k = phase == 'B' || phase == 'b'; float el = k * 2.0943951f; double s = 0, mv = 0; int n = 0;
  gate(true); a.driver.voltage_power_supply = a.driver.voltage_limit = vbus_;
  uint32_t t0 = millis(), len = uint32_t(seconds * 1000);
  while (millis() - t0 < len) {
    float ramp = clampf((millis() - t0) / (0.3f * len), 0, 1);
    a.hold_vector(volts * ramp, el);
    if (ramp >= 1) { s += k ? a.sense.last.b : a.sense.last.a; mv += a.sense.last_mv[k]; n++; }
  }
  a.driver.setPwm(0, 0, 0);
  Serial.printf("phase %c: %.3f A shown at %.1f mV, zero %.1f mV\n", k ? 'B' : 'A', s / n, mv / n, a.sense.cal[k].zero_mv);
}

void NodeApp::run_command(char *line) {
  static int sel = 0; NodeAxis &a = *axes_[sel < count_ ? sel : 0];
  char w[12] = {0}, p1[12] = {0}, p2[12] = {0}, p3[12] = {0};
  sscanf(line, "%11s %11s %11s %11s", w, p1, p2, p3); String c(w);
  if (c == "?") { Serial.print(HELP); return; }
  if (c == "i") {
    Serial.printf("axis %u state %d faults 0x%04X bus %.2f V loop %u Hz board %.0f C\n", a.id, machine_.state, machine_.faults, vbus_, unsigned(loop_hz_), t_board_);
    Serial.printf("rotor %.4f rad, errors %u, homed %d, dir %d, sign %d, zero %.3f, home %.4f\n", a.encoder.getMechanicalAngle(), unsigned(a.encoder.errors()), a.homed(), a.cal.foc_direction, a.cal.joint_sign, a.cal.zero_electric, a.cal.home_rotor);
    Serial.printf("sense zero %.1f %.1f mV, signs %d %d, gains %.3f %.3f %.3f %.3f\n", a.sense.cal[0].zero_mv, a.sense.cal[1].zero_mv, a.cal.sense_sign[0], a.cal.sense_sign[1], a.cal.gain[0][0], a.cal.gain[0][1], a.cal.gain[1][0], a.cal.gain[1][1]);
    return;
  }
  if (c == "bench") {
    if (machine_.torque()) { Serial.println("refused: armed"); return; }
    bench_ = strcmp(p1, "off") != 0; gate(false); Serial.println(bench_ ? "bench mode" : "CAN mode"); return;
  }
  if (!bench_) { Serial.println("type bench first"); return; }
  vbus_ = adc_millivolt(pins_.vbus) * VIN_RATIO * 1e-3f;
  if (c == "n") sel = atoi(p1);
  else if (c == "align") { gate(true); a.driver.voltage_power_supply = a.driver.voltage_limit = vbus_; bool ok = a.align(); gate(false); Serial.printf("align %s, dir %d, zero %.4f\n", ok ? "ok" : "FAILED", a.cal.foc_direction, a.cal.zero_electric); }
  else if (c == "sign") a.cal.joint_sign = atoi(p1) < 0 ? -1 : 1;
  else if (c == "spin" || c == "pulse") {
    if (!a.cal.foc_direction) { Serial.println("align first"); return; }
    static uint32_t last_pulse = 0; bool pulse = c == "pulse";
    if (pulse && last_pulse && millis() - last_pulse < 5000) { Serial.println("wait 5 s between pulses"); return; }
    float most = pulse ? a.cfg.peak_dc / DC_PER_PHASE : 3.0f, iq = clampf(atof(p1), -most, most), sec = clampf(atof(p2), 0.05f, pulse ? 0.3f : 3.0f);
    float sum = 0, low = 99; int n = 0; bool fast = false;
    gate(true); a.set_target(iq); uint32_t t0 = millis(), tp = 0, u = micros();
    while (millis() - t0 < sec * 1000) {
      uint32_t v = micros(); a.loop(vbus_, !fast, (v - u) * 1e-6f); u = v; fast = fabsf(a.speed()) > 15;   // rad/s at the gearbox
      uint16_t f = a.faults(); if (f & ~FAULT_RANGE) { Serial.printf("fault 0x%04X\n", f); break; }
      if (millis() - t0 > 500 * sec) { sum += a.feedback().iq; n++; low = fminf(low, adc_millivolt(pins_.vbus) * VIN_RATIO * 1e-3f); }
      if (!pulse && millis() - tp > 100) { tp = millis(); Serial.printf("iq %.2f A id %.2f A, joint speed %.2f rad/s\n", a.feedback().iq, a.motor.current.d, a.speed()); }
    }
    a.set_target(0); a.loop(vbus_, false, 1e-4f); gate(false); last_pulse = millis();
    Serial.printf("mean iq of the second half %.2f A, torque by the model %.3f Nm, lowest bus %.2f V\n", n ? sum / n : 0.0f, torque_from_iq(n ? sum / n : 0.0f), low);
  }
  else if (c == "field") { calibrate_current(a, p1[0], atof(p2), atof(p3)); gate(false); }
  else if (c == "gain") {
    float k = atof(p3); int ph = p1[0] == 'B' || p1[0] == 'b';
    if (k < 0.7f || k > 1.4f) { Serial.println("refused: outside 0.7 to 1.4, check the shunt value"); return; }
    a.cal.gain[ph][p2[0] == '-'] = k; if (p2[0] == '-') a.sense.cal[ph].gain_neg = k; else a.sense.cal[ph].gain_pos = k;
  }
  else if (c == "home") { a.set_home_here(); Serial.printf("home rotor angle %.4f\n", a.cal.home_rotor); }
  else if (c == "save") Serial.println(a.save() ? "saved, restart the board" : "SAVE FAILED");
  else Serial.println("unknown, type ?");
}
}  // namespace mt6
