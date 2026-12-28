// Master: ESP32 DevKit V1 with an MPU-6050 class sensor. Reads the IMU, balances, talks to the drivers
// over CAN, and switches the motor power. Never tested on hardware: follow ELECTRONICS_GUIDE.md.
//
// One control tick, 400 Hz:  IMU read -> filter -> controller with the feedback of the previous tick
//                            -> two command frames -> the six axes answer
#include <Arduino.h>
#include <Preferences.h>
#include <esp_timer.h>
#include "imu.h"
#include "mt6_balance.h"
#include "mt6_can.h"
#include "mt6_state.h"
#include "policy_weights.h"
#if MT6_BLUETOOTH
#include <BluetoothSerial.h>
static BluetoothSerial Remote;
#endif
using namespace mt6;

// ---- pins, see wiring/PINMAPS.md
constexpr int PIN_CAN_TX = 17, PIN_CAN_RX = 16, PIN_SDA = 21, PIN_SCL = 22;
constexpr int PIN_VBAT = 36, PIN_VBUS = 39, PIN_VSTOP = 34;      // dividers 75k over 10k
constexpr int PIN_RELAY = 25, PIN_FAN = 26, PIN_BUZZER = 27, PIN_BUTTON = 32, PIN_CHOPPER = 33, PIN_LED = 2;
constexpr float DIVIDER = 8.5f;

constexpr float DT = 0.0025f;
constexpr float SIT_LENGTH = 0.150f;                               // m, hip axis to axle, just above the crouch pose
constexpr float MAX_BATTERY_W = 600.0f;                            // about 52 A at 11.5 V, XT60 and fuse limit
constexpr float HOME_IQ = 2.0f, HOME_SPEED = 0.6f;                 // A, rad/s

// ---- shared data, always under `lock`
static portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
static AxisStatus axis_data[AXES + 1];
static Health axis_health[AXES + 1];
struct Commands { float speed = 0, yaw = 0, length = 0; uint32_t ms = 0; bool home = false, arm = false, sit = false, disarm = false, clear = false, policy = false; };
static Commands ask;
struct Shown { MasterState state; uint16_t faults; float pitch, roll, vbat, vbus, vstop, speed, length, scale; bool relay, stop, imu, policy; uint32_t tick_us, policy_us, late; float iq[6]; } shown;

static Can can;
static Imu imu;
static GravityFilter gravity;
static Balance balance;
static Supervisor supervisor;
static TaskHandle_t control_handle;
static Preferences store;

// The weights are copied from flash to RAM. A 128/96/64 network has 90 kB, more than the 32 kB flash
// cache, and reading it from flash at every step would take several milliseconds.
static PolicyNet policy = {};
static void load_policy() {
  if (!POLICY.valid() || POLICY.design_crc != DESIGN_CRC) return;
  PolicyNet p = POLICY;
  for (int i = 0; i < p.layers; i++) {
    size_t n = sizeof(float) * p.size[i + 1], m = n * p.size[i];
    float *w = static_cast<float *>(malloc(m)), *b = static_cast<float *>(malloc(n));
    if (!w || !b) { Serial.println("no memory for the policy"); return; }
    memcpy(w, POLICY.weight[i], m); memcpy(b, POLICY.bias[i], n); p.weight[i] = w; p.bias[i] = b;
  }
  policy = p;
}

static float stand_length() { return THIGH * cosf(STAND_HIP) + SHANK * cosf(STAND_HIP + STAND_KNEE); }

// ================================ motor power =====================================================
struct Power {
  float vbat = 0, vbus = 0, vstop = 0, slow_vbat = 0;
  bool relay = false, pressed = true, welded = false, open_contact = false;
  uint32_t ok_since = 0, pressed_since = 0, relay_since = 0, full_since = 0;
  static float volts(int pin) { return analogReadMilliVolts(pin) * 1e-3f * DIVIDER; }
  void update(uint32_t now, bool allowed) {
    vbat += 0.3f * (volts(PIN_VBAT) - vbat); vbus += 0.3f * (volts(PIN_VBUS) - vbus); vstop += 0.5f * (volts(PIN_VSTOP) - vstop);
    if (slow_vbat < 1) slow_vbat = vbat; else slow_vbat += DT / 1.0f * (vbat - slow_vbat);
    bool p = vstop < 0.5f * vbat || vbat < 6;             // a USB-powered board also counts as stopped
    if (p && !pressed) pressed_since = now;
    pressed = p;
    if (pressed && vbat > 6 && now - pressed_since > 3000 && vbus > 5) welded = true;   // the caps should be empty by now
    // Precharge done: the driver logic alone keeps the bus at 85 to 94 % of the battery, see power_budget_output.txt.
    if (!(vbus > 0.80f * vbat && vbat > 6)) ok_since = now;
    // Relay commanded but the bus sags as soon as homing or balancing draws current: contact open or main path broken.
    if (!relay || vbus > 0.85f * vbat) full_since = now;
    if (relay && now - relay_since > 100 && now - full_since > 20) open_contact = true;
    if (!allowed) open_contact = false;
    bool want = allowed && !pressed && !welded && !open_contact && (relay || now - ok_since > 100);
    if (want && !relay) relay_since = now;
    relay = want;
    digitalWrite(PIN_RELAY, relay); digitalWrite(PIN_FAN, relay);
  }
  bool ready(uint32_t now) const { return relay && now - relay_since > 50; }
  bool low() const { return slow_vbat < PACK_MIN_V; }
};
static Power power;

// ================================ CAN receive, core 0 =============================================
static void can_task(void *) {
  Frame f; Feedback b; Health h; uint8_t id; uint32_t t = 0;
  for (;;) {
    if (can.receive(f, 5)) {
      uint32_t now = millis();
      if (unpack(f, b, id)) { portENTER_CRITICAL(&lock); axis_data[id].fast = b; axis_data[id].fast_ms = now; portEXIT_CRITICAL(&lock); }
      else if (unpack(f, h, id)) { portENTER_CRITICAL(&lock); axis_health[id] = h; portEXIT_CRITICAL(&lock); }
    }
    if (millis() - t > 20) { t = millis(); can.service(); }
  }
}

// ================================ control, core 1, 400 Hz =========================================
static void tick(uint32_t now) {
  MasterMachine &machine = supervisor.machine;
  static uint8_t seq = 0; static uint32_t n = 0, stop_sent = 0, home_sent = 0, status_sent = 0;
  static bool was_stopped = true, use_policy = false;
  static float length = 0.2f, speed_ref = 0, yaw_ref = 0, action[ACT] = {0}, policy_t = 0;
  n++; seq = (seq + 1) & 15;

  AxisStatus d[AXES + 1]; Commands c;
  portENTER_CRITICAL(&lock);
  memcpy(d, axis_data, sizeof d); c = ask; ask.home = ask.arm = ask.sit = ask.disarm = ask.clear = false;
  portEXIT_CRITICAL(&lock);

  imu.update();
  if (imu.calibrated) gravity.update(imu.gyro, imu.accel, DT);
  float pitch = gravity.pitch(), roll = gravity.roll();

  // ---- joints. Index 0 left, 1 right
  BalanceInput in = {};
  in.pitch = pitch; in.pitch_rate = imu.gyro.y; in.yaw_rate = imu.gyro.z; in.dt = DT;
  for (int s = 0; s < 2; s++) {
    const Feedback &a = d[LEFT_A + 2 * s].fast, &b = d[LEFT_B + 2 * s].fast;
    in.q[s] = joint_angles({a.angle, b.angle}); in.dq[s] = joint_angles({a.speed, b.speed});
    in.dw[s] = d[LEFT_W + s].fast.speed;
  }
  float knee = 0.5f * (in.q[0].knee + in.q[1].knee);
  float measured = 2 * THIGH * cosf(knee / 2);

  // ---- state
  power.update(now, machine.faults == 0);                 // a fault also opens the relay, `clear` closes it again
  MasterInputs m = {};
  m.stop_pressed = power.pressed || power.welded; m.bus_ready = power.ready(now);
  m.imu_ok = imu.ok() && gravity.ready;
  float lean = machine.torque() ? 0.6f : 0.15f;           // limit while running, and for the start
  m.upright = fabsf(pitch) < lean && fabsf(roll) < 0.6f;
  m.seated = length <= SIT_LENGTH + 0.002f && measured < SIT_LENGTH + 0.02f;
  m.ask_home = c.home; m.ask_arm = c.arm && !power.low(); m.ask_disarm = c.disarm;
  m.ask_sit = c.sit || power.low(); m.ask_clear = c.clear;
  MasterState before = machine.state;
  Supervisor::Out o = supervisor.step(m, d, now);
  if (power.welded) machine.faults |= FAULT_CONFIG;
  if (machine.state == M_ARMED && before != M_ARMED) { balance.reset(); length = measured; speed_ref = yaw_ref = 0; use_policy = false; }

  // ---- references, slowly changing
  if (int32_t(now - c.ms) > 1000) c.speed = c.yaw = 0;             // remote control lost
  float goal = machine.state == M_SITTING ? SIT_LENGTH : clampf(c.length > 0 ? c.length : stand_length(), SIT_LENGTH, 0.285f);
  length += clampf(goal - length, -0.12f * DT, 0.12f * DT);
  speed_ref += clampf(c.speed - speed_ref, -0.5f * DT, 0.5f * DT);
  yaw_ref += clampf(c.yaw - yaw_ref, -3.0f * DT, 3.0f * DT);
  in.speed_ref = speed_ref; in.yaw_ref = yaw_ref; in.leg_length = length;

  // ---- torque
  float iq[6] = {0};                                      // left A B W, right A B W
  uint32_t policy_us = shown.policy_us;
  if (machine.torque()) {
    bool can_switch = machine.state == M_ARMED && policy.valid() && fabsf(length - stand_length()) < 0.005f;
    if (c.policy && !use_policy && can_switch) { use_policy = true; policy_t = 0; memset(action, 0, sizeof action); }
    if (!c.policy || machine.state != M_ARMED) use_policy = false;
    if (!use_policy) {
      AxisTorques t = balance.step(in);
      for (int s = 0; s < 2; s++) { iq[3 * s] = iq_from_torque(t.leg[s].a); iq[3 * s + 1] = iq_from_torque(t.leg[s].b); iq[3 * s + 2] = iq_from_torque(t.wheel[s]); }
    } else {
      if (n % 4 == 0) {                                   // 100 Hz
        PolicyInput p = {{imu.gyro.x, imu.gyro.y, imu.gyro.z}, {gravity.g.x, gravity.g.y, gravity.g.z},
                         {in.q[0].hip, in.q[0].knee, in.q[1].hip, in.q[1].knee},
                         {in.dq[0].hip, in.dq[0].knee, in.dw[0], in.dq[1].hip, in.dq[1].knee, in.dw[1]},
                         {speed_ref, yaw_ref, stand_height(), 0},
                         {sinf(8.4823f * policy_t), cosf(8.4823f * policy_t), fminf(policy_t / policy.episode_s, 1)}};   // 2 pi 1.35 Hz
        float obs[OBS]; uint32_t u = micros();
        build_observation(p, action, obs); policy.run(obs, action);
        policy_us = micros() - u; policy_t += 4 * DT;
      }
      for (int i = 0; i < 6; i++) iq[i] = action_to_iq(action[i], i);
    }
  }
  const float leg_max = LEG_PEAK_DC / DC_PER_PHASE, wheel_max = WHEEL_PEAK_DC / DC_PER_PHASE;
  float w[6];
  for (int i = 0; i < 6; i++) {
    float lim = i % 3 == 2 ? wheel_max : leg_max; iq[i] = clampf(iq[i], -lim, lim);
    int s = i / 3; w[i] = d[i % 3 == 2 ? LEFT_W + s : LEFT_A + 2 * s + i % 3].fast.speed;
  }
  float scale = power_scale(iq, w, MAX_BATTERY_W);
  // The wheels keep the robot upright, so the legs give way first. Wheels alone are far below the limit.
  for (int i = 0; i < 6; i++) if (i % 3 != 2) iq[i] *= scale;

  // ---- send
  if (o.stop != was_stopped || now - stop_sent >= 50) { was_stopped = o.stop; stop_sent = now; can.send(pack(Safety{o.stop})); }
  can.send(pack(Command{iq[0], iq[1], iq[2], o.mode, seq, o.clear}, false));
  can.send(pack(Command{iq[3], iq[4], iq[5], o.mode, seq, o.clear}, true));
  if (machine.state == M_HOMING && now - machine.since > 50 && now - home_sent >= 100) {
    // The robot sits on its wheels in the crouch. Positive A swings the knee back and up, negative B
    // swings the wheel forward: both fold the leg.
    home_sent = now; uint8_t want_a = 0, want_b = 0;
    for (int i = LEFT_A; i <= RIGHT_B; i++) if (!d[i].fast.homed && d[i].fast.state == NODE_DISARMED) (i == LEFT_A || i == RIGHT_A ? want_a : want_b) |= mask(i);
    if (want_a) can.send(pack(Home{want_a, HOME_IQ, HOME_SPEED, 60}));
    if (want_b) can.send(pack(Home{want_b, -HOME_IQ, HOME_SPEED, 60}));
  }
  if (now - status_sent >= 100) {
    status_sent = now;
    can.send(pack(MasterStatus{machine.state, power.relay, power.pressed, supervisor.in.all_homed, power.vbat, power.vbus, machine.faults}));
  }
  portENTER_CRITICAL(&lock);
  shown.state = machine.state; shown.faults = machine.faults; shown.pitch = pitch; shown.roll = roll; shown.speed = Balance::ground_speed(in); shown.length = measured;
  shown.vbat = power.vbat; shown.vbus = power.vbus; shown.vstop = power.vstop; shown.relay = power.relay; shown.stop = power.pressed; shown.scale = scale;
  shown.imu = m.imu_ok; shown.policy = use_policy; shown.policy_us = policy_us; memcpy(shown.iq, iq, sizeof iq);
  portEXIT_CRITICAL(&lock);
}
static void control_task(void *) {
  for (;;) {
    uint32_t missed = ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(100));
    uint32_t u = micros(); tick(millis()); u = micros() - u;
    if (missed > 1) shown.late += missed - 1;
    if (u > shown.tick_us) shown.tick_us = u;
  }
}

// ================================ console: USB or Bluetooth =======================================
static const char HELP[] =
    "i            status            nodes        one line per motor\n"
    "clear        after a fault     home         legs on the crouch stops first\n"
    "arm / disarm / sit             log <on|off> 20 lines per second\n"
    "v <m/s>  y <rad/s>             repeat at least once per second\n"
    "z <m>        leg length 0.15 to 0.285\n"
    "gain <name> <value>            pitch rate speed pos yaw trim kp kd tilt\n"
    "gains / save                   show, store in flash\n"
    "policy <on|off>                only when standing, needs exported weights\n";
struct Named { const char *name; float *value; };
static Named gains[] = {{"pitch", &balance.g.pitch}, {"rate", &balance.g.pitch_rate}, {"speed", &balance.g.speed}, {"pos", &balance.g.position}, {"yaw", &balance.g.yaw_rate},
                        {"trim", &balance.g.trim}, {"kp", &balance.g.leg_kp}, {"kd", &balance.g.leg_kd}, {"tilt", &gravity.time_constant}};
static bool logging = false;

static void run_command(char *line, Stream &out) {
  char w[12] = {0}, p1[12] = {0}, p2[12] = {0}; sscanf(line, "%11s %11s %11s", w, p1, p2);
  String c(w); Commands n; Shown s;
  portENTER_CRITICAL(&lock); n = ask; s = shown; portEXIT_CRITICAL(&lock);
  auto put = [&]() { portENTER_CRITICAL(&lock); ask = n; portEXIT_CRITICAL(&lock); };
  if (c == "?") out.print(HELP);
  else if (c == "i") {
    out.printf("state %d faults 0x%04X  relay %d stop %d imu %d (id 0x%02X, zero %d)\n", s.state, s.faults, s.relay, s.stop, s.imu, imu.chip, imu.calibrated);
    out.printf("battery %.2f V  bus %.2f V  stop line %.2f V  chopper %s\n", s.vbat, s.vbus, s.vstop, digitalRead(PIN_CHOPPER) ? "off" : "ON");
    out.printf("pitch %.3f roll %.3f rad  speed %.2f m/s  leg %.3f m  tick max %u us  late %u  policy %d %u us  CAN lost %u\n", s.pitch, s.roll, s.speed, s.length, unsigned(s.tick_us), unsigned(s.late), s.policy, unsigned(s.policy_us), unsigned(can.dropped()));
  }
  else if (c == "nodes") {
    static const char *names[] = {"", "left A", "left B", "right A", "right B", "left W", "right W"};
    for (int i = 1; i <= AXES; i++) {
      portENTER_CRITICAL(&lock); AxisStatus d = axis_data[i]; Health h = axis_health[i]; portEXIT_CRITICAL(&lock);
      if (!d.fast_ms) { out.printf("%-8s never heard\n", names[i]); continue; }
      out.printf("%-8s age %u ms state %d homed %d q %.3f rad  w %.2f  iq %.2f A  bus %.2f V  motor %.0f C  board %.0f C  I2t %u%%  loop %.1f kHz  faults 0x%04X\n", names[i], unsigned(millis() - d.fast_ms), d.fast.state, d.fast.homed,
                 d.fast.angle, d.fast.speed, d.fast.iq, h.vbus, h.t_motor, h.t_board, h.i2t_percent, h.loop_khz_x10 * 0.1f, h.faults);
    }
  }
  else if (c == "clear") { n.clear = true; n.policy = false; put(); }
  else if (c == "home") { n.home = true; put(); }
  else if (c == "arm") { n.arm = true; n.policy = false; n.speed = n.yaw = n.length = 0; put(); }
  else if (c == "disarm") { n.disarm = true; put(); }
  else if (c == "sit") { n.sit = true; put(); }
  else if (c == "v" || c == "y") { float x = atof(p1); if (c == "v") n.speed = clampf(x, -0.6f, 0.6f); else n.yaw = clampf(x, -1.5f, 1.5f); n.ms = millis(); put(); }
  else if (c == "z") { n.length = clampf(atof(p1), SIT_LENGTH, 0.285f); put(); }
  else if (c == "policy") { n.policy = !strcmp(p1, "on"); put(); if (n.policy && !policy.valid()) out.println("no weights for this design"); }
  else if (c == "log") logging = !strcmp(p1, "on");
  else if (c == "gains") for (auto &g : gains) out.printf("%-6s %.4f\n", g.name, *g.value);
  else if (c == "gain") { for (auto &g : gains) if (!strcmp(g.name, p1)) { *g.value = atof(p2); out.printf("%s = %.4f\n", g.name, *g.value); } }
  else if (c == "save") {
    if (s.state == M_ARMED || s.state == M_SITTING) out.println("refused: armed");   // flash writes pause both cores
    else { for (auto &g : gains) store.putFloat(g.name, *g.value); out.println("saved"); }
  }
  else out.println("unknown, type ?");
}
static void read_console(Stream &in, char *line, int &len) {
  while (in.available()) {
    char ch = char(in.read());
    if (ch == '\n' || ch == '\r') { line[len] = 0; if (len) run_command(line, in); len = 0; }
    else if (len < 47) line[len++] = ch;
  }
}
// One button does the whole start: each long press is the next step, a short press while standing sits down.
static void button(uint32_t now) {
  static uint32_t down = 0; static bool used = false;
  if (digitalRead(PIN_BUTTON)) {
    if (down && !used && now - down > 30 && shown.state == M_ARMED) { portENTER_CRITICAL(&lock); ask.sit = true; portEXIT_CRITICAL(&lock); }
    down = 0; used = false; return;
  }
  if (!down) down = now;
  if (used || now - down < 1000) return;
  used = true;
  portENTER_CRITICAL(&lock);
  if (shown.state == M_FAULT) ask.clear = true;
  else if (shown.state == M_DISARMED) ask.home = true;
  else if (shown.state == M_READY) { ask.arm = true; ask.policy = false; ask.speed = ask.yaw = ask.length = 0; }
  portEXIT_CRITICAL(&lock);
}

void setup() {
  digitalWrite(PIN_RELAY, LOW); pinMode(PIN_RELAY, OUTPUT); pinMode(PIN_FAN, OUTPUT); pinMode(PIN_BUZZER, OUTPUT); pinMode(PIN_LED, OUTPUT);
  pinMode(PIN_BUTTON, INPUT_PULLUP); pinMode(PIN_CHOPPER, INPUT_PULLUP);
  Serial.begin(115200);
#if MT6_BLUETOOTH
  Remote.begin("MiniTRON-6");
#endif
  store.begin("master", false);
  for (auto &g : gains) *g.value = store.getFloat(g.name, *g.value);
  shown = Shown();
  load_policy();
  if (!imu.begin(PIN_SDA, PIN_SCL)) Serial.println("IMU not found");
  if (!can.begin(PIN_CAN_TX, PIN_CAN_RX, true)) Serial.println("CAN driver failed");
  xTaskCreatePinnedToCore(can_task, "can", 4096, nullptr, 10, nullptr, 0);
  xTaskCreatePinnedToCore(control_task, "control", 8192, nullptr, 20, &control_handle, 1);
  esp_timer_create_args_t a = {}; a.callback = [](void *) { xTaskNotifyGive(control_handle); }; a.name = "tick";
  esp_timer_handle_t h; esp_timer_create(&a, &h); esp_timer_start_periodic(h, 2500);
  Serial.println("MiniTRON-6 master. Type ? for help.");
}

void loop() {
  static char usb[48]; static int usb_n = 0; static uint32_t log_ms = 0;
  uint32_t now = millis();
  read_console(Serial, usb, usb_n);
#if MT6_BLUETOOTH
  static char bt[48]; static int bt_n = 0; read_console(Remote, bt, bt_n);
#endif
  button(now);
  // LED: off = boot, slow = disarmed, double speed = ready, on = armed, flicker = fault
  int half = shown.state == M_ARMED ? 0 : shown.state == M_FAULT ? 60 : shown.state == M_READY ? 250 : 700;
  digitalWrite(PIN_LED, half == 0 || (now / half) % 2);
  bool low = shown.vbat > 6 && shown.vbat < PACK_MIN_V;
  digitalWrite(PIN_BUZZER, (low && now % 1000 < 150) || (shown.state == M_FAULT && now % 3000 < 60));
  if (logging && now - log_ms >= 50) {
    log_ms = now; Shown s; portENTER_CRITICAL(&lock); s = shown; portEXIT_CRITICAL(&lock);
    Serial.printf("%u,%d,%.4f,%.3f,%.3f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f\n", unsigned(now), s.state, s.pitch, s.speed, s.length, s.vbat, s.iq[0], s.iq[1], s.iq[2], s.iq[3], s.iq[4], s.iq[5], s.scale);
  }
  delay(2);
}
