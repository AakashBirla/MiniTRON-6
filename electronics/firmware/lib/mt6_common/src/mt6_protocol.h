// CAN protocol of MiniTRON-6. Classic CAN 2.0A, 11-bit identifiers, 1 Mbit/s, little endian.
// The same file is compiled into every board and into the host tests, and it must match
// communication/minitron6.dbc. tools/check_dbc.py compares the two.
#pragma once
#include <stdint.h>
#include <string.h>

namespace mt6 {

constexpr uint8_t PROTOCOL_VERSION = 1;

// ---- axes. Motor space: A turns the thigh, B turns the shin's absolute angle, W is the wheel.
enum Axis : uint8_t { AXIS_NONE = 0, LEFT_A = 1, LEFT_B = 2, RIGHT_A = 3, RIGHT_B = 4, LEFT_W = 5, RIGHT_W = 6 };
constexpr int AXES = 6;
constexpr uint8_t mask(uint8_t axis) { return uint8_t(1u << (axis - 1)); }
constexpr uint8_t ALL_AXES = 0x3F;

// ---- identifiers. A lower number wins arbitration.
enum Id : uint16_t {
  ID_SAFETY = 0x010,     // master -> all, stop or go, at once on a change and every 50 ms
  ID_HOME = 0x018,       // master -> nodes
  ID_CMD_LEFT = 0x020,   // master -> nodes, every control tick
  ID_CMD_RIGHT = 0x021,
  ID_MASTER = 0x040,     // master status, 10 Hz
  ID_FEEDBACK = 0x100,   // + axis, answer to each command pair
  ID_HEALTH = 0x200,     // + axis, 10 Hz
};

enum Mode : uint8_t { MODE_OFF = 0, MODE_BRAKE = 1, MODE_HOME = 2, MODE_TORQUE = 3 };

enum NodeState : uint8_t { NODE_BOOT = 0, NODE_DISARMED = 1, NODE_HOMING = 2, NODE_ARMED = 3, NODE_BRAKING = 4, NODE_FAULT = 5 };

// One bit per cause so several can be reported together.
enum Fault : uint16_t {
  FAULT_NONE = 0,
  FAULT_ENCODER = 1u << 0,        // parity, frozen or impossible angle
  FAULT_MAGNET = 1u << 1,         // MT6816 No_Mag_Warning
  FAULT_OVERCURRENT = 1u << 2,    // instantaneous phase current
  FAULT_CURRENT_SENSE = 1u << 3,  // offset out of range or phases swapped
  FAULT_OVERVOLTAGE = 1u << 4,
  FAULT_UNDERVOLTAGE = 1u << 5,
  FAULT_MOTOR_HOT = 1u << 6,
  FAULT_BOARD_HOT = 1u << 7,
  FAULT_CAN_TIMEOUT = 1u << 8,
  FAULT_CAN_BUS_OFF = 1u << 9,
  FAULT_NOT_CALIBRATED = 1u << 10,
  FAULT_HOMING = 1u << 11,        // stop not found, or found at the wrong rotor angle
  FAULT_RANGE = 1u << 12,         // outside the joint range
  FAULT_CONFIG = 1u << 13,        // strap, version or board mismatch
  FAULT_LOOP_SLOW = 1u << 14,
  FAULT_STOP = 1u << 15,          // stop button or stop frame
};

struct Frame {
  uint16_t id;
  uint8_t len;
  uint8_t data[8];
};

// ---- scaling
constexpr float LSB_CURRENT = 0.001f;    // A, phase amplitude of Iq
constexpr float LSB_ANGLE = 0.0001f;     // rad at the gearbox output, range +-3.2767
constexpr float LSB_SPEED = 0.005f;      // rad/s at the gearbox output, range +-163
constexpr float LSB_VOLT = 0.001f;       // V
constexpr int TEMP_OFFSET = 40;          // degC = byte - 40

inline int16_t quantize(float x, float lsb) {
  if (!(x == x)) return 0;               // NaN never becomes a torque
  float y = x / lsb;
  if (y > 32767.f) return 32767;
  if (y < -32767.f) return -32767;
  return int16_t(y >= 0 ? y + 0.5f : y - 0.5f);
}
inline void put16(uint8_t *p, uint16_t v) { p[0] = uint8_t(v); p[1] = uint8_t(v >> 8); }
inline uint16_t get16(const uint8_t *p) { return uint16_t(p[0] | (uint16_t(p[1]) << 8)); }
inline int16_t gets16(const uint8_t *p) { return int16_t(get16(p)); }
inline uint8_t temp_to_byte(float c) { float v = c + TEMP_OFFSET; return v < 0 ? 0 : v > 255 ? 255 : uint8_t(v + 0.5f); }

// ---- command of one side, 8 bytes, every control tick
struct Command {
  float iq_a, iq_b, iq_w;                // A phase amplitude, motor space, joint sign convention
  uint8_t mode;                          // enum Mode, applies to the three axes of this side
  uint8_t seq;                           // 0..15
  bool clear_faults;
};
inline Frame pack(const Command &c, bool right) {
  Frame f; f.id = right ? ID_CMD_RIGHT : ID_CMD_LEFT; f.len = 8;
  put16(f.data + 0, uint16_t(quantize(c.iq_a, LSB_CURRENT)));
  put16(f.data + 2, uint16_t(quantize(c.iq_b, LSB_CURRENT)));
  put16(f.data + 4, uint16_t(quantize(c.iq_w, LSB_CURRENT)));
  f.data[6] = uint8_t((c.mode & 0x07) | (c.clear_faults ? 0x08 : 0) | (PROTOCOL_VERSION << 4));
  f.data[7] = uint8_t(c.seq & 0x0F);
  f.data[7] = uint8_t(f.data[7] | ((f.data[7] ^ 0x0F) << 4));   // counter and its complement
  return f;
}
inline bool unpack(const Frame &f, Command &c, bool &right) {
  if ((f.id != ID_CMD_LEFT && f.id != ID_CMD_RIGHT) || f.len != 8) return false;
  if ((f.data[7] & 0x0F) != ((f.data[7] >> 4) ^ 0x0F)) return false;
  if ((f.data[6] >> 4) != PROTOCOL_VERSION) return false;
  right = f.id == ID_CMD_RIGHT;
  c.iq_a = gets16(f.data + 0) * LSB_CURRENT;
  c.iq_b = gets16(f.data + 2) * LSB_CURRENT;
  c.iq_w = gets16(f.data + 4) * LSB_CURRENT;
  c.mode = f.data[6] & 0x07; c.clear_faults = f.data[6] & 0x08; c.seq = f.data[7] & 0x0F;
  return c.mode <= MODE_TORQUE;
}

// ---- fast feedback of one axis, 8 bytes
struct Feedback {
  float angle, speed, iq;                // gearbox output rad, rad/s, phase amplitude A
  uint8_t state;                         // enum NodeState
  bool homed, limiting, fault;
  uint8_t seq;                           // echo of the command counter
};
inline Frame pack(const Feedback &b, uint8_t axis) {
  Frame f; f.id = uint16_t(ID_FEEDBACK + axis); f.len = 8;
  put16(f.data + 0, uint16_t(quantize(b.angle, LSB_ANGLE)));
  put16(f.data + 2, uint16_t(quantize(b.speed, LSB_SPEED)));
  put16(f.data + 4, uint16_t(quantize(b.iq, LSB_CURRENT)));
  f.data[6] = uint8_t((b.state & 0x07) | (b.homed ? 0x08 : 0) | (b.limiting ? 0x10 : 0) | (b.fault ? 0x20 : 0));
  f.data[7] = b.seq & 0x0F;
  return f;
}
inline bool unpack(const Frame &f, Feedback &b, uint8_t &axis) {
  if (f.id <= ID_FEEDBACK || f.id > ID_FEEDBACK + AXES || f.len != 8) return false;
  axis = uint8_t(f.id - ID_FEEDBACK);
  b.angle = gets16(f.data + 0) * LSB_ANGLE;
  b.speed = gets16(f.data + 2) * LSB_SPEED;
  b.iq = gets16(f.data + 4) * LSB_CURRENT;
  b.state = f.data[6] & 0x07; b.homed = f.data[6] & 0x08; b.limiting = f.data[6] & 0x10; b.fault = f.data[6] & 0x20;
  b.seq = f.data[7] & 0x0F;
  return true;
}

// ---- slow health of one axis, 8 bytes
struct Health {
  float vbus, t_motor, t_board;          // V, degC
  uint16_t faults;                       // enum Fault bits
  uint8_t i2t_percent, loop_khz_x10;     // 0..100, FOC loop rate in units of 0.1 kHz
};
inline Frame pack(const Health &h, uint8_t axis) {
  Frame f; f.id = uint16_t(ID_HEALTH + axis); f.len = 8;
  float v = h.vbus < 0 ? 0 : h.vbus > 65.f ? 65.f : h.vbus;
  put16(f.data + 0, uint16_t(v / LSB_VOLT + 0.5f));
  put16(f.data + 2, h.faults);
  f.data[4] = temp_to_byte(h.t_motor); f.data[5] = temp_to_byte(h.t_board);
  f.data[6] = h.i2t_percent; f.data[7] = h.loop_khz_x10;
  return f;
}
inline bool unpack(const Frame &f, Health &h, uint8_t &axis) {
  if (f.id <= ID_HEALTH || f.id > ID_HEALTH + AXES || f.len != 8) return false;
  axis = uint8_t(f.id - ID_HEALTH);
  h.vbus = get16(f.data + 0) * LSB_VOLT; h.faults = get16(f.data + 2);
  h.t_motor = float(f.data[4]) - TEMP_OFFSET; h.t_board = float(f.data[5]) - TEMP_OFFSET;
  h.i2t_percent = f.data[6]; h.loop_khz_x10 = f.data[7];
  return true;
}

// ---- stop frame, 2 bytes: the value and its complement, so a single damaged byte cannot release it
struct Safety { bool stop; };
inline Frame pack(const Safety &s) {
  Frame f; f.id = ID_SAFETY; f.len = 2; f.data[0] = s.stop ? 0x5A : 0x00; f.data[1] = uint8_t(~f.data[0]); return f;
}
inline bool unpack(const Frame &f, Safety &s) {
  if (f.id != ID_SAFETY || f.len != 2) return false;
  s.stop = !(f.data[0] == 0x00 && f.data[1] == 0xFF);   // anything that is not a clean "go" means stop
  return true;
}

// ---- homing request, 6 bytes
struct Home {
  uint8_t axes;                          // bit mask, see mask()
  float iq;                              // A phase amplitude, signed: direction towards the stop
  float speed;                           // rad/s limit at the gearbox output, positive
  uint8_t timeout_100ms;
};
inline Frame pack(const Home &h) {
  Frame f; f.id = ID_HOME; f.len = 6; f.data[0] = h.axes;
  put16(f.data + 1, uint16_t(quantize(h.iq, LSB_CURRENT)));
  put16(f.data + 3, uint16_t(quantize(h.speed, LSB_SPEED)));
  f.data[5] = h.timeout_100ms;
  return f;
}
inline bool unpack(const Frame &f, Home &h) {
  if (f.id != ID_HOME || f.len != 6) return false;
  h.axes = f.data[0]; h.iq = gets16(f.data + 1) * LSB_CURRENT; h.speed = gets16(f.data + 3) * LSB_SPEED; h.timeout_100ms = f.data[5];
  return h.speed > 0 && h.timeout_100ms > 0;
}

// ---- master status, 8 bytes
struct MasterStatus { uint8_t state; bool relay, stop_pressed, homed; float vbat, vbus; uint16_t faults; };
inline Frame pack(const MasterStatus &m) {
  Frame f; f.id = ID_MASTER; f.len = 8;
  f.data[0] = uint8_t((m.state & 0x0F) | (m.relay ? 0x10 : 0) | (m.stop_pressed ? 0x20 : 0) | (m.homed ? 0x40 : 0));
  f.data[1] = PROTOCOL_VERSION;
  put16(f.data + 2, uint16_t((m.vbat < 0 ? 0 : m.vbat) / LSB_VOLT + 0.5f));
  put16(f.data + 4, uint16_t((m.vbus < 0 ? 0 : m.vbus) / LSB_VOLT + 0.5f));
  put16(f.data + 6, m.faults);
  return f;
}
inline bool unpack(const Frame &f, MasterStatus &m) {
  if (f.id != ID_MASTER || f.len != 8 || f.data[1] != PROTOCOL_VERSION) return false;
  m.state = f.data[0] & 0x0F; m.relay = f.data[0] & 0x10; m.stop_pressed = f.data[0] & 0x20; m.homed = f.data[0] & 0x40;
  m.vbat = get16(f.data + 2) * LSB_VOLT; m.vbus = get16(f.data + 4) * LSB_VOLT; m.faults = get16(f.data + 6);
  return true;
}

// Bits on the wire for a standard data frame including the 3-bit gap. Worst case adds stuff bits.
constexpr int frame_bits(int bytes) { return 44 + 8 * bytes + 3; }
constexpr int frame_bits_worst(int bytes) { return frame_bits(bytes) + (34 + 8 * bytes - 1) / 4; }

}  // namespace mt6
