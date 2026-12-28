// Everything a driver board does besides the FOC loop: CAN, state machine, gate supply, temperatures
// and the serial console used for commissioning.
#pragma once
#include "axis.h"
#include "mt6_can.h"
#include "mt6_state.h"
namespace mt6 {
struct BoardPins { int gate_enable, vbus, can_tx, can_rx, ntc_board; };

class NodeApp {
 public:
  NodeApp(const BoardPins &p, NodeAxis **axes, int count) : pins_(p), axes_(axes), count_(count) {}
  void begin(uint16_t extra_faults = 0);
  void loop();                                      // FOC loop, runs on core 1 without pauses
 private:
  // written by the CAN task, read by the FOC loop, always under lock_
  struct Inbox {
    Command cmd[2] = {}; Home home_frame = {}; uint32_t cmd_ms = 0; uint8_t seq = 0;
    bool stop = false, fresh = false, home = false;
  };
  static void can_task(void *self);                 // core 0
  void on_frame(const Frame &f);
  void gate(bool on);
  void drive_axes(const Inbox &in, float dt);
  void console();
  void run_command(char *line);
  void calibrate_current(NodeAxis &a, char phase, float volts, float seconds);
  void slow_checks(uint32_t now);
  void telemetry(uint32_t now);

  BoardPins pins_;
  NodeAxis **axes_;
  int count_;
  Can can_;
  NodeMachine machine_;
  portMUX_TYPE lock_ = portMUX_INITIALIZER_UNLOCKED;
  Inbox inbox_;
  bool gate_on_ = false, bench_ = false;
  float vbus_ = 0, t_board_ = NAN, dt_ = 1e-4f;
  uint32_t last_us_ = 0, last_slow_ = 0, last_health_ = 0, loops_ = 0, loop_hz_ = 0;
  uint16_t boot_faults_ = 0;
  Debounce ov_{3}, uv_{20};
  char line_[64]; int len_ = 0;
};
}  // namespace mt6
