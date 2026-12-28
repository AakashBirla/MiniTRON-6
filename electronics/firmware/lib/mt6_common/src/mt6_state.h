// State machines of the driver nodes and of the master. No hardware access, so host tests can walk
// through every transition.
#pragma once
#include <stdint.h>
#include "mt6_protocol.h"
namespace mt6 {

// ================================ driver node ================================================
struct NodeInputs {
  uint16_t faults_now;      // faults present in this pass
  uint8_t mode;             // last commanded Mode
  uint32_t command_age_ms;  // time since the last valid command
  bool stop;                // safety frame says stop
  bool home_request;        // a Home frame for this axis has arrived
  bool home_done, home_failed;
  bool homed;               // legs only, wheels report true
  bool clear;               // clear_faults bit of the command
};
struct NodeMachine {
  static constexpr uint32_t COMMAND_TIMEOUT_MS = 25;    // ten missed ticks at 400 Hz
  static constexpr uint32_t BRAKE_MS = 1000;            // shorted phases, then the gate supply goes off
  NodeState state = NODE_BOOT;
  uint16_t faults = 0;      // latched
  uint32_t since = 0;       // time of the last state change

  void go(NodeState s, uint32_t now) { if (s != state) { state = s; since = now; } }
  void step(const NodeInputs &in, uint32_t now) {
    bool active = state == NODE_ARMED || state == NODE_HOMING;
    uint16_t f = in.faults_now;
    if (in.stop) f |= FAULT_STOP;
    if (active && in.command_age_ms > COMMAND_TIMEOUT_MS) f |= FAULT_CAN_TIMEOUT;
    if (state == NODE_HOMING && in.home_failed) f |= FAULT_HOMING;
    faults |= f;
    if (faults) {
      bool release = in.clear && in.mode == MODE_OFF && !f;   // the cause must be gone and torque off
      if (release) { faults = 0; go(NODE_DISARMED, now); }
      else go(NODE_FAULT, now);
      return;
    }
    switch (state) {
      case NODE_BOOT: go(NODE_DISARMED, now); break;
      case NODE_DISARMED:
        if (in.mode == MODE_HOME && in.home_request) go(NODE_HOMING, now);
        else if (in.mode == MODE_TORQUE && in.homed) go(NODE_ARMED, now);
        else if (in.mode == MODE_BRAKE) go(NODE_BRAKING, now);
        break;
      case NODE_HOMING:
        if (in.home_done || in.mode == MODE_OFF) go(NODE_DISARMED, now);
        break;
      case NODE_ARMED:
        if (in.mode != MODE_TORQUE) go(NODE_BRAKING, now);
        break;
      case NODE_BRAKING:
        if (in.mode == MODE_TORQUE && in.homed) go(NODE_ARMED, now);
        else if (now - since > BRAKE_MS && in.mode != MODE_BRAKE) go(NODE_DISARMED, now);
        break;
      case NODE_FAULT: go(NODE_DISARMED, now); break;
    }
  }
  bool torque() const { return state == NODE_ARMED || state == NODE_HOMING; }
  // Gate supply on: torque states, braking, and the first second of a fault.
  bool gate(uint32_t now) const { return torque() || state == NODE_BRAKING || (state == NODE_FAULT && now - since <= BRAKE_MS); }
};

// ================================ master =====================================================
enum MasterState : uint8_t { M_BOOT = 0, M_DISARMED = 1, M_HOMING = 2, M_READY = 3, M_ARMED = 4, M_SITTING = 5, M_FAULT = 6 };
struct MasterInputs {
  bool stop_pressed, bus_ready, nodes_online, node_fault, imu_ok, all_homed, upright, seated;
  bool ask_home, ask_arm, ask_sit, ask_disarm, ask_clear;   // one-shot requests
  uint32_t homing_ms;
};
struct MasterMachine {
  static constexpr uint32_t HOMING_TIMEOUT_MS = 12000;
  static constexpr uint32_t SIT_TIMEOUT_MS = 3000;
  MasterState state = M_BOOT;
  uint16_t faults = FAULT_STOP;   // the operator has to clear it once after every switch-on
  uint32_t since = 0;
  void go(MasterState s, uint32_t now) { if (s != state) { state = s; since = now; } }
  void step(const MasterInputs &in, uint32_t now) {
    bool active = state == M_HOMING || state == M_ARMED || state == M_SITTING;
    if (in.stop_pressed && state != M_BOOT) faults |= FAULT_STOP;
    if (active) {
      if (in.node_fault || !in.nodes_online) faults |= FAULT_CAN_TIMEOUT;
      if (!in.imu_ok) faults |= FAULT_ENCODER;
      if (!in.bus_ready) faults |= FAULT_UNDERVOLTAGE;
      if (!in.upright && state != M_HOMING) faults |= FAULT_RANGE;     // fallen: torque off, do not thrash
      if (!in.all_homed && state != M_HOMING) faults |= FAULT_HOMING;  // a driver restarted and lost its angle
      if (state == M_HOMING && now - since > HOMING_TIMEOUT_MS) faults |= FAULT_HOMING;
    }
    if (faults) {
      if (in.ask_clear && !in.stop_pressed && !in.node_fault) { faults = 0; go(M_DISARMED, now); }
      else go(M_FAULT, now);
      return;
    }
    if (in.ask_disarm && active) { go(M_DISARMED, now); return; }
    bool ok = in.bus_ready && in.nodes_online && in.imu_ok && !in.node_fault;
    switch (state) {
      case M_BOOT: go(M_DISARMED, now); break;
      case M_DISARMED:
        if (ok && in.all_homed) go(M_READY, now);
        else if (ok && in.ask_home) go(M_HOMING, now);
        break;
      case M_HOMING: if (in.all_homed) go(M_READY, now); break;
      case M_READY:
        if (!ok || !in.all_homed) go(M_DISARMED, now);
        else if (in.ask_arm && in.upright) go(M_ARMED, now);
        break;
      case M_ARMED: if (in.ask_sit) go(M_SITTING, now); break;
      case M_SITTING: if (in.seated || now - since > SIT_TIMEOUT_MS) go(M_DISARMED, now); break;
      case M_FAULT: go(M_DISARMED, now); break;
    }
  }
  bool torque() const { return state == M_ARMED || state == M_SITTING; }
};

// Joins the master machine with what the six axes report and decides the mode, clear and stop bits.
struct AxisStatus { Feedback fast; uint32_t fast_ms; };     // time of the last feedback frame, 0 = never
struct Supervisor {
  static constexpr uint32_t ONLINE_MS = 40, CLEAR_MS = 500;
  struct Out { uint8_t mode; bool clear, stop; };
  MasterMachine machine;
  MasterInputs in = {};
  uint32_t clear_until = 0;

  // The caller fills stop_pressed, bus_ready, imu_ok, upright, seated and the ask_ fields.
  Out step(MasterInputs m, const AxisStatus axes[AXES + 1], uint32_t now) {
    m.nodes_online = m.all_homed = true; m.node_fault = false;
    for (int i = 1; i <= AXES; i++) {
      const AxisStatus &a = axes[i];
      bool online = a.fast_ms && int32_t(now - a.fast_ms) < int32_t(ONLINE_MS);   // signed: the stamp can be newer than now
      m.nodes_online &= online; m.all_homed &= online && a.fast.homed;
      m.node_fault |= online && (a.fast.fault || a.fast.state == NODE_FAULT);
    }
    if (m.ask_clear) clear_until = now + CLEAR_MS;
    bool clearing = now < clear_until;
    m.ask_clear = clearing;                                  // the nodes need some time to follow
    in = m;
    machine.step(m, now);
    Out o;
    o.mode = machine.torque() ? MODE_TORQUE : machine.state == M_HOMING ? MODE_HOME : machine.state == M_READY ? MODE_BRAKE : MODE_OFF;
    o.clear = clearing && o.mode == MODE_OFF;
    o.stop = m.stop_pressed || ((machine.faults & FAULT_STOP) && !clearing);
    return o;
  }
};
}  // namespace mt6
