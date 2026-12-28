// Numbers from design.json revision B1. tools/check_design.py fails if they drift apart.
#pragma once
#include <stdint.h>
namespace mt6 {
constexpr uint32_t DESIGN_CRC = 0x217D9F1F;   // of the values below, a policy is only valid for these
constexpr float RATIO = 5.5f;                 // gearbox, all six axes
constexpr float KT_DC = 0.026526f;            // Nm per ampere equivalent DC
constexpr float DC_PER_PHASE = 0.8660254f;    // I_dc = 0.866 * Iq amplitude
constexpr float EFFICIENCY = 0.85f;
constexpr float NM_PER_IQ = KT_DC * DC_PER_PHASE * RATIO * EFFICIENCY;   // joint torque per ampere of Iq, before droop
constexpr float WINDING_OHM = 0.5f;           // line to line
constexpr int POLE_PAIRS = 7;
constexpr float LEG_PEAK_DC = 15.0f, LEG_CONT_DC = 4.0f, PEAK_SECONDS = 0.3f;
constexpr float WHEEL_PEAK_DC = 4.76f, WHEEL_CONT_DC = 4.0f;
constexpr float MOTOR_K_PER_W = 8.0f, MOTOR_J_PER_K = 45.0f;
constexpr float HIP_MIN = -0.2f, HIP_MAX = 1.22f;
constexpr float KNEE_MIN = -2.2f, KNEE_MAX = -0.22f;
constexpr float SHIN_MIN = -1.25f, SHIN_MAX = 0.17f;
constexpr float STAND_HIP = 0.5f, STAND_KNEE = -1.15f;
constexpr float CROUCH_HIP = 0.98f, CROUCH_KNEE = -2.1f;
constexpr float THIGH = 0.15f, SHANK = 0.15f, WHEEL_RADIUS = 0.0635f, TRACK = 0.176f;   // m, track = 2 * wheel_y
constexpr float LEG_SPEED = 40.0f, WHEEL_SPEED = 60.0f;                                  // rad/s at the output
constexpr float PACK_MIN_V = 13.2f, PACK_MAX_V = 16.8f, PACK_OHM = 0.055f;
constexpr float SPRING_PRELOAD = 18.0f, SPRING_RATE = 1000.0f, SPRING_FREE_DEG = 12.0f;
constexpr float SPRING_ANCHOR_X = -0.022f, SPRING_ANCHOR_Z = 0.045f, SPRING_LEVER = 0.024f, SPRING_LEVER_DEG = 70.0f;
}  // namespace mt6
