// MKS ESP32 FOC V2.0, "Hardware/MKS ESP32 FOC V2.0_SCH.pdf" dated 2024/11/15 in
// github.com/makerbase-motor/MKS-ESP32FOC. Both motors share M_EN and the 12 V gate supply.
#pragma once
#include "axis.h"
#include "node_app.h"
#ifndef WHEEL_SHUNT_OHM
#define WHEEL_SHUNT_OHM 0.002f               // after the shunt swap. Factory value is 0.010
#endif
#ifndef WHEEL_PEAK_LIMIT_DC
#define WHEEL_PEAK_LIMIT_DC mt6::WHEEL_PEAK_DC
#endif
//                                     PWM A B C   sense A B  SCK MISO MOSI CS  motor NTC (no free ADC1 pin)
static const mt6::AxisPins V2_PINS_M0 = {32, 33, 25, 39, 36, 18, 19, 15, 22, -1};
static const mt6::AxisPins V2_PINS_M1 = {26, 27, 14, 35, 34, 5, 23, 4, 21, -1};
static const mt6::BoardPins V2_BOARD = {12, 13, 17, 16, -1};
// The encoder cable to the wheel is about 0.7 m long, so its clock is only 1 MHz.
constexpr float V2_CONT = mt6::WHEEL_CONT_DC < 0.85f * WHEEL_PEAK_LIMIT_DC ? mt6::WHEEL_CONT_DC : 0.85f * WHEEL_PEAK_LIMIT_DC;
constexpr float V2_VISIBLE = 0.95f * mt6::range_pos(WHEEL_SHUNT_OHM, 50, 3000);          // the trip level must be readable
static const mt6::AxisConfig V2_AXIS = {WHEEL_SHUNT_OHM, WHEEL_PEAK_LIMIT_DC, V2_CONT, V2_VISIBLE < 8.5f ? V2_VISIBLE : 8.5f, 1000000, false, 0, 0, 0};
static_assert(WHEEL_PEAK_LIMIT_DC / mt6::DC_PER_PHASE * 1.2f < mt6::range_pos(WHEEL_SHUNT_OHM, 50, 3000), "wheel shunt too large for the peak current");
