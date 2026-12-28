// MKS ESP32 FOC Mega, "Hardware/MKS ESP32 FOC Mega_SCH.pdf" dated 2026/3/9 in
// github.com/makerbase-motor/MKS-ESP32FOC. Change a pin here only after checking the board.
#pragma once
#include "axis.h"
#include "node_app.h"
#ifndef LEG_SHUNT_OHM
#define LEG_SHUNT_OHM 0.001f                 // after the shunt swap. Factory value is 0.010
#endif
//                                    PWM A B C   sense A B  SCK MISO MOSI CS  motor NTC
static const mt6::AxisPins MEGA_PINS = {32, 33, 25, 39, 36, 18, 19, 23, 5, 34};
//                                      M_EN VIN CAN TX RX  board NTC
static const mt6::BoardPins MEGA_BOARD = {12, 13, 17, 16, 35};
constexpr int MEGA_STRAP0 = 26, MEGA_STRAP1 = 27;
static const mt6::AxisConfig MEGA_AXIS = {LEG_SHUNT_OHM, mt6::LEG_PEAK_DC, mt6::LEG_CONT_DC, 24.0f, 4000000, true, 0, 0, 0};
// The 17.3 A peak must stay inside what amplifier and ADC can show, with 20 % spare for ripple.
static_assert(17.32f * 1.2f < mt6::range_pos(LEG_SHUNT_OHM, 50, 3000), "leg shunt too large for the peak current");
