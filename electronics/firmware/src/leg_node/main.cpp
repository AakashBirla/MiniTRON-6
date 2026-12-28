// Leg driver: MKS ESP32 FOC Mega with 1 mOhm shunts, one motor. The same binary goes on all four
// boards. Two jumpers on header H1 tell the board which motor it drives:
//   IO26 and IO27 open = left A, IO26 to GND = left B, IO27 to GND = right A, both to GND = right B
#include <Arduino.h>
#include "node_app.h"
#include "board_mega.h"
using namespace mt6;

static SPIClass enc_spi(VSPI);
static NodeAxis *axes[1];
static NodeApp *app;

void setup() {
  digitalWrite(MEGA_BOARD.gate_enable, LOW); pinMode(MEGA_BOARD.gate_enable, OUTPUT);
  pinMode(MEGA_STRAP0, INPUT_PULLUP); pinMode(MEGA_STRAP1, INPUT_PULLUP); delay(5);
  uint8_t id = uint8_t(LEFT_A + (digitalRead(MEGA_STRAP0) ? 0 : 1) + (digitalRead(MEGA_STRAP1) ? 0 : 2));
  AxisConfig c = MEGA_AXIS; bool thigh = id == LEFT_A || id == RIGHT_A;
  c.home_output = thigh ? HIP_MAX : HIP_MAX + KNEE_MIN;      // both joints on their crouch stops
  c.range_lo = thigh ? HIP_MIN : SHIN_MIN; c.range_hi = thigh ? HIP_MAX : SHIN_MAX;
  axes[0] = new NodeAxis(id, MEGA_PINS, c, enc_spi);
  app = new NodeApp(MEGA_BOARD, axes, 1);
  app->begin();
}
void loop() { app->loop(); }
