// Wheel driver: MKS ESP32 FOC V2.0, both wheel motors on one ESP32.
#include <Arduino.h>
#include "node_app.h"
#include "board_v2.h"
using namespace mt6;

static SPIClass spi_left(VSPI), spi_right(HSPI);              // one bus per encoder, see wiring/PINMAPS.md
static NodeAxis *axes[2];
static NodeApp *app;

void setup() {
  digitalWrite(V2_BOARD.gate_enable, LOW); pinMode(V2_BOARD.gate_enable, OUTPUT);
  axes[0] = new NodeAxis(LEFT_W, V2_PINS_M0, V2_AXIS, spi_left);
  axes[1] = new NodeAxis(RIGHT_W, V2_PINS_M1, V2_AXIS, spi_right);
  app = new NodeApp(V2_BOARD, axes, 2);
  app->begin();
}
void loop() { app->loop(); }
