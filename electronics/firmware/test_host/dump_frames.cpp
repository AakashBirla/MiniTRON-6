// Prints random frames as "id hex name=value ...". tools/check_dbc.py decodes them with the DBC file.
#include <cstdio>
#include <cstdlib>
#include "mt6_protocol.h"
using namespace mt6;
static float rnd(float a, float b) { return a + (b - a) * float(rand()) / float(RAND_MAX); }
static void head(const Frame &f) { printf("%d ", f.id); for (int i = 0; i < f.len; i++) printf("%02x", f.data[i]); }
int main() {
  srand(3);
  for (int n = 0; n < 300; n++) {
    for (int r = 0; r < 2; r++) { Command c = {rnd(-20, 20), rnd(-20, 20), rnd(-20, 20), uint8_t(rand() % 4), uint8_t(rand() % 16), rand() % 2 == 1}; head(pack(c, r == 1)); printf(" IqA=%f IqB=%f IqW=%f Mode=%d ClearFaults=%d Version=%d Counter=%d CounterInverted=%d\n", c.iq_a, c.iq_b, c.iq_w, c.mode, c.clear_faults, PROTOCOL_VERSION, c.seq, c.seq ^ 15); }
    for (int a = 1; a <= AXES; a++) {
      Feedback b = {rnd(-3, 3), rnd(-150, 150), rnd(-20, 20), uint8_t(rand() % 6), rand() % 2 == 1, rand() % 2 == 1, rand() % 2 == 1, uint8_t(rand() % 16)}; head(pack(b, uint8_t(a)));
      printf(" Angle=%f Speed=%f Iq=%f State=%d Homed=%d Limiting=%d AnyFault=%d CounterEcho=%d\n", b.angle, b.speed, b.iq, b.state, b.homed, b.limiting, b.fault, b.seq);
      Health h = {rnd(0, 25), rnd(-30, 120), rnd(-30, 120), uint16_t(rand()), uint8_t(rand() % 101), uint8_t(rand())}; head(pack(h, uint8_t(a)));
      printf(" Vbus=%f MotorTemp=%f BoardTemp=%f I2tUsed=%d LoopRate=%f", h.vbus, h.t_motor, h.t_board, h.i2t_percent, h.loop_khz_x10 * 0.1);
      const char *names[16] = {"Encoder", "Magnet", "Overcurrent", "CurrentSense", "Overvoltage", "Undervoltage", "MotorHot", "BoardHot", "CanTimeout", "CanBusOff", "NotCalibrated", "Homing", "Range", "Config", "LoopSlow", "Stop"};
      for (int i = 0; i < 16; i++) printf(" Fault%s=%d", names[i], (h.faults >> i) & 1);
      puts("");
    }
    Home h = {uint8_t(rand() % 64), rnd(-5, 5), rnd(0.1f, 2), uint8_t(1 + rand() % 255)}; head(pack(h)); printf(" Axes=%d HomeIq=%f HomeSpeed=%f Timeout=%f\n", h.axes, h.iq, h.speed, h.timeout_100ms * 0.1);
    Safety s = {n % 2 == 1}; head(pack(s)); printf(" StopCode=%d StopCodeInverted=%d\n", s.stop ? 0x5A : 0, s.stop ? 0xA5 : 0xFF);
    MasterStatus m = {uint8_t(rand() % 7), rand() % 2 == 1, rand() % 2 == 1, rand() % 2 == 1, rnd(0, 17), rnd(0, 20), uint16_t(rand())}; head(pack(m));
    printf(" MasterState=%d RelayOn=%d StopPressed=%d AllHomed=%d ProtocolVersion=%d BatteryVoltage=%f BusVoltage=%f MasterFaults=%d\n", m.state, m.relay, m.stop_pressed, m.homed, PROTOCOL_VERSION, m.vbat, m.vbus, m.faults);
  }
}
