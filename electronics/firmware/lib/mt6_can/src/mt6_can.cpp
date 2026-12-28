#include "mt6_can.h"
#include <driver/twai.h>
namespace mt6 {
bool Can::begin(int tx, int rx, bool master) {
  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT(gpio_num_t(tx), gpio_num_t(rx), TWAI_MODE_NORMAL);
  g.tx_queue_len = 16; g.rx_queue_len = 32;
  twai_timing_config_t t = TWAI_TIMING_CONFIG_1MBITS();
  twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  if (!master) {
    // Nodes only need master frames 0x000 to 0x07F. For standard frames in single-filter mode the
    // identifier sits in the top 11 bits. Mask bits set to 1 are ignored.
    f.acceptance_code = 0;
    f.acceptance_mask = (uint32_t(0x07F) << 21) | 0x001FFFFF;
    f.single_filter = true;
  }
  if (twai_driver_install(&g, &t, &f) != ESP_OK) return false;
  return twai_start() == ESP_OK;
}
bool Can::send(const Frame &f) {
  twai_message_t m = {};
  m.identifier = f.id; m.data_length_code = f.len;
  memcpy(m.data, f.data, f.len);
  if (twai_transmit(&m, 0) == ESP_OK) return true;
  dropped_++;
  return false;
}
bool Can::receive(Frame &f, uint32_t wait_ms) {
  twai_message_t m;
  if (twai_receive(&m, pdMS_TO_TICKS(wait_ms)) != ESP_OK) return false;
  if (m.extd || m.rtr || m.data_length_code > 8) return false;
  f.id = uint16_t(m.identifier); f.len = m.data_length_code;
  memcpy(f.data, m.data, f.len);
  return true;
}
void Can::service() {
  twai_status_info_t s;
  if (twai_get_status_info(&s) != ESP_OK) return;
  if (s.state == TWAI_STATE_BUS_OFF) { off_ = true; twai_initiate_recovery(); }
  else if (s.state == TWAI_STATE_STOPPED) twai_start();                  // recovery finished
  else if (s.state == TWAI_STATE_RUNNING) off_ = false;
}
}  // namespace mt6
