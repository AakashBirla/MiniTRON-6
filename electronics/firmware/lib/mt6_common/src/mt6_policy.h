// Slot for an exported neural network policy: a plain multilayer perceptron with ELU hidden units.
// tools/export_policy.py writes the weights as a header that defines mt6::POLICY.
// Contract, taken from isaaclab/source/mt6lab/mdp.py: 29 observations of the joints in, 6 normalised motor
// currents out (left A, B, wheel, right A, B, wheel). mapping.json of the export states the same.
#pragma once
#include <math.h>
#include <stdint.h>
#include "mt6_design.h"
namespace mt6 {
constexpr int OBS = 29, ACT = 6, POLICY_MAX_LAYERS = 5, POLICY_MAX_WIDTH = 128;

struct PolicyNet {
  int layers;                             // number of weight matrices, 0 = no policy installed
  int size[POLICY_MAX_LAYERS + 1];        // 29, hidden..., 6
  const float *weight[POLICY_MAX_LAYERS];   // row major, size[i+1] rows of size[i]
  const float *bias[POLICY_MAX_LAYERS];
  uint32_t design_crc;                    // must equal DESIGN_CRC of the firmware
  float episode_s;                        // training episode length, scales the last observation

  bool valid() const {
    if (layers < 1 || layers > POLICY_MAX_LAYERS || size[0] != OBS || size[layers] != ACT) return false;
    for (int i = 0; i <= layers; i++) if (size[i] < 1 || size[i] > POLICY_MAX_WIDTH) return false;
    return true;
  }
  int macs() const { int n = 0; for (int i = 0; i < layers; i++) n += size[i] * size[i + 1]; return n; }

  void run(const float *obs, float *act) const {
    float buf[2][POLICY_MAX_WIDTH];
    const float *x = obs;
    for (int l = 0; l < layers; l++) {
      float *y = l == layers - 1 ? act : buf[l & 1];
      const float *w = weight[l]; const int n = size[l];
      for (int r = 0; r < size[l + 1]; r++, w += n) {
        float s = bias[l][r];
        for (int c = 0; c < n; c++) s += w[c] * x[c];
        y[r] = l == layers - 1 ? s : (s > 0 ? s : expf(s) - 1);      // ELU, alpha 1
      }
      x = y;
    }
    for (int i = 0; i < ACT; i++) act[i] = !(act[i] == act[i]) ? 0 : act[i] > 1 ? 1 : act[i] < -1 ? -1 : act[i];
  }
};

struct PolicyInput {
  float gyro[3], gravity[3];              // rad/s, unit vector, body frame
  float q[4];                             // left hip, left knee, right hip, right knee
  float dq[6];                            // left hip, knee, wheel, right hip, knee, wheel
  float command[4];                       // vx m/s, yaw rad/s, hip height m, fourth value as in training
  float clock[3];                         // sin, cos, elapsed fraction of the training episode
};
inline float stand_height() { return WHEEL_RADIUS + THIGH * cosf(STAND_HIP) + SHANK * cosf(STAND_HIP + STAND_KNEE); }

// Same order and scaling as mdp.observations(). last_action is the raw action of the previous tick.
inline void build_observation(const PolicyInput &in, const float last_action[ACT], float obs[OBS]) {
  const float neutral[4] = {STAND_HIP, STAND_KNEE, STAND_HIP, STAND_KNEE};
  const float vmax[6] = {LEG_SPEED, LEG_SPEED, WHEEL_SPEED, LEG_SPEED, LEG_SPEED, WHEEL_SPEED};
  int k = 0;
  for (int i = 0; i < 3; i++) obs[k++] = in.gyro[i] / 5.0f;
  for (int i = 0; i < 3; i++) obs[k++] = in.gravity[i];
  for (int i = 0; i < 4; i++) obs[k++] = in.q[i] - neutral[i];
  for (int i = 0; i < 6; i++) obs[k++] = in.dq[i] / vmax[i];
  for (int i = 0; i < 6; i++) obs[k++] = last_action[i];
  obs[k++] = in.command[0]; obs[k++] = in.command[1];
  obs[k++] = (in.command[2] - stand_height()) / 0.1f; obs[k++] = in.command[3] / 0.2f;
  for (int i = 0; i < 3; i++) obs[k++] = in.clock[i];
  for (int i = 0; i < OBS; i++) obs[i] = obs[i] > 10 ? 10 : obs[i] < -10 ? -10 : obs[i];
}

// Action to Iq amplitude. +-1 is the peak current of that motor, equivalent DC in the training code.
inline float action_to_iq(float a, int motor) { return a * (motor % 3 == 2 ? WHEEL_PEAK_DC : LEG_PEAK_DC) / DC_PER_PHASE; }
}  // namespace mt6
