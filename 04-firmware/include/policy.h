// Runs a small trained network (made by training/export.py) from the file /policy.bin on the robot.
#pragma once
#include <Arduino.h>
#include <LittleFS.h>
class Policy {
 public:
  static const int OBS = 45, ACT = 12; bool ready = false; float scale = 0.35f; float def[ACT];
  bool load() {
    ready = false; File f = LittleFS.open("/policy.bin"); if (!f) return false; uint32_t h[3]; if (f.read((uint8_t*)h, 12) != 12 || h[0] != 0x31504257 || h[1] > 4 || h[1] < 1) return false; layers = h[1]; f.read((uint8_t*)&scale, 4); f.read((uint8_t*)def, sizeof def);
    f.read((uint8_t*)mean, sizeof mean); f.read((uint8_t*)inv, sizeof inv); int in = OBS;
    for (int l = 0; l < layers; l++) { uint32_t o; if (f.read((uint8_t*)&o, 4) != 4 || o > 256) return false; size[l] = o; free(w[l]); free(b[l]); w[l] = (float*)ps_malloc(o * in * 4); b[l] = (float*)ps_malloc(o * 4); if (!w[l] || !b[l]) return false; if (f.read((uint8_t*)w[l], o * in * 4) != (int)(o * in * 4) || f.read((uint8_t*)b[l], o * 4) != (int)(o * 4)) return false; in = o; }
    ready = in == ACT; memset(last, 0, sizeof last); return ready;
  }
  void reset() { memset(last, 0, sizeof last); }
  // rate (rad/s) x3, direction of gravity x3, command x3, joint angles - default x12, joint speeds x12, last action x12 -> joint targets
  void run(const float* rate, const float* grav, const float* cmd, const float* q, const float* dq, float* target) {
    float x[256], y[256]; int k = 0; for (int i = 0; i < 3; i++) x[k++] = rate[i]; for (int i = 0; i < 3; i++) x[k++] = grav[i]; for (int i = 0; i < 3; i++) x[k++] = cmd[i];
    for (int i = 0; i < ACT; i++) x[k++] = q[i] - def[i]; for (int i = 0; i < ACT; i++) x[k++] = dq[i]; for (int i = 0; i < ACT; i++) x[k++] = last[i];
    for (int i = 0; i < OBS; i++) x[i] = constrain((x[i] - mean[i]) * inv[i], -5.0f, 5.0f); int in = OBS;
    for (int l = 0; l < layers; l++) { for (int o = 0; o < size[l]; o++) { const float* r = w[l] + o * in; float s = b[l][o]; for (int i = 0; i < in; i++) s += r[i] * x[i]; y[o] = l < layers - 1 ? (s > 0 ? s : expf(s) - 1) : s; } in = size[l]; memcpy(x, y, in * 4); }
    for (int i = 0; i < ACT; i++) { last[i] = constrain(x[i], -4.0f, 4.0f); target[i] = def[i] + scale * last[i]; }
  }
 private:
  int layers = 0, size[4] = {0}; float *w[4] = {0}, *b[4] = {0}, mean[OBS], inv[OBS], last[ACT];
};
