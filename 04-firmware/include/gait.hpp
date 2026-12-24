// Wombot's built-in walk: a small rhythm generator + leg geometry + gyro balance.
// The same file runs on the robot (ESP32-S3) and in the simulator, so what was tuned is what walks.
// Joint order everywhere: left  yaw, roll, pitch, knee, ankle, shoulder, then right, the same. Radians.
#pragma once
#include <math.h>
#ifndef WOMBOT_PI
#define WOMBOT_PI 3.14159265f
#endif

struct GaitParams {
  float freq;        // steps cycles per second
  float height;      // hip-pitch axis to ankle axis when standing, m
  float lift;        // how high a foot is picked up, m
  float swing;       // share of the cycle a foot spends in the air
  float sway;        // side-to-side lean, rad
  float swayPhase;   // when the lean peaks, cycles
  float swaySquare;  // 0 = sine, 1 = squarer lean
  float spread;      // both feet outward, rad
  float footX;       // feet ahead of the hips, m
  float lean;        // trunk lean forward, rad
  float kPitch, kPitchD;    // ankles answer the pitch angle and rate
  float kStep;       // step further in the direction of a fall, m/rad
  float kStepD;
  float kRoll, kRollD;      // hips answer the roll angle and rate
  float armSwing;    // rad
  float strideGain;  // corrects for foot slip
  float turnGain;
  float sideGain;
};

static const int GAIT_NP = 20;
static const float LEG_THIGH = 0.027f, LEG_SHIN = 0.028f, HIP_DROP = 0.018f;

static inline float gclamp(float v, float a, float b) { return v < a ? a : (v > b ? b : v); }

// joint limits from the printed parts (same for both legs because the signs are mirrored)
static const float QMIN[6] = {-0.50f, -0.33f, -0.75f, 0.03f, -0.92f, -1.50f};
static const float QMAX[6] = { 0.50f,  0.42f,  1.50f, 1.85f,  0.92f,  2.55f};

// leg geometry: ankle position (x forward, z down) from the hip-pitch axis -> hip, knee, ankle for a level foot
static inline void legIK(float x, float z, float* hip, float* knee, float* ankle) {
  float r = sqrtf(x * x + z * z);
  r = gclamp(r, 0.016f, LEG_THIGH + LEG_SHIN - 0.0004f);
  float c = (LEG_THIGH * LEG_THIGH + LEG_SHIN * LEG_SHIN - r * r) / (2 * LEG_THIGH * LEG_SHIN);
  float k = WOMBOT_PI - acosf(gclamp(c, -1, 1));
  float b = atan2f(LEG_SHIN * sinf(k), LEG_THIGH + LEG_SHIN * cosf(k));
  *hip = atan2f(x, z) + b; *knee = k; *ankle = k - *hip;
}

struct Gait {
  GaitParams p;
  float phase = 0, amp = 0;                 // amp fades the walk in and out
  float vx = 0, vy = 0, wz = 0;             // smoothed commands
  // tilt: roll > 0 = right side down, pitch > 0 = nose down (rad); rates in rad/s
  void update(float cvx, float cvy, float cwz, bool walk, float roll, float pitch, float droll, float dpitch, float dt, float* q,
              float bodyDrop = 0, float lookYaw = 0, float lookPitch = 0, float lookRoll = 0) {
    float a = dt * 4.0f; if (a > 1) a = 1;
    vx += (cvx - vx) * a; vy += (cvy - vy) * a; wz += (cwz - wz) * a;
    amp += ((walk ? 1.0f : 0.0f) - amp) * a;
    if (amp > 0.02f) { phase += p.freq * dt; if (phase >= 1) phase -= 1; } else phase = 0;
    float T = 1.0f / p.freq, st = 1 - p.swing;
    float s0 = sinf(2 * WOMBOT_PI * (phase + p.swayPhase));
    float s1 = s0 * (1 + p.swaySquare) / (1 + p.swaySquare * fabsf(s0));
    float leanSide = p.sway * s1 * amp - p.kRoll * roll - p.kRollD * droll;    // > 0 leans left
    float fx = p.kStep * pitch + p.kStepD * dpitch;
    for (int leg = 0; leg < 2; leg++) {
      float sgn = leg == 0 ? 1.0f : -1.0f;                                       // + left
      float ph = phase + (leg == 0 ? 0.0f : 0.5f); if (ph >= 1) ph -= 1;
      float along, up = 0;                                                       // along: +0.5 front .. -0.5 back of the stride
      if (ph < p.swing) { float u = ph / p.swing; along = -0.5f * cosf(WOMBOT_PI * u); up = sinf(WOMBOT_PI * u); }
      else along = 0.5f - (ph - p.swing) / st;
      along *= amp; up *= amp;
      float x = p.footX + p.strideGain * vx * st * T * along + fx;
      float z = p.height - bodyDrop - p.lift * up;
      float side = p.sideGain * vy * st * T * along;                             // m, + = robot left
      float yaw = p.turnGain * wz * st * T * along;                              // rad, + = turn left
      float hip, knee, ankle; legIK(x, z, &hip, &knee, &ankle);
      float* o = q + leg * 6;
      o[0] = sgn * (yaw - lookYaw);
      o[1] = sgn * (leanSide + side / (z + HIP_DROP) + lookRoll) + p.spread;
      o[2] = hip + p.lean + lookPitch;
      o[3] = knee;
      o[4] = ankle - p.lean * 0 - lookPitch - p.kPitch * pitch - p.kPitchD * dpitch;
      o[5] = 0.35f - p.armSwing * 2 * along * (vx >= 0 ? 1 : -1);
      for (int j = 0; j < 6; j++) o[j] = gclamp(o[j], QMIN[j], QMAX[j]);
    }
  }
};

// Keeps the two legs from bumping into each other: feet touch when the legs lean in together, or the toes turn in together.
static inline void guardPose(float* q) {
  float r = q[1] + q[7]; if (r < -0.07f) { q[1] += (-0.07f - r) / 2; q[7] += (-0.07f - r) / 2; }
  float y = q[0] + q[6]; if (y < -0.42f) { q[0] += (-0.42f - y) / 2; q[6] += (-0.42f - y) / 2; }
  for (int s = 0; s < 12; s += 6) { if (q[s + 2] > 0.35f && q[s + 4] > 0.76f) q[s + 4] = 0.76f; for (int j = 0; j < 6; j++) q[s + j] = gclamp(q[s + j], QMIN[j], QMAX[j]); }
}
