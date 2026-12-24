// Moves that are played like a tiny film: a list of poses and how long to take between them.
// Shared by the robot and the simulator. Angles in degrees, for one side; most moves are the same left and right.
#pragma once
#include "gait.hpp"
struct Pose { float t; float yaw, roll, pitch, knee, ankle, arm; };      // t = seconds to get here
struct Move { const char* name; const Pose* left; const Pose* right; int n; };
static inline float smooth01(float x) { x = gclamp(x, 0, 1); return x * x * (3 - 2 * x); }
struct MovePlayer {
  const Move* m = nullptr; int i = 0; float t = 0; float from[12];
  void start(const Move* mv, const float* now) { m = mv; i = 0; t = 0; for (int k = 0; k < 12; k++) from[k] = now[k]; }
  bool active() const { return m != nullptr; }
  void update(float dt, float* q) {
    if (!m) return; t += dt; const Pose& a = m->left[i]; const Pose& b = m->right[i]; float s = smooth01(t / (a.t > 0.01f ? a.t : 0.01f));
    const float g[12] = {a.yaw, a.roll, a.pitch, a.knee, a.ankle, a.arm, b.yaw, b.roll, b.pitch, b.knee, b.ankle, b.arm};
    for (int k = 0; k < 12; k++) { float goal = gclamp(g[k] * WOMBOT_PI / 180, QMIN[k % 6], QMAX[k % 6]); q[k] = from[k] + (goal - from[k]) * s; }
    if (t >= a.t) { for (int k = 0; k < 12; k++) from[k] = gclamp(g[k] * WOMBOT_PI / 180, QMIN[k % 6], QMAX[k % 6]); t = 0; if (++i >= m->n) m = nullptr; }
  }
};
