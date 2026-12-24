// LSM6DS3TR-C balance sensor: tilt and turn rates in the robot's own directions.
#pragma once
#include "config.h"
#include <Wire.h>
#include <Preferences.h>
class Imu {
 public:
  bool ok = false; float roll = 0, pitch = 0, yaw = 0, droll = 0, dpitch = 0, dyaw = 0; float acc[3] = {0, 0, 1};  // robot axes: x forward, y left, z up
  bool begin() {
    Wire.begin(PIN_IMU_SDA, PIN_IMU_SCL, 400000); uint8_t who = 0; rd(0x0F, &who, 1); ok = who == 0x6A || who == 0x69;
    wr(0x12, 0x44); wr(0x10, 0x58); wr(0x11, 0x5C); wr(0x13, 0x02); wr(0x15, 0x00);     // 208 Hz, 4 g, 2000 deg/s
    Preferences p; p.begin("imu", true); if (p.getBytesLength("map") == sizeof map) p.getBytes("map", map, sizeof map); calibrated = p.getBool("cal", false); p.getBytes("bias", bias, sizeof bias); p.end(); return ok;
  }
  bool calibrated = false;
  void update(float dt) {
    int16_t r[6]; if (!rd(0x22, (uint8_t*)r, 12)) { if (++bad > 40) ok = false; return; } bad = 0; ok = true;
    float g[3], a[3]; for (int i = 0; i < 3; i++) { rawG[i] = r[i] * 0.070f * DEG_TO_RAD; rawA[i] = r[3 + i] * 0.122e-3f; }
    for (int i = 0; i < 3; i++) { g[i] = a[i] = 0; for (int k = 0; k < 3; k++) { g[i] += map[i][k] * (rawG[k] - bias[k]); a[i] += map[i][k] * rawA[k]; } acc[i] += (a[i] - acc[i]) * 0.2f; }
    droll = g[0]; dpitch = g[1]; dyaw = g[2];
    // complementary filter on the direction of "up" as seen from the body, so it also works upside down
    float ux = up[0], uy = up[1], uz = up[2]; up[0] += dt * (uy * g[2] - uz * g[1]); up[1] += dt * (uz * g[0] - ux * g[2]); up[2] += dt * (ux * g[1] - uy * g[0]);
    float n = sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]); if (n > 0.8f && n < 1.2f) { float k = dt / 0.6f; for (int i = 0; i < 3; i++) up[i] += k * (a[i] / n - up[i]); }
    n = sqrtf(up[0] * up[0] + up[1] * up[1] + up[2] * up[2]); if (n > 0.1f) for (float& v : up) v /= n;
    roll = atan2f(up[1], up[2]); pitch = asinf(constrain(-up[0], -1.0f, 1.0f)); yaw += g[2] * dt;
  }
  float up[3] = {0, 0, 1};
  // Two-step teaching: 0 = he stands upright and still, 1 = he lies flat on his back. Works out which way the chip points.
  bool teach(int step) {
    float s[3] = {0}, b[3] = {0}; for (int i = 0; i < 100; i++) { update(0.005f); for (int k = 0; k < 3; k++) { s[k] += rawA[k]; b[k] += rawG[k]; } delay(5); }
    float n = sqrtf(s[0] * s[0] + s[1] * s[1] + s[2] * s[2]); if (n < 50) return false; for (float& v : s) v /= n;
    if (step == 0) { memcpy(tUp, s, sizeof s); for (int k = 0; k < 3; k++) bias[k] = b[k] / 100; return true; }
    float d = s[0] * tUp[0] + s[1] * tUp[1] + s[2] * tUp[2]; if (fabsf(d) > 0.5f) return false;     // on his back, "up" is the way his nose points
    float f[3]; for (int k = 0; k < 3; k++) f[k] = s[k] - d * tUp[k]; n = sqrtf(f[0] * f[0] + f[1] * f[1] + f[2] * f[2]); for (float& v : f) v /= n;
    float l[3] = {tUp[1] * f[2] - tUp[2] * f[1], tUp[2] * f[0] - tUp[0] * f[2], tUp[0] * f[1] - tUp[1] * f[0]};
    memcpy(map[0], f, sizeof f); memcpy(map[1], l, sizeof l); memcpy(map[2], tUp, sizeof f); calibrated = true;
    Preferences p; p.begin("imu", false); p.putBytes("map", map, sizeof map); p.putBytes("bias", bias, sizeof bias); p.putBool("cal", true); p.end(); return true;
  }
 private:
  float map[3][3] = {{0, 0, -1}, {-1, 0, 0}, {0, 1, 0}}, bias[3] = {0}, rawG[3] = {0}, rawA[3] = {0}, tUp[3] = {0, 0, 1}; int bad = 0;
  void wr(uint8_t r, uint8_t v) { Wire.beginTransmission(0x6A); Wire.write(r); Wire.write(v); Wire.endTransmission(); }
  bool rd(uint8_t r, uint8_t* d, uint8_t n) { Wire.beginTransmission(0x6A); Wire.write(r); if (Wire.endTransmission(false)) return false; if (Wire.requestFrom(0x6A, (int)n) != n) return false; for (int i = 0; i < n; i++) d[i] = Wire.read(); return true; }
};
