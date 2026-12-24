// Feetech SCS0009 servos on one shared wire, 1 Mbit/s.
#pragma once
#include "config.h"
struct ServoState { int pos = 512, speed = 0, load = 0, volt = 0, temp = 0; uint8_t miss = 255; bool ok() const { return miss < 25; } };
class ServoBus {
 public:
  void begin() {
    pinMode(PIN_SERVO_DIR, OUTPUT); digitalWrite(PIN_SERVO_DIR, HIGH);
    Serial1.setRxBufferSize(512); Serial1.begin(1000000, SERIAL_8N1, PIN_SERVO_RX, PIN_SERVO_TX);
  }
  bool ping(uint8_t id) { uint8_t r[4]; return request(id, 0x01, nullptr, 0, r, 0); }
  bool read(uint8_t id, uint8_t addr, uint8_t* out, uint8_t n) { uint8_t p[2] = {addr, n}; return request(id, 0x02, p, 2, out, n); }
  bool write(uint8_t id, uint8_t addr, const uint8_t* d, uint8_t n) {
    uint8_t p[12]; p[0] = addr; memcpy(p + 1, d, n); return request(id, 0x03, p, n + 1, nullptr, 0);
  }
  bool write1(uint8_t id, uint8_t addr, uint8_t v) { return write(id, addr, &v, 1); }
  bool write2(uint8_t id, uint8_t addr, uint16_t v) { uint8_t d[2] = {(uint8_t)(v >> 8), (uint8_t)v}; return write(id, addr, d, 2); }
  // Goal position, time and speed for many servos in one message
  void syncMove(const uint8_t* ids, const uint16_t* pos, uint8_t n, uint16_t speed) {
    uint8_t p[2 + 7 * NJ]; p[0] = 42; p[1] = 6; uint8_t k = 2;
    for (int i = 0; i < n; i++) { p[k++] = ids[i]; p[k++] = pos[i] >> 8; p[k++] = pos[i]; p[k++] = 0; p[k++] = 0; p[k++] = speed >> 8; p[k++] = speed; }
    send(0xFE, 0x83, p, k);
  }
  void torqueAll(bool on) { uint8_t p[2] = {40, (uint8_t)(on ? 1 : 0)}; send(0xFE, 0x03, p, 2); }
  bool feedback(uint8_t id, ServoState& s) {
    uint8_t d[8]; if (!read(id, 56, d, 8)) { if (s.miss < 255) s.miss++; return false; }
    s.pos = d[0] << 8 | d[1]; s.speed = sign(d[2] << 8 | d[3], 15); s.load = sign(d[4] << 8 | d[5], 10); s.volt = d[6]; s.temp = d[7]; s.miss = 0; return true;
  }
  // Gives the one servo that is plugged in a new number (every servo comes from the factory as number 1)
  bool setId(uint8_t from, uint8_t to) { write1(from, 48, 0); delay(5); bool ok = write1(from, 5, to); delay(20); write1(to, 48, 1); delay(5); return ok || ping(to); }
 // Limits kept inside the servo itself, so they hold even if the brain misses something: 55 C, 80 % strength, let go when overloaded, hot or at a wrong voltage
  bool protect(uint8_t id) {
    write1(id, 48, 0); delay(5); write1(id, 13, 55); delay(5); write2(id, 16, 800); delay(5); write1(id, 19, 37); delay(5); write1(id, 48, 1); delay(5);
    uint8_t t = 0, u = 0, m[2] = {0}; return read(id, 13, &t, 1) && read(id, 16, m, 2) && read(id, 19, &u, 1) && t == 55 && (m[0] << 8 | m[1]) == 800 && u == 37;
  }
 private:
  static int sign(int v, int bit) { return v & (1 << bit) ? -(v & ((1 << bit) - 1)) : v; }
  void send(uint8_t id, uint8_t ins, const uint8_t* p, uint8_t n) {
    uint8_t b[110]; b[0] = b[1] = 0xFF; b[2] = id; b[3] = n + 2; b[4] = ins; uint8_t c = id + b[3] + ins;
    for (int i = 0; i < n; i++) { b[5 + i] = p[i]; c += p[i]; }
    b[5 + n] = ~c; while (Serial1.available()) Serial1.read();
    digitalWrite(PIN_SERVO_DIR, LOW); Serial1.write(b, n + 6); Serial1.flush(); digitalWrite(PIN_SERVO_DIR, HIGH);
    // everything we say is heard back on the same wire: throw that away
    uint32_t t = micros(); int got = 0; while (got < n + 6 && micros() - t < 1500) if (Serial1.available()) { Serial1.read(); got++; }
  }
  bool request(uint8_t id, uint8_t ins, const uint8_t* p, uint8_t n, uint8_t* out, uint8_t want) {
    send(id, ins, p, n); if (id == 0xFE) return true;
    uint8_t b[24]; int k = 0; uint32_t t = micros(); const int len = want + 6;
    while (k < len && micros() - t < 1800) if (Serial1.available()) { uint8_t c = Serial1.read(); if ((k < 2 && c != 0xFF)) { k = 0; continue; } b[k++] = c; }
    if (k < len || b[2] != id) return false;
    uint8_t c = 0; for (int i = 2; i < len - 1; i++) c += b[i];
    if ((uint8_t)~c != b[len - 1]) return false;
    if (out && want) memcpy(out, b + 5, want); return true;
  }
};
