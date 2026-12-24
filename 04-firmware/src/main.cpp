// Wombot firmware v1. One loop keeps his balance and moves the motors 50 times a second; the rest is Wi-Fi, camera and sound.
#include <Arduino.h>
#include <WiFi.h>
#include <ESPmDNS.h>
#include <Update.h>
#include <Preferences.h>
#include <esp_http_server.h>
#include <esp_task_wdt.h>
#include "config.h"
#include "servobus.h"
#include "imu.h"
#include "audio.h"
#include "camera.h"
#include "policy.h"
#include "movelist.h"
#include "walk_params.h"
#include "page.h"

ServoBus bus; Imu imu; Audio audio; Policy policy; Gait gait; MovePlayer player; Preferences prefs;
enum State { OFF, RISE, STAND, WALK_, MOVE, FALLEN, HELP, SETUP, FLAT };
static const char* STATE_NAME[] = {"resting", "standing up", "standing", "walking", "moving", "fell over", "needs a hand", "set-up", "battery empty"};
volatile State state = OFF; volatile float cmd[4] = {0}; volatile uint32_t cmdAt = 0; volatile int wish = 0;    // wish: action asked for by phone or brain
volatile uint32_t cameraUsed = 0, lastUse = 0; volatile bool ears = false, autoGetup = true, usePolicy = false, cameraOk = false; volatile float volts = 0; char warning[48] = "", code[8] = "";
ServoState sv[NJ]; float q[NJ], measured[NJ], speedNow[NJ], trim[NJ]; int8_t dirn[NJ]; uint32_t hotSince[NJ]; char ssid[33], pass[65];
volatile int testJoint = -1; volatile uint32_t testAt = 0;
enum Wish { W_NONE, W_OFF, W_STAND, W_SIT, W_GETUP, W_WAVE, W_DANCE, W_ROLL, W_CENTRE };

// ---- motors ------------------------------------------------------------------------------------------------------
static const float COUNT = 1024.0f / 300.0f;
uint16_t toCount(int j, float rad) { return constrain((int)lroundf(512 + dirn[j] * (rad * RAD_TO_DEG - SERVO_MID[j] + trim[j]) * COUNT), 20, 1003); }
float toRad(int j, int count) { return ((count - 512) / COUNT * dirn[j] + SERVO_MID[j] - trim[j]) * DEG_TO_RAD; }
void moveAll(uint16_t speed) { uint16_t p[NJ]; for (int j = 0; j < NJ; j++) p[j] = toCount(j, q[j]); bus.syncMove(SERVO_ID, p, NJ, speed); }
void letGo() { bus.torqueAll(false); delay(2); bus.torqueAll(false); digitalWrite(PIN_SERVO_EN, LOW); state = OFF; }
void powerMotors() { if (!digitalRead(PIN_SERVO_EN)) { digitalWrite(PIN_SERVO_EN, HIGH); delay(350); } }
bool readAll() { int ok = 0; for (int j = 0; j < NJ; j++) if (bus.feedback(SERVO_ID[j], sv[j])) { ok++; measured[j] = toRad(j, sv[j].pos); } return ok == NJ; }
void standPose(float* o) { Gait g; g.p = WALK; g.update(0, 0, 0, false, 0, 0, 0, 0, 0.02f, o); }
float riseFrom[NJ], riseT = 0; int tries = 0; uint32_t stateAt = 0; const Move* nextIdle = nullptr; bool sitting = false;
void enter(State s) { state = s; stateAt = millis(); }
void rise() {      // wake the motors where they are, then go slowly to standing
  if (volts > 4 && volts < BATT_LOW) { strcpy(warning, "Battery is low, charge it"); audio.beep(300, 200); return; }
  powerMotors(); if (!readAll()) { strcpy(warning, "A motor is not answering"); digitalWrite(PIN_SERVO_EN, LOW); audio.beep(250, 300); return; }
  memcpy(riseFrom, measured, sizeof measured); memcpy(q, measured, sizeof q); moveAll(0); bus.torqueAll(true); riseT = 0; warning[0] = 0; sitting = false; enter(RISE);
}
void playMove(const Move& m) { player.start(&m, q); sitting = &m == &SIT; enter(MOVE); }

// ---- eyes --------------------------------------------------------------------------------------------------------
void eye(int ch, float b) { ledcWrite(ch, 255 - (int)(255 * constrain(b, 0.0f, 1.0f) * constrain(b, 0.0f, 1.0f))); }
void eyes() {
  float t = millis() / 1000.0f; static float blinkAt = 3; float a = 0.75f, b = 0;
  if (t > blinkAt) { a = 0; if (t > blinkAt + 0.12f) blinkAt = t + 2 + (esp_random() % 400) / 100.0f; }
  if (state == OFF) a = 0.15f + 0.12f * sinf(t * 2); if (audio.speaking) b = 0.3f + 0.5f * fabsf(sinf(t * 14)); else if (ears) b = 0.35f; if (millis() - cameraUsed < 1500 && cameraUsed) b = max(b, 0.25f);   // blue in the eyes = camera or ears are on
  if (state == FALLEN || state == HELP) a = fmodf(t, 0.6f) < 0.3f ? 0.9f : 0; if (state == FLAT) { a = fmodf(t, 3) < 0.1f ? 0.5f : 0; b = 0; } if (WiFi.getMode() == WIFI_AP) b = max(b, 0.25f + 0.25f * sinf(t * 4));
  eye(0, a); eye(1, a); eye(2, b);
}

// ---- the 50 Hz loop ----------------------------------------------------------------------------------------------
void think(float dt) {
  // battery and heat first
  static float low = 0; volts += (analogReadMilliVolts(PIN_VSENSE) * 133.0f / 33.0f / 1000 - volts) * 0.02f; bool onBattery = volts > 4;
  if (onBattery && volts < BATT_EMPTY && millis() > 8000) low += dt; else low = 0;
  if (low > 1.5f && state != FLAT) { letGo(); strcpy(warning, "Battery empty, charge it"); enter(FLAT); } if (state == FLAT) { return; }
  int w = wish; wish = W_NONE; if (w == W_OFF) { letGo(); return; } if (state == SETUP) { if (w == W_STAND) { letGo(); rise(); } return; }
  bool powered = state != OFF; static int rr = 0;
  if (powered) {
    if (usePolicy && state == WALK_) { float was[NJ]; memcpy(was, measured, sizeof was); readAll(); for (int j = 0; j < NJ; j++) speedNow[j] += ((measured[j] - was[j]) / dt - speedNow[j]) * 0.5f; }
    else for (int k = 0; k < 3; k++) { rr = (rr + 1) % NJ; if (bus.feedback(SERVO_ID[rr], sv[rr])) measured[rr] = toRad(rr, sv[rr].pos); }
    for (int j = 0; j < NJ; j++) {
      if (sv[j].temp >= SERVO_VERY_HOT && sv[j].ok()) { snprintf(warning, sizeof warning, "%s motor too hot, resting", JOINT_NAME[j]); letGo(); return; }
      if (!sv[j].ok() && sv[j].miss != 255) { snprintf(warning, sizeof warning, "Lost the %s motor", JOINT_NAME[j]); letGo(); return; }
      if (abs(sv[j].load) > 620) { if (!hotSince[j]) hotSince[j] = millis(); if (millis() - hotSince[j] > 2000) { snprintf(warning, sizeof warning, "%s motor is stuck", JOINT_NAME[j]); hotSince[j] = 0; letGo(); return; } } else hotSince[j] = 0;
    }
    int hottest = 0; for (int j = 0; j < NJ; j++) if (sv[j].ok()) hottest = max(hottest, sv[j].temp); if (hottest >= SERVO_HOT && (state == STAND || state == WALK_)) { strcpy(warning, "Motors warm, taking a break"); playMove(SIT); }
    if (onBattery && volts < BATT_LOW && (state == STAND || state == WALK_)) { strcpy(warning, "Battery low, sitting down"); playMove(SIT); nextIdle = nullptr; }
  }
  bool upright = imu.up[2] > 0.55f; static float down = 0; down = (state == STAND || state == WALK_ || state == MOVE) && !upright ? down + dt : 0;
  bool rolling = state == MOVE && player.m && (player.m == &ROLL || player.m == &GETUP_BACK || player.m == &GETUP_FRONT);
  if (down > 0.2f && !rolling) { tries = 0; player.m = nullptr; for (int j = 0; j < NJ; j++) q[j] = measured[j]; enter(FALLEN); }
  if (w == W_STAND || w == W_GETUP) { if (state == OFF || state == HELP) { if (upright || !imu.ok) rise(); else { rise(); if (state == RISE) { tries = 0; enter(FALLEN); } } } else if (sitting) { riseT = 0; memcpy(riseFrom, q, sizeof q); sitting = false; enter(RISE); } else if (!upright) { tries = 0; enter(FALLEN); } }
  if ((state == STAND || state == WALK_) && upright) { if (w == W_SIT) playMove(SIT); if (w == W_WAVE) playMove(WAVE); if (w == W_DANCE) playMove(DANCE); if (w == W_ROLL) { if (ROLL_WORKS) playMove(ROLL); else playMove(WAVE); } }
  float c[4] = {cmd[0], cmd[1], cmd[2], cmd[3]}; if (millis() - cmdAt > 500) c[0] = c[1] = c[2] = c[3] = 0;
  float tq[NJ]; standPose(tq);
  switch (state) {
    case RISE: { riseT += dt; float s = smooth01(riseT / 1.6f); for (int j = 0; j < NJ; j++) q[j] = riseFrom[j] + (tq[j] - riseFrom[j]) * s; if (riseT > 1.7f) { gait.p = WALK; gait.amp = 0; enter(STAND); } break; }
    case STAND: case WALK_: {
      bool go = fabsf(c[0]) + fabsf(c[1]) + fabsf(c[2]) > 0.05f; float lookP = c[3] * 0.18f;
      if (usePolicy && policy.ready && go) { float rate[3] = {imu.droll, imu.dpitch, imu.dyaw}, cm[3] = {c[0] * (c[0] > 0 ? MAX_FWD : MAX_BACK), c[1] * MAX_SIDE, c[2] * MAX_TURN}; if (state != WALK_) policy.reset(); { float down[3] = {-imu.up[0], -imu.up[1], -imu.up[2]}; policy.run(rate, down, cm, measured, speedNow, q); } }
      else gait.update(c[0] * (c[0] > 0 ? MAX_FWD : MAX_BACK), c[1] * MAX_SIDE, c[2] * MAX_TURN, go, imu.roll, imu.pitch, imu.droll, imu.dpitch, dt, q, 0, 0, lookP, 0);
      State ns = go || gait.amp > 0.05f ? WALK_ : STAND; if (ns != state) enter(ns); break; }
    case MOVE: { player.update(dt, q); if (!player.active()) { if (sitting) { static float rest = 0; if (millis() - stateAt > 2600) { letGo(); return; } (void)rest; } else { riseT = 0.8f; memcpy(riseFrom, q, sizeof q); enter(imu.up[2] > 0.7f ? RISE : FALLEN); } } break; }
    case FALLEN: {
      if (millis() - stateAt < 700) { for (int j = 0; j < NJ; j++) q[j] += (tq[j] - q[j]) * 0.08f; break; }
      if (upright) { riseT = 0; memcpy(riseFrom, q, sizeof q); enter(RISE); break; }
      if (!autoGetup || tries >= 3 || !imu.calibrated) { strcpy(warning, "Please stand me up, then tap Stand"); bus.torqueAll(false); enter(HELP); audio.beep(500, 120); audio.beep(350, 200); break; }
      if (fabsf(imu.up[1]) > 0.8f) { for (int j = 0; j < NJ; j++) q[j] = tq[j]; q[5] = q[11] = (millis() / 500) % 2 ? 2.2f : -0.8f; if (millis() - stateAt > 3000) { tries++; stateAt = millis() - 700; } break; }   // on his side: swing the arms to tip over
      tries++; playMove(imu.up[0] > 0 ? GETUP_BACK : GETUP_FRONT); break; }
    case HELP: if (upright && millis() - stateAt > 4000 && fabsf(imu.dpitch) < 0.2f) {} return;
    default: return;
  }
  guardPose(q); moveAll(0);
}
void control(void*) {
  esp_task_wdt_init(1, true); esp_task_wdt_add(nullptr);     // if this loop ever hangs, the chip restarts and the motors lose power
  TickType_t t = xTaskGetTickCount(); int n = 0; for (;;) { esp_task_wdt_reset(); imu.update(0.005f); if (++n % 4 == 0) { if (testJoint >= 0 && state == SETUP) { int j = testJoint; float a = j % 6 == 5 ? 30 : 0; float k = millis() - testAt; float add = k < 900 ? 15 * sinf(k / 900 * PI) : 0; q[j] = (a + add) * DEG_TO_RAD; moveAll(300); if (k > 1000) testJoint = -1; } think(0.02f); } if (n % 8 == 0) eyes(); vTaskDelayUntil(&t, pdMS_TO_TICKS(5)); }
}

// ---- talking to the phone and the brain ----------------------------------------------------------------------------
httpd_handle_t web = nullptr, cam = nullptr; volatile int phone[4] = {-1, -1, -1, -1}, brain = -1;
bool allowed(httpd_req_t* r) { if (WiFi.getMode() == WIFI_AP) return true; char u[64], k[12]; return httpd_req_get_url_query_str(r, u, sizeof u) == ESP_OK && httpd_query_key_value(u, "k", k, sizeof k) == ESP_OK && !strcmp(k, code); }
esp_err_t refuse(httpd_req_t* r) { httpd_resp_set_status(r, "403 Forbidden"); return httpd_resp_sendstr(r, "Wrong remote code"); }
void sendTo(int fd, const char* s, size_t n, bool text = true) { if (fd < 0) return; httpd_ws_frame_t f = {}; f.type = text ? HTTPD_WS_TYPE_TEXT : HTTPD_WS_TYPE_BINARY; f.payload = (uint8_t*)s; f.len = n; if (httpd_ws_send_frame_async(web, fd, &f) != ESP_OK) { if (fd == brain) brain = -1; for (auto& p : phone) if (p == fd) p = -1; } }
void tellPhones(const String& s) { for (int p : phone) sendTo(p, s.c_str(), s.length()); }
void saveJoints() { prefs.begin("joints", false); prefs.putBytes("trim", trim, sizeof trim); prefs.putBytes("dir", dirn, sizeof dirn); prefs.end(); }
void enterSetup() { if (state == SETUP) return; powerMotors(); for (int j = 0; j < NJ; j++) q[j] = SERVO_MID[j] * DEG_TO_RAD; state = SETUP; }
void setupCmd(char c, char* a) {
  int j = atoi(a);
  if (c == 'I' && j >= 0 && j < NJ) { state = SETUP; powerMotors(); int from = -1; for (int id = 1; id <= 20 && from < 0; id++) if (bus.ping(id)) from = id; bool ok = from > 0 && bus.setId(from, SERVO_ID[j]) && bus.protect(SERVO_ID[j]); if (ok) { audio.beep(900, 90); bus.write1(SERVO_ID[j], 40, 1); bus.write2(SERVO_ID[j], 42, 512); } tellPhones(String("#id,") + j + "," + (ok ? 1 : 0)); }
  if (c == 'M' && j >= 0 && j < NJ) { enterSetup(); bus.torqueAll(true); testAt = millis(); testJoint = j; }
  if (c == 'F' && j >= 0 && j < NJ) { dirn[j] = -dirn[j]; trim[j] = -trim[j]; enterSetup(); testAt = millis(); testJoint = j; }
  if (c == 'T' && j >= 0 && j < NJ) { char* k = strchr(a, ','); if (k) trim[j] = constrain(trim[j] + atof(k + 1), -20.0f, 20.0f); enterSetup(); moveAll(200); tellPhones(String("#trim,") + j + "," + String(trim[j], 1)); }
  if (c == 'S') { if (!strcmp(a, "centre")) { enterSetup(); bus.torqueAll(true); uint16_t p[NJ]; for (auto& x : p) x = 512; bus.syncMove(SERVO_ID, p, NJ, 200); } if (!strcmp(a, "save")) { saveJoints(); powerMotors(); int good = 0; for (int k = 0; k < NJ; k++) good += bus.protect(SERVO_ID[k]); if (good < NJ) { tellPhones(String("#msg,Saved, but only ") + good + " of 12 motors took their safety limits. Check the plugs and save again."); letGo(); return; } audio.beep(900, 80); audio.beep(1200, 120); tellPhones("#msg,Saved"); letGo(); }
    if (!strcmp(a, "up")) tellPhones(imu.teach(0) ? "#msg,Good. Now lay him on his back." : "#msg,Can't read the balance sensor"); if (!strcmp(a, "back")) { bool ok = imu.teach(1); tellPhones(ok ? "#msg,Done, he knows which way is up." : "#msg,Do the standing step first, then lay him flat."); } }
}
void message(char* m, bool fromBrain) {
  if (m[1] == ',' || m[1] == 0) { char* a = m + (m[1] ? 2 : 1);
    switch (m[0]) {
      case 'J': { float v[4] = {0}; sscanf(a, "%f,%f,%f,%f", v, v + 1, v + 2, v + 3); for (int i = 0; i < 4; i++) cmd[i] = constrain(v[i], -1.0f, 1.0f); cmdAt = millis(); break; }
      case 'A': { static const char* n[] = {"", "off", "stand", "sit", "getup", "wave", "dance", "roll"}; for (int i = 1; i < 8; i++) if (!strcmp(a, n[i])) wish = i; break; }
      case 'E': ears = !ears; audio.beep(ears ? 900 : 500, 80); break; case 'G': autoGetup = !autoGetup; break; case 'B': usePolicy = !usePolicy && policy.ready; break;
      case 'Q': if (brain >= 0) sendTo(brain, m, strlen(m)); else tellPhones(">Start brain.py on your computer so I can think."); break;
      case '>': tellPhones(m); break; case 'X': audio.stop(); break;
      case 'W': { char* nl = strchr(a, '\n'); if (nl && !fromBrain) { *nl = 0; prefs.begin("wifi", false); prefs.putString("s", a); prefs.putString("p", nl + 1); prefs.end(); tellPhones("#msg,Joining. Connect your phone to the same Wi-Fi and open wombot.local"); delay(600); ESP.restart(); } break; }
      default: if (!fromBrain) setupCmd(m[0], a);
    } }
}
esp_err_t wsHandler(httpd_req_t* r) {
  bool isBrain = strncmp(r->uri, "/brain", 6) == 0; int fd = httpd_req_to_sockfd(r);
  if (r->method == HTTP_GET) { if (!allowed(r)) return ESP_FAIL; if (isBrain) { brain = fd; ears = true; audio.beep(700, 70); audio.beep(1000, 90); } else { static int k = 0; phone[k++ % 4] = fd; } return ESP_OK; }
  httpd_ws_frame_t f = {}; if (httpd_ws_recv_frame(r, &f, 0) != ESP_OK || f.len > 8192) return ESP_FAIL; static uint8_t buf[8200]; f.payload = buf; if (f.len && httpd_ws_recv_frame(r, &f, 8192) != ESP_OK) return ESP_FAIL;
  if (f.type == HTTPD_WS_TYPE_BINARY && isBrain) audio.queue(buf, f.len & ~1); else if (f.type == HTTPD_WS_TYPE_TEXT && f.len) { buf[f.len] = 0; message((char*)buf, isBrain); } return ESP_OK;
}
esp_err_t pageHandler(httpd_req_t* r) { httpd_resp_set_type(r, "text/html"); return httpd_resp_send(r, PAGE, sizeof PAGE - 1); }
esp_err_t photoHandler(httpd_req_t* r) { if (!allowed(r)) return refuse(r); cameraUsed = millis(); camera_fb_t* fb = cameraOk ? esp_camera_fb_get() : nullptr; if (!fb) return httpd_resp_send_500(r); httpd_resp_set_type(r, "image/jpeg"); esp_err_t e = httpd_resp_send(r, (char*)fb->buf, fb->len); esp_camera_fb_return(fb); return e; }
esp_err_t streamHandler(httpd_req_t* r) {
  if (!allowed(r)) return refuse(r); if (!cameraOk) return httpd_resp_send_500(r); httpd_resp_set_type(r, "multipart/x-mixed-replace;boundary=wmb"); char h[80]; esp_err_t e = ESP_OK;
  while (e == ESP_OK) { cameraUsed = millis(); camera_fb_t* fb = esp_camera_fb_get(); if (!fb) break; int n = snprintf(h, sizeof h, "\r\n--wmb\r\nContent-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n", (unsigned)fb->len); e = httpd_resp_send_chunk(r, h, n); if (e == ESP_OK) e = httpd_resp_send_chunk(r, (char*)fb->buf, fb->len); esp_camera_fb_return(fb); vTaskDelay(pdMS_TO_TICKS(45)); } return e;
}
esp_err_t fileHandler(httpd_req_t* r) {
  if (!allowed(r)) return refuse(r); bool fw = strncmp(r->uri, "/update", 7) == 0; wish = W_OFF; delay(80); static char b[2048]; int left = r->content_len; File f; if (fw) { if (!Update.begin(left)) return httpd_resp_sendstr(r, "That file doesn't fit"); } else f = LittleFS.open("/policy.bin", "w");
  while (left > 0) { int n = httpd_req_recv(r, b, min(left, (int)sizeof b)); if (n == HTTPD_SOCK_ERR_TIMEOUT) continue; if (n <= 0) { if (fw) Update.abort(); return ESP_FAIL; } if (fw) Update.write((uint8_t*)b, n); else f.write((uint8_t*)b, n); left -= n; }
  if (fw) { bool ok = Update.end(true); httpd_resp_sendstr(r, ok ? "Installed, he is restarting" : "That is not a Wombot firmware file"); if (ok) { delay(500); ESP.restart(); } return ESP_OK; }
  f.close(); return httpd_resp_sendstr(r, policy.load() ? "Trained moves loaded" : "That file is not a Wombot policy");
}
void startWeb() {
  httpd_config_t c = HTTPD_DEFAULT_CONFIG(); c.max_open_sockets = 7; c.lru_purge_enable = true; c.stack_size = 8192; c.core_id = 0; c.uri_match_fn = httpd_uri_match_wildcard; httpd_start(&web, &c);
  auto on = [](httpd_handle_t h, const char* u, httpd_method_t m, esp_err_t (*fn)(httpd_req_t*), bool ws = false) { httpd_uri_t x = {}; x.uri = u; x.method = m; x.handler = fn; x.is_websocket = ws; httpd_register_uri_handler(h, &x); };
  on(web, "/ws", HTTP_GET, wsHandler, true); on(web, "/brain", HTTP_GET, wsHandler, true); on(web, "/photo.jpg", HTTP_GET, photoHandler); on(web, "/policy", HTTP_POST, fileHandler); on(web, "/update", HTTP_POST, fileHandler); on(web, "/*", HTTP_GET, pageHandler);
  httpd_config_t d = HTTPD_DEFAULT_CONFIG(); d.server_port = 81; d.ctrl_port = 32769; d.core_id = 0; d.max_open_sockets = 2; d.lru_purge_enable = true; d.uri_match_fn = httpd_uri_match_wildcard; httpd_start(&cam, &d); on(cam, "/*", HTTP_GET, streamHandler);
}
void listen(void*) { static int16_t b[512]; for (;;) { int n = audio.record(b, 512); if (n && brain >= 0 && ears && !audio.speaking) sendTo(brain, (char*)b, n * 2, false); if (!n) delay(10); } }
void startWifi() {
  prefs.begin("wifi", false); String s = prefs.getString("s", ""), p = prefs.getString("p", ""), k = prefs.getString("k", ""); if (k.length() != 6) { k = String(100000 + esp_random() % 900000); prefs.putString("k", k); } prefs.end(); strcpy(code, k.c_str());
  if (s.length()) { WiFi.mode(WIFI_STA); WiFi.setSleep(false); WiFi.setHostname("wombot"); WiFi.begin(s.c_str(), p.c_str()); for (int i = 0; i < 60 && WiFi.status() != WL_CONNECTED; i++) delay(250); }
  if (WiFi.status() != WL_CONNECTED) { WiFi.mode(WIFI_AP); WiFi.softAP("Wombot-setup", "wombot123"); }
  MDNS.begin("wombot"); MDNS.addService("http", "tcp", 80); Serial.printf("Wombot is at %s, remote code %s\n", WiFi.getMode() == WIFI_AP ? "http://192.168.4.1 (Wi-Fi Wombot-setup, password wombot123)" : WiFi.localIP().toString().c_str(), code);
}
void setup() {
  pinMode(PIN_SERVO_EN, OUTPUT); digitalWrite(PIN_SERVO_EN, LOW); pinMode(PIN_BUTTON, INPUT_PULLUP); Serial.begin(115200); analogSetPinAttenuation(PIN_VSENSE, ADC_11db); volts = analogReadMilliVolts(PIN_VSENSE) * 133.0f / 33.0f / 1000;
  const int pins[3] = {PIN_EYE_L, PIN_EYE_R, PIN_EYE_BLUE}; for (int i = 0; i < 3; i++) { ledcSetup(i, 5000, 8); ledcAttachPin(pins[i], i); eye(i, 0); }
  prefs.begin("joints", true); for (int j = 0; j < NJ; j++) { trim[j] = 0; dirn[j] = j < 6 ? 1 : -1; } prefs.getBytes("trim", trim, sizeof trim); prefs.getBytes("dir", dirn, sizeof dirn); prefs.end();
  LittleFS.begin(true); policy.load(); gait.p = WALK; bus.begin(); audio.begin(); imu.begin(); if (!imu.ok) strcpy(warning, "Balance sensor not found"); else if (!imu.calibrated) strcpy(warning, "Do the Set up page first");
  xTaskCreatePinnedToCore(control, "control", 8192, nullptr, 10, nullptr, 1); cameraOk = cameraBegin(); startWifi(); startWeb(); xTaskCreatePinnedToCore(listen, "ears", 4096, nullptr, 4, nullptr, 0); audio.beep(660, 90); audio.beep(880, 90); audio.beep(1320, 140);
}
void sleepNow() { letGo(); esp_camera_deinit(); WiFi.mode(WIFI_OFF); for (int i = 0; i < 3; i++) eye(i, 0); esp_sleep_enable_ext0_wakeup(GPIO_NUM_0, 0); esp_deep_sleep_start(); }    // the boot button or the power switch wakes him
void loop() {
  static uint32_t flatAt = 0, beepAt = 0; bool someone = brain >= 0; for (int p : phone) someone |= p >= 0;
  if (state != OFF || someone || WiFi.getMode() == WIFI_AP) lastUse = millis();
  if (state == FLAT) { if (!flatAt) flatAt = millis(); if (millis() - beepAt > 6000) { beepAt = millis(); for (int i = 0; i < 3; i++) audio.beep(1400 - 350 * i, 160); tellPhones(">Battery empty. Please switch me off and unplug my battery."); } if (millis() - flatAt > 180000) sleepNow(); } else flatAt = 0;
  if (millis() - lastUse > 20 * 60000UL && volts > 4) { for (int i = 0; i < 6; i++) { audio.beep(900, 150); delay(300); } sleepNow(); }      // left alone for 20 minutes
  static uint32_t held = 0, wifiAt = 0; static bool was = false; bool d = !digitalRead(PIN_BUTTON);
  if (d && !was) held = millis(); if (!d && was) { uint32_t t = millis() - held; if (t > 5000) { prefs.begin("wifi", false); prefs.remove("s"); prefs.end(); ESP.restart(); } else if (t > 40) wish = state == OFF || state == HELP ? W_STAND : W_OFF; } was = d;
  if (WiFi.getMode() == WIFI_STA && WiFi.status() != WL_CONNECTED && millis() - wifiAt > 8000) { wifiAt = millis(); WiFi.reconnect(); }
  char b[260]; int pct = constrain((int)((volts - 6.8f) / 1.5f * 100), 0, 100); if (volts > 4 && volts < BATT_WARN && !warning[0]) strcpy(warning, "Battery getting low");
  snprintf(b, sizeof b, "{\"st\":\"%s\",\"v\":%.2f,\"p\":%d,\"w\":\"%s\",\"e\":%d,\"g\":%d,\"b\":%d,\"r\":%d,\"code\":\"%s\"}", STATE_NAME[state], volts, pct, warning, ears, autoGetup, usePolicy, policy.ready, WiFi.getMode() == WIFI_AP ? code : ""); tellPhones(b); if (brain >= 0) sendTo(brain, b, strlen(b)); delay(200);
}
