#include <Arduino.h>
#include <Wire.h>
#include <U8g2lib.h>
#include <math.h>
#include "esp_sleep.h"
#include "driver/rtc_io.h"
#include <Preferences.h>

enum BtnEvent { BTN_NONE, BTN_SHORT, BTN_LONG };
struct Meas { int16_t x, y, speed; };
struct Track {
  bool    active, confirmed;
  float   x, y;
  float   vx, vy;
  float   xm[2][4];
  float   Pm[2][4][4];
  float   mu[2];
  int16_t speed;
  uint8_t hits, misses;
  float   ax, ay;
  uint8_t anchorN, movN;
  bool    phantom;
};

// pins
static const int      RADAR_RX   = 16;
static const int      RADAR_TX   = 17;
static const uint32_t RADAR_BAUD = 256000;
static const int      SDA_PIN    = 21;
static const int      SCL_PIN    = 22;
static const int      BTN_PIN    = 27;
static const gpio_num_t BTN_GPIO = GPIO_NUM_27;

// settings
static const uint32_t DEBOUNCE_MS   = 30;
static const uint32_t LONG_PRESS_MS = 1200;
static const uint32_t MENU_TIMEOUT  = 15000;

static const float SHUNT_OHM = 0.1f;
static const float BAT_R     = 0.6f;
static const float BAT_MAH   = 2200.0f;

static const int ORIGIN_X = 64;
static const int ORIGIN_Y = 63;

static const float RANGES_MM[] = {6000.0f, 4500.0f, 3000.0f};
static const uint8_t CONTRAST[] = {255, 110, 20};
static const char* CONTRAST_NAME[] = {"висока", "середня", "низька"};

U8G2_SSD1309_128X64_NONAME0_F_HW_I2C u8g2(U8G2_R0, U8X8_PIN_NONE);

// settings storage
static Preferences prefs;
static uint8_t rangeIdx    = 0;
static uint8_t contrastIdx = 0;
static bool    singleMode  = false;
static bool    showRaw     = false;

static void saveSettings() {
  prefs.putUChar("range", rangeIdx);
  prefs.putUChar("contrast", contrastIdx);
  prefs.putBool("single", singleMode);
  prefs.putBool("raw", showRaw);
}

// target tracking
static const int     MAX_TRACKS   = 4;
static const int16_t STILL_CMS    = 25;
static const float   MAX_SPEED    = 3000.0f;
static const uint8_t CONFIRM_HITS = 5;
static const uint8_t MAX_MISSES   = 8;
static const uint8_t MAX_MISSES_STILL = 30;
static const uint8_t HOLD_MIN_HITS    = 20;
static const float   MIN_RANGE_MM = 450.0f;
static const float   NEAR_ZONE_X  = 500.0f;
static const float   NEAR_ZONE_Y  = 1000.0f;
static const float   MERGE_MM     = 450.0f;
static const float   ANCHOR_MM    = 400.0f;
static const uint8_t PHANTOM_FRAMES = 40;
static const uint8_t PHANTOM_ON_PCT = 60;
static const uint8_t PHANTOM_OFF_PCT = 40;

static const float   SIGMA_R_MM   = 120.0f;
static const float   SIGMA_R_K    = 0.01f;
static const float   SIGMA_AZ_DEG = 4.0f;
static const float   SIGMA_V_MM_S = 400.0f;
static const int     USE_DOPPLER  = 1;
static const float   VEL0_MM_S    = 400.0f;
static const float   GATE_CHI2    = 9.2f;
static const float   MISS_DAMP    = 0.7f;
static const float   ACC_STILL    = 50.0f;
static const float   ACC_MOVE     = 1500.0f;
static const float   VDEC_STILL   = 0.3f;
static const float   STAY_STILL   = 0.97f;
static const float   STAY_MOVE    = 0.9f;
static const float   ACC_M[2]     = {ACC_STILL, ACC_MOVE};
static const float   VDEC_M[2]    = {VDEC_STILL, 1.0f};
static const float   P_STAY[2]    = {STAY_STILL, STAY_MOVE};
static const float   MU_MIN       = 0.001f;
static const int     DOPPLER_LL   = 1;

static Track    tracks[MAX_TRACKS];

static uint32_t lastTrackMs = 0;
static uint32_t lastFrameMs = 0;

static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

static void trackerReset() {
  for (int t = 0; t < MAX_TRACKS; t++) tracks[t].active = false;
  lastTrackMs = 0;
}

static void measNoise(float mx, float my, float R[2][2]) {
  float r  = hypotf(mx, my);
  if (r < 1.0f) r = 1.0f;
  float sr = SIGMA_R_MM + SIGMA_R_K * r;
  float st = r * SIGMA_AZ_DEG * DEG_TO_RAD;
  float ux = mx / r, uy = my / r;
  float vr = sr * sr, vt = st * st;
  R[0][0] = vr * ux * ux + vt * uy * uy;
  R[1][1] = vr * uy * uy + vt * ux * ux;
  R[0][1] = R[1][0] = (vr - vt) * ux * uy;
}

static void cvPredict(float* s, float P[4][4], float dt, float acc, float vdec) {
  s[0] += s[2] * dt;
  s[1] += s[3] * dt;
  s[2] *= vdec;
  s[3] *= vdec;
  float A[4][4];
  for (int j = 0; j < 4; j++) {
    A[0][j] = P[0][j] + dt * P[2][j];
    A[1][j] = P[1][j] + dt * P[3][j];
    A[2][j] = vdec * P[2][j];
    A[3][j] = vdec * P[3][j];
  }
  for (int i = 0; i < 4; i++) {
    P[i][0] = A[i][0] + dt * A[i][2];
    P[i][1] = A[i][1] + dt * A[i][3];
    P[i][2] = vdec * A[i][2];
    P[i][3] = vdec * A[i][3];
  }
  float q = acc * acc;
  float pp = q * dt * dt * dt * dt / 4.0f, pv = q * dt * dt * dt / 2.0f, vv = q * dt * dt;
  for (int i = 0; i < 2; i++) {
    P[i][i]         += pp;
    P[i][i + 2]     += pv;
    P[i + 2][i]     += pv;
    P[i + 2][i + 2] += vv;
  }
}

static float cvUpdate(float* s, float P[4][4], const Meas& m) {
  float R[2][2];
  measNoise(m.x, m.y, R);
  float ex = m.x - s[0], ey = m.y - s[1];
  float s00 = P[0][0] + R[0][0];
  float s11 = P[1][1] + R[1][1];
  float s01 = P[0][1] + R[0][1];
  float det = s00 * s11 - s01 * s01;
  if (det <= 0) return -1e9f;
  float i00 = s11 / det, i11 = s00 / det, i01 = -s01 / det;
  float ll = -0.5f * (i00 * ex * ex + 2 * i01 * ex * ey + i11 * ey * ey) - 0.5f * logf(det);
  float K[4][2];
  for (int i = 0; i < 4; i++) {
    K[i][0] = P[i][0] * i00 + P[i][1] * i01;
    K[i][1] = P[i][0] * i01 + P[i][1] * i11;
  }
  for (int i = 0; i < 4; i++) s[i] += K[i][0] * ex + K[i][1] * ey;
  float P0[4], P1[4];
  for (int j = 0; j < 4; j++) { P0[j] = P[0][j]; P1[j] = P[1][j]; }
  for (int i = 0; i < 4; i++)
    for (int j = 0; j < 4; j++)
      P[i][j] -= K[i][0] * P0[j] + K[i][1] * P1[j];
  if (USE_DOPPLER) {
    float r = hypotf(s[0], s[1]);
    if (r > 300.0f) {
      float h = (s[0] * s[2] + s[1] * s[3]) / r;
      float H[4] = {s[2] / r - h * s[0] / (r * r), s[3] / r - h * s[1] / (r * r), s[0] / r, s[1] / r};
      float PH[4];
      for (int i = 0; i < 4; i++) PH[i] = P[i][0] * H[0] + P[i][1] * H[1] + P[i][2] * H[2] + P[i][3] * H[3];
      float S = H[0] * PH[0] + H[1] * PH[1] + H[2] * PH[2] + H[3] * PH[3] + SIGMA_V_MM_S * SIGMA_V_MM_S;
      float e = m.speed * 10.0f - h;
      if (S > 0) {
        float z2 = e * e / S;
        if (DOPPLER_LL) ll += -0.5f * (z2 < 9.0f ? z2 : 9.0f) - 0.5f * logf(S);
        if (z2 < 9.0f) {
          for (int i = 0; i < 4; i++) s[i] += PH[i] / S * e;
          for (int i = 0; i < 4; i++)
            for (int j = 0; j < 4; j++)
              P[i][j] -= PH[i] * PH[j] / S;
        }
      }
    }
  }
  for (int i = 0; i < 4; i++)
    for (int j = i + 1; j < 4; j++)
      P[i][j] = P[j][i] = 0.5f * (P[i][j] + P[j][i]);
  return ll;
}

static void immCombine(Track& tr) {
  tr.x  = tr.mu[0] * tr.xm[0][0] + tr.mu[1] * tr.xm[1][0];
  tr.y  = tr.mu[0] * tr.xm[0][1] + tr.mu[1] * tr.xm[1][1];
  tr.vx = clampf(tr.mu[0] * tr.xm[0][2] + tr.mu[1] * tr.xm[1][2], -MAX_SPEED, MAX_SPEED);
  tr.vy = clampf(tr.mu[0] * tr.xm[0][3] + tr.mu[1] * tr.xm[1][3], -MAX_SPEED, MAX_SPEED);
}

static void immPredict(Track& tr, float dt) {
  float c[2];
  for (int j = 0; j < 2; j++)
    c[j] = tr.mu[0] * (j == 0 ? P_STAY[0] : 1 - P_STAY[0]) + tr.mu[1] * (j == 1 ? P_STAY[1] : 1 - P_STAY[1]);
  float xs[2][4], Ps[2][4][4];
  for (int j = 0; j < 2; j++) {
    float w[2];
    for (int i = 0; i < 2; i++) w[i] = tr.mu[i] * (i == j ? P_STAY[i] : 1 - P_STAY[i]) / c[j];
    for (int a = 0; a < 4; a++) xs[j][a] = w[0] * tr.xm[0][a] + w[1] * tr.xm[1][a];
    for (int a = 0; a < 4; a++)
      for (int b = 0; b < 4; b++) {
        float v = 0;
        for (int i = 0; i < 2; i++)
          v += w[i] * (tr.Pm[i][a][b] + (tr.xm[i][a] - xs[j][a]) * (tr.xm[i][b] - xs[j][b]));
        Ps[j][a][b] = v;
      }
  }
  for (int j = 0; j < 2; j++) {
    for (int a = 0; a < 4; a++) tr.xm[j][a] = xs[j][a];
    for (int a = 0; a < 4; a++)
      for (int b = 0; b < 4; b++) tr.Pm[j][a][b] = Ps[j][a][b];
    cvPredict(tr.xm[j], tr.Pm[j], dt, ACC_M[j], VDEC_M[j]);
    tr.mu[j] = c[j];
  }
  immCombine(tr);
}

static float gateDist(const Track& tr, const Meas& m) {
  float R[2][2];
  measNoise(m.x, m.y, R);
  float s00 = R[0][0], s11 = R[1][1], s01 = R[0][1];
  for (int j = 0; j < 2; j++) {
    float dx = tr.xm[j][0] - tr.x, dy = tr.xm[j][1] - tr.y;
    s00 += tr.mu[j] * (tr.Pm[j][0][0] + dx * dx);
    s11 += tr.mu[j] * (tr.Pm[j][1][1] + dy * dy);
    s01 += tr.mu[j] * (tr.Pm[j][0][1] + dx * dy);
  }
  float det = s00 * s11 - s01 * s01;
  if (det <= 0) return -1.0f;
  float ex = m.x - tr.x, ey = m.y - tr.y;
  float d2 = (s11 * ex * ex - 2 * s01 * ex * ey + s00 * ey * ey) / det;
  if (d2 > GATE_CHI2) return -1.0f;
  return d2;
}

static void immUpdate(Track& tr, const Meas& m) {
  float ll[2];
  for (int j = 0; j < 2; j++) ll[j] = cvUpdate(tr.xm[j], tr.Pm[j], m);
  float mx = ll[0] > ll[1] ? ll[0] : ll[1];
  float w0 = tr.mu[0] * expf(ll[0] - mx), w1 = tr.mu[1] * expf(ll[1] - mx);
  float sum = w0 + w1;
  if (sum > 0) { tr.mu[0] = w0 / sum; tr.mu[1] = w1 / sum; }
  tr.mu[0] = clampf(tr.mu[0], MU_MIN, 1 - MU_MIN);
  tr.mu[1] = 1 - tr.mu[0];
  immCombine(tr);
}

static void trackInit(Track& tr, const Meas& m) {
  float R[2][2];
  measNoise(m.x, m.y, R);
  tr = {};
  tr.active = true;
  for (int j = 0; j < 2; j++) {
    tr.xm[j][0] = m.x;
    tr.xm[j][1] = m.y;
    tr.Pm[j][0][0] = R[0][0]; tr.Pm[j][1][1] = R[1][1]; tr.Pm[j][0][1] = tr.Pm[j][1][0] = R[0][1];
    tr.Pm[j][2][2] = tr.Pm[j][3][3] = VEL0_MM_S * VEL0_MM_S;
    tr.mu[j] = 0.5f;
  }
  tr.x = tr.ax = m.x;
  tr.y = tr.ay = m.y;
  tr.speed = m.speed;
  tr.hits = 1;
}

static void trackerUpdate(const Meas* m, int n) {
  uint32_t now = millis();
  float dt = lastTrackMs ? (now - lastTrackMs) / 1000.0f : 0.1f;
  dt = clampf(dt, 0.02f, 0.5f);
  lastTrackMs = now;

  for (int t = 0; t < MAX_TRACKS; t++)
    if (tracks[t].active) immPredict(tracks[t], dt);

  float cost[3][MAX_TRACKS];
  for (int k = 0; k < n; k++)
    for (int t = 0; t < MAX_TRACKS; t++)
      cost[k][t] = tracks[t].active ? gateDist(tracks[t], m[k]) : -1.0f;

  int bestAsg[3] = {-1, -1, -1}, asg[3] = {-1, -1, -1};
  int bestMatched = -1;
  float bestCost = 1e30f;
  int total = 1;
  for (int k = 0; k < n; k++) total *= MAX_TRACKS + 1;
  for (int code = 0; code < total; code++) {
    int c = code, matched = 0;
    float sum = 0;
    bool ok = true;
    for (int k = 0; k < n && ok; k++) {
      int t = c % (MAX_TRACKS + 1) - 1;
      c /= MAX_TRACKS + 1;
      asg[k] = t;
      if (t < 0) continue;
      if (cost[k][t] < 0) { ok = false; break; }
      for (int j = 0; j < k; j++) if (asg[j] == t) ok = false;
      matched++;
      sum += cost[k][t];
    }
    if (!ok) continue;
    if (matched > bestMatched || (matched == bestMatched && sum < bestCost)) {
      bestMatched = matched; bestCost = sum;
      for (int k = 0; k < n; k++) bestAsg[k] = asg[k];
    }
  }

  bool tUsed[MAX_TRACKS] = {false};
  for (int k = 0; k < n; k++) {
    int t = bestAsg[k];
    if (t < 0) continue;
    tUsed[t] = true;
    Track& tr = tracks[t];
    immUpdate(tr, m[k]);
    tr.speed = m[k].speed;
    if (tr.hits < 255) tr.hits++;
    tr.misses = 0;
    if (tr.hits >= CONFIRM_HITS) tr.confirmed = true;

    if (hypotf(tr.x - tr.ax, tr.y - tr.ay) > ANCHOR_MM) {
      tr.ax = tr.x; tr.ay = tr.y; tr.anchorN = 0; tr.movN = 0; tr.phantom = false;
    } else {
      if (tr.anchorN >= 200) { tr.anchorN /= 2; tr.movN /= 2; }
      tr.anchorN++;
      if (abs(m[k].speed) >= STILL_CMS) tr.movN++;
      if (tr.anchorN >= PHANTOM_FRAMES) {
        int pct = tr.movN * 100 / tr.anchorN;
        if (pct >= PHANTOM_ON_PCT) tr.phantom = true;
        else if (pct < PHANTOM_OFF_PCT) tr.phantom = false;
      }
    }
  }

  for (int t = 0; t < MAX_TRACKS; t++) {
    if (!tracks[t].active || tUsed[t]) continue;
    for (int j = 0; j < 2; j++) { tracks[t].xm[j][2] *= MISS_DAMP; tracks[t].xm[j][3] *= MISS_DAMP; }
    immCombine(tracks[t]);
    tracks[t].misses++;
    bool held = tracks[t].confirmed && abs(tracks[t].speed) < STILL_CMS && tracks[t].hits >= HOLD_MIN_HITS;
    uint8_t limit = !tracks[t].confirmed ? 1 : (held ? MAX_MISSES_STILL : MAX_MISSES);
    if (tracks[t].misses > limit) tracks[t].active = false;
  }

  for (int a = 0; a < MAX_TRACKS; a++) {
    if (!tracks[a].active) continue;
    for (int b = a + 1; b < MAX_TRACKS; b++) {
      if (!tracks[b].active) continue;
      if (hypotf(tracks[a].x - tracks[b].x, tracks[a].y - tracks[b].y) > MERGE_MM) continue;
      int weaker = (tracks[a].hits >= tracks[b].hits) ? b : a;
      tracks[weaker].active = false;
      if (weaker == a) break;
    }
  }

  for (int k = 0; k < n; k++) {
    if (bestAsg[k] >= 0) continue;
    for (int t = 0; t < MAX_TRACKS; t++) {
      if (tracks[t].active) continue;
      trackInit(tracks[t], m[k]);
      break;
    }
  }
}

static bool trackShown(int t) { return tracks[t].active && tracks[t].confirmed && !tracks[t].phantom; }

// radar saturation
static uint16_t satHist = 0;
static void noteRawCount(int n) { satHist = (uint16_t)(((satHist << 1) | (n >= 3 ? 1 : 0)) & 0x3FF); }
static bool radarSaturated() { return __builtin_popcount(satHist) >= 6; }

// radar frame reception
static bool radarAccept(const Meas& m) {
  if (hypotf(m.x, m.y) < MIN_RANGE_MM) return false;
  if (fabsf(m.x) < NEAR_ZONE_X && m.y < NEAR_ZONE_Y) return false;
  return true;
}

static Meas    rawPts[3];
static uint8_t rawN = 0;

static int16_t decodeSigned(uint16_t raw) {
  int16_t v = raw & 0x7FFF;
  return (raw & 0x8000) ? v : -v;
}

static bool readRadar() {
  static const uint8_t header[4] = {0xAA, 0xFF, 0x03, 0x00};
  static uint8_t buf[30];
  static uint8_t idx = 0;
  bool gotFrame = false;

  while (Serial2.available()) {
    uint8_t b = Serial2.read();
    if (idx < 4) {
      if (b == header[idx])      buf[idx++] = b;
      else if (b == header[0]) { buf[0] = b; idx = 1; }
      else                       idx = 0;
      continue;
    }
    buf[idx++] = b;
    if (idx < 30) continue;
    idx = 0;
    if (buf[28] != 0x55 || buf[29] != 0xCC) continue;

    Meas m[3];
    int n = 0, raw = 0;
    for (int i = 0; i < 3; i++) {
      const uint8_t* p = buf + 4 + i * 8;
      uint16_t rx = p[0] | (p[1] << 8);
      uint16_t ry = p[2] | (p[3] << 8);
      uint16_t rs = p[4] | (p[5] << 8);
      if ((rx | ry) == 0) continue;
      Meas mm = {decodeSigned(rx), decodeSigned(ry), decodeSigned(rs)};
      rawPts[raw++] = mm;
      if (!radarAccept(mm)) continue;
      m[n++] = mm;
    }
    rawN = raw;
    noteRawCount(raw);
    trackerUpdate(m, n);
    lastFrameMs = millis();
    gotFrame = true;
  }
  return gotFrame;
}

// radar commands
static void radarSend(const uint8_t* d, size_t n) {
  Serial2.write(d, n);
  Serial2.flush();
  delay(150);
}

static void radarSetSingle(bool single) {
  static const uint8_t cfgOn[]  = {0xFD, 0xFC, 0xFB, 0xFA, 0x04, 0x00, 0xFF, 0x00, 0x01, 0x00, 0x04, 0x03, 0x02, 0x01};
  static const uint8_t one[]    = {0xFD, 0xFC, 0xFB, 0xFA, 0x02, 0x00, 0x80, 0x00, 0x04, 0x03, 0x02, 0x01};
  static const uint8_t multi[]  = {0xFD, 0xFC, 0xFB, 0xFA, 0x02, 0x00, 0x90, 0x00, 0x04, 0x03, 0x02, 0x01};
  static const uint8_t cfgOff[] = {0xFD, 0xFC, 0xFB, 0xFA, 0x02, 0x00, 0xFE, 0x00, 0x04, 0x03, 0x02, 0x01};
  radarSend(cfgOn, sizeof(cfgOn));
  radarSend(single ? one : multi, sizeof(one));
  radarSend(cfgOff, sizeof(cfgOff));
  while (Serial2.available()) Serial2.read();
  trackerReset();
  Serial.printf("Radar mode: %s\n", single ? "single target" : "multi target");
}

// INA3221
static uint8_t inaAddr = 0;

struct Power {
  bool  ok;
  float vBat, iBat;
  float v5,  i5;
  bool  chg;
  float iAvg;
  float hLeft, hFull;
};
static Power   pw = {false, 0, 0, 0, 0, false, 0, -1, -1};
static uint8_t inaFails = 0;

static bool inaReadOnce(uint8_t addr, uint8_t reg, uint16_t &val) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)addr, 2) != 2) return false;
  uint16_t hi = Wire.read();
  uint16_t lo = Wire.read();
  val = (hi << 8) | lo;
  return true;
}

static bool inaRead(uint8_t addr, uint8_t reg, uint16_t &val) {
  if (inaReadOnce(addr, reg, val)) return true;
  delayMicroseconds(200);
  return inaReadOnce(addr, reg, val);
}

static bool inaWrite(uint8_t reg, uint16_t val) {
  Wire.beginTransmission(inaAddr);
  Wire.write(reg);
  Wire.write(val >> 8);
  Wire.write(val & 0xFF);
  return Wire.endTransmission() == 0;
}

static void inaBegin() {
  inaAddr = 0;
  for (uint8_t a = 0x40; a <= 0x43; a++) {
    uint16_t id;
    if (inaRead(a, 0xFE, id) && id == 0x5449) { inaAddr = a; break; }
  }
  if (!inaAddr) {
    Serial.println("INA3221 not found (0x40..0x43)");
    return;
  }
  inaWrite(0x00, 0x6527);
  Serial.printf("INA3221 found at 0x%02X\n", inaAddr);
}

static void inaSleep() {
  if (inaAddr) inaWrite(0x00, 0x6520);
}

static float shuntVolts(uint16_t raw) { return (float)((int16_t)raw / 8) * 40e-6f; }
static float busVolts(uint16_t raw)   { return (float)((int16_t)raw / 8) * 0.008f; }

static void readPower() {
  if (!inaAddr) {
    static uint32_t lastScan = 0;
    if (millis() - lastScan > 2000) { lastScan = millis(); inaBegin(); }
    pw.ok = false;
    return;
  }
  uint16_t s1, b1, s2, b2;
  if (!inaRead(inaAddr, 0x01, s1) || !inaRead(inaAddr, 0x02, b1) ||
      !inaRead(inaAddr, 0x03, s2) || !inaRead(inaAddr, 0x04, b2)) {
    if (++inaFails >= 8) { pw.ok = false; inaAddr = 0; inaFails = 0; Serial.println("INA3221 lost"); }
    return;
  }
  inaFails = 0;
  float vB = busVolts(b1), iB = shuntVolts(s1) / SHUNT_OHM;
  float v5 = busVolts(b2), i5 = shuntVolts(s2) / SHUNT_OHM;
  if (!pw.ok) {
    pw.vBat = vB; pw.iBat = iB; pw.v5 = v5; pw.i5 = i5; pw.iAvg = iB;
  } else {
    const float k = 0.3f;
    pw.vBat += k * (vB - pw.vBat);  pw.iBat += k * (iB - pw.iBat);
    pw.v5   += k * (v5 - pw.v5);    pw.i5   += k * (i5 - pw.i5);
    pw.iAvg += 0.02f * (iB - pw.iAvg);
  }
  pw.ok = true;
  if (pw.iBat < -0.04f)      pw.chg = true;
  else if (pw.iBat > -0.01f) pw.chg = false;
}

// battery charge and runtime estimation
static bool batteryPresent() { return pw.ok && pw.vBat > 2.5f; }
static bool charging()       { return batteryPresent() && pw.chg; }

static float batteryRestVolts() { return pw.vBat + pw.iBat * BAT_R; }

static float batteryPercentF(float v) {
  static const float V[] = {3.30f, 3.45f, 3.60f, 3.70f, 3.78f, 3.87f, 3.97f, 4.08f, 4.20f};
  static const float P[] = {0,     5,     15,    30,    45,    60,    75,    90,    100};
  if (v <= V[0]) return 0;
  for (int i = 1; i < 9; i++)
    if (v <= V[i]) return P[i - 1] + (P[i] - P[i - 1]) * (v - V[i - 1]) / (V[i] - V[i - 1]);
  return 100;
}

static int batteryPercent(float v) { return (int)(batteryPercentF(v) + 0.5f); }

static void updateTimeEstimate() {
  float pct = batteryPercentF(batteryRestVolts());
  float hl = -1, hf = -1;
  if (batteryPresent() && !charging() && pw.iAvg > 0.05f)
    hl = BAT_MAH * pct / 100.0f / 1000.0f / pw.iAvg;
  if (charging() && pw.iAvg < -0.05f)
    hf = BAT_MAH * (100.0f - pct) / 100.0f / 1000.0f / -pw.iAvg;
  pw.hLeft = (hl < 0) ? -1 : (pw.hLeft < 0 ? hl : pw.hLeft + 0.005f * (hl - pw.hLeft));
  pw.hFull = (hf < 0) ? -1 : (pw.hFull < 0 ? hf : pw.hFull + 0.005f * (hf - pw.hFull));
}

static float hoursLeft()   { return pw.hLeft; }
static float hoursToFull() { return pw.hFull; }

static void fmtHours(float h, char* out, size_t n, bool shortForm) {
  if (h < 0 || h > 99) { snprintf(out, n, shortForm ? "" : "--"); return; }
  int total = ((int)(h * 60.0f + 2.5f) / 5) * 5;
  int hh = total / 60;
  int mm = total % 60;
  if (shortForm) snprintf(out, n, "%d:%02d", hh, mm);
  else           snprintf(out, n, "%d год %02d хв", hh, mm);
}

// button
static bool     btnStable = HIGH, btnRaw = HIGH, btnLongFired = false;
static uint32_t btnChangeMs = 0, btnPressMs = 0;

static void buttonInit() {
  pinMode(BTN_PIN, INPUT_PULLUP);
  delay(5);
  btnStable = btnRaw = digitalRead(BTN_PIN);
  btnLongFired = (btnStable == LOW);
}

static BtnEvent readButton() {
  uint32_t now = millis();
  bool raw = digitalRead(BTN_PIN);
  if (raw != btnRaw) { btnRaw = raw; btnChangeMs = now; }
  if (now - btnChangeMs > DEBOUNCE_MS && raw != btnStable) {
    btnStable = raw;
    if (btnStable == LOW) { btnPressMs = now; btnLongFired = false; }
    else if (!btnLongFired) return BTN_SHORT;
  }
  if (btnStable == LOW && !btnLongFired && now - btnPressMs >= LONG_PRESS_MS) {
    btnLongFired = true;
    return BTN_LONG;
  }
  return BTN_NONE;
}

// menu
enum Screen { SCR_RADAR, SCR_MENU, SCR_POWER };
static Screen   screen = SCR_RADAR;
static uint8_t  menuIdx = 0;
static uint32_t menuOpenedMs = 0;

enum MenuItem { MI_RADAR, MI_POWER, MI_RANGE, MI_MODE, MI_RAW, MI_CONTRAST, MI_SLEEP, MI_COUNT };

static void menuLabel(uint8_t i, char* out, size_t n) {
  switch (i) {
    case MI_RADAR:    snprintf(out, n, "Радар"); break;
    case MI_POWER:    snprintf(out, n, "Живлення"); break;
    case MI_RANGE:    snprintf(out, n, "Дальність: %.1f м", RANGES_MM[rangeIdx] / 1000.0f); break;
    case MI_MODE:     snprintf(out, n, "Цілі: %s", singleMode ? "одна" : "до трьох"); break;
    case MI_RAW:      snprintf(out, n, "Сирі точки: %s", showRaw ? "так" : "ні"); break;
    case MI_CONTRAST: snprintf(out, n, "Яскравість: %s", CONTRAST_NAME[contrastIdx]); break;
    case MI_SLEEP:    snprintf(out, n, "Сон"); break;
  }
}

// battery icon
static void drawBatteryIcon(int x, int y) {
  u8g2.drawFrame(x, y, 12, 7);
  u8g2.drawBox(x + 12, y + 2, 2, 3);
  if (!batteryPresent()) {
    u8g2.drawLine(x + 2, y + 1, x + 9, y + 5);
    u8g2.drawLine(x + 2, y + 5, x + 9, y + 1);
    return;
  }
  int w = (batteryPercent(batteryRestVolts()) * 10 + 50) / 100;
  if (w > 0) u8g2.drawBox(x + 1, y + 1, w, 5);
  if (charging()) {
    u8g2.drawLine(x - 4, y, x - 6, y + 3);
    u8g2.drawLine(x - 6, y + 3, x - 3, y + 3);
    u8g2.drawLine(x - 3, y + 3, x - 5, y + 6);
  }
}

// radar screen
static void drawRadar() {
  const float maxRange = RANGES_MM[rangeIdx];
  const float pxPerMm  = 58.0f / maxRange;

  for (int k = 1; k <= 3; k++) {
    int rad = (int)(58.0f * k / 3.0f);
    u8g2.drawCircle(ORIGIN_X, ORIGIN_Y, rad, U8G2_DRAW_UPPER_LEFT | U8G2_DRAW_UPPER_RIGHT);
  }

  const float fov = 60.0f * DEG_TO_RAD;
  const int   len = 58;
  u8g2.drawLine(ORIGIN_X, ORIGIN_Y, ORIGIN_X - (int)(sinf(fov) * len), ORIGIN_Y - (int)(cosf(fov) * len));
  u8g2.drawLine(ORIGIN_X, ORIGIN_Y, ORIGIN_X + (int)(sinf(fov) * len), ORIGIN_Y - (int)(cosf(fov) * len));

  if (showRaw && millis() - lastFrameMs < 500) {
    for (int i = 0; i < rawN; i++) {
      int px = ORIGIN_X + (int)(rawPts[i].x * pxPerMm);
      int py = ORIGIN_Y - (int)(rawPts[i].y * pxPerMm);
      if (px < 2 || px > 125 || py < 9 || py > 63) continue;
      u8g2.drawLine(px - 1, py - 1, px + 1, py + 1);
      u8g2.drawLine(px - 1, py + 1, px + 1, py - 1);
    }
  }

  int count = 0;
  float nearestD = -1;
  for (int t = 0; t < MAX_TRACKS; t++) {
    if (!trackShown(t)) continue;
    const Track& tr = tracks[t];
    count++;
    float d = hypotf(tr.x, tr.y);
    if (nearestD < 0 || d < nearestD) nearestD = d;
    int px = ORIGIN_X + (int)(tr.x * pxPerMm);
    int py = ORIGIN_Y - (int)(tr.y * pxPerMm);
    if (px < 2 || px > 125 || py < 9 || py > 63) continue;
    u8g2.drawDisc(px, py, 2);
    if (hypotf(tr.vx, tr.vy) > 150.0f) {
      int qx = px + (int)(tr.vx * 0.6f * pxPerMm);
      int qy = py - (int)(tr.vy * 0.6f * pxPerMm);
      u8g2.drawLine(px, py, qx, qy);
    }
  }

  u8g2.setFont(u8g2_font_5x7_tr);
  char line[24];
  const char* plus = (radarSaturated() && count >= 3) ? "+" : "";
  if (nearestD >= 0) snprintf(line, sizeof(line), "N:%d%s %.1fm", count, plus, nearestD / 1000.0f);
  else               snprintf(line, sizeof(line), "N:%d", count);
  u8g2.drawStr(0, 7, line);
  fmtHours(hoursLeft(), line, sizeof(line), true);
  u8g2.drawStr(105 - 5 * (int)strlen(line), 7, line);
  drawBatteryIcon(114, 0);

  snprintf(line, sizeof(line), "%.1f", maxRange / 1000.0f);
  u8g2.drawStr(0, 63, line);

  if (millis() - lastFrameMs > 2000) {
    u8g2.setFont(u8g2_font_5x8_t_cyrillic);
    const char* msg = "немає даних радара";
    int w = u8g2.getUTF8Width(msg);
    u8g2.setDrawColor(0);
    u8g2.drawBox(64 - w / 2 - 2, 28, w + 4, 11);
    u8g2.setDrawColor(1);
    u8g2.drawUTF8(64 - w / 2, 37, msg);
  }
}

// menu screen
static void drawTitle(const char* s) {
  u8g2.drawBox(0, 0, 128, 12);
  u8g2.setDrawColor(0);
  u8g2.setFont(u8g2_font_6x12_t_cyrillic);
  u8g2.drawUTF8(3, 10, s);
  u8g2.setDrawColor(1);
}

static void drawMenu() {
  drawTitle("Меню");
  u8g2.setFont(u8g2_font_6x12_t_cyrillic);
  const int rows = 4;
  int first = menuIdx >= rows ? menuIdx - rows + 1 : 0;
  char buf[32];
  for (int r = 0; r < rows && first + r < MI_COUNT; r++) {
    uint8_t i = first + r;
    int y = 14 + r * 12;
    menuLabel(i, buf, sizeof(buf));
    if (i == menuIdx) {
      u8g2.drawBox(0, y, 128, 12);
      u8g2.setDrawColor(0);
      u8g2.drawUTF8(3, y + 10, buf);
      u8g2.setDrawColor(1);
    } else {
      u8g2.drawUTF8(3, y + 10, buf);
    }
  }
}

// power screen
static void drawPower() {
  drawTitle("Живлення");
  u8g2.setFont(u8g2_font_5x8_t_cyrillic);
  char buf[40], t[20];
  if (!pw.ok) {
    u8g2.drawUTF8(3, 30, "INA3221 не знайдено");
    u8g2.drawUTF8(3, 42, "перевірте SDA/SCL");
    return;
  }
  if (batteryPresent()) {
    snprintf(buf, sizeof(buf), "АКБ %.2f В  %d%%", batteryRestVolts(), batteryPercent(batteryRestVolts()));
    u8g2.drawUTF8(3, 22, buf);
    if (charging()) {
      snprintf(buf, sizeof(buf), "Заряд %.2f А", -pw.iBat);
      u8g2.drawUTF8(3, 32, buf);
      fmtHours(hoursToFull(), t, sizeof(t), false);
      snprintf(buf, sizeof(buf), "До повного ~%s", t);
    } else {
      snprintf(buf, sizeof(buf), "Розряд %.2f А", pw.iBat > 0 ? pw.iBat : 0.0f);
      u8g2.drawUTF8(3, 32, buf);
      fmtHours(hoursLeft(), t, sizeof(t), false);
      snprintf(buf, sizeof(buf), "Залишилось ~%s", t);
    }
    u8g2.drawUTF8(3, 42, buf);
  } else {
    u8g2.drawUTF8(3, 22, "АКБ не підключений");
  }
  snprintf(buf, sizeof(buf), "5В: %.2f В  %.2f А", pw.v5, pw.i5 > 0 ? pw.i5 : 0.0f);
  u8g2.drawUTF8(3, 52, buf);

  float pIn  = pw.vBat * pw.iBat;
  float pOut = pw.v5 * pw.i5;
  if (batteryPresent() && pw.iBat > 0.02f && pOut > 0.0f) {
    float eff = 100.0f * pOut / pIn;
    if (eff > 100.0f) eff = 100.0f;
    snprintf(buf, sizeof(buf), "ККД %.0f%%  %.2f Вт", eff, pOut);
  } else {
    snprintf(buf, sizeof(buf), "ККД: немає розряду");
  }
  u8g2.drawUTF8(3, 62, buf);
}

// sleep
static void goToSleep() {
  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_6x12_t_cyrillic);
  u8g2.drawUTF8(40, 28, "Сон...");
  u8g2.drawUTF8(4, 46, "натисніть кнопку");
  u8g2.sendBuffer();
  Serial.println("Going to deep sleep");

  while (digitalRead(BTN_PIN) == LOW) delay(10);
  delay(800);

  u8g2.setPowerSave(1);
  inaSleep();
  Serial.flush();

  rtc_gpio_pullup_en(BTN_GPIO);
  rtc_gpio_pulldown_dis(BTN_GPIO);
  esp_sleep_enable_ext0_wakeup(BTN_GPIO, 0);
  esp_deep_sleep_start();
}

// setup
void setup() {
  Serial.begin(115200);
  Serial2.setRxBufferSize(2048);
  Serial2.begin(RADAR_BAUD, SERIAL_8N1, RADAR_RX, RADAR_TX);

  if (esp_sleep_get_wakeup_cause() == ESP_SLEEP_WAKEUP_EXT0) {
    rtc_gpio_deinit(BTN_GPIO);
    Serial.println("Woke up by button");
  }
  buttonInit();

  prefs.begin("radar", false);
  rangeIdx    = prefs.getUChar("range", 0) % 3;
  contrastIdx = prefs.getUChar("contrast", 0) % 3;
  singleMode  = prefs.getBool("single", false);
  showRaw     = prefs.getBool("raw", false);

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);
  u8g2.begin();
  u8g2.setBusClock(400000);
  u8g2.setContrast(CONTRAST[contrastIdx]);

  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_6x12_t_cyrillic);
  u8g2.drawUTF8(22, 28, "Радар LD2450");
  u8g2.drawUTF8(28, 44, "запуск...");
  u8g2.sendBuffer();

  inaBegin();
  readPower();
  delay(800);
  radarSetSingle(singleMode);
  Serial.println("Radar started. Waiting for frames...");
}

// main loop
void loop() {
  readRadar();
  uint32_t now = millis();

  if (now - lastFrameMs > 1000) trackerReset();

  static uint32_t lastPowerMs = 0;
  if (now - lastPowerMs > 250) { lastPowerMs = now; readPower(); updateTimeEstimate(); }

  BtnEvent ev = readButton();
  if (ev != BTN_NONE) {
    switch (screen) {
      case SCR_RADAR:
        if (ev == BTN_SHORT) { screen = SCR_MENU; menuIdx = 0; menuOpenedMs = now; }
        else goToSleep();
        break;
      case SCR_MENU:
        menuOpenedMs = now;
        if (ev == BTN_SHORT) {
          menuIdx = (menuIdx + 1) % MI_COUNT;
        } else {
          switch (menuIdx) {
            case MI_RADAR:    screen = SCR_RADAR; break;
            case MI_POWER:    screen = SCR_POWER; break;
            case MI_RANGE:    rangeIdx = (rangeIdx + 1) % 3; saveSettings(); break;
            case MI_MODE:     singleMode = !singleMode; radarSetSingle(singleMode); saveSettings(); break;
            case MI_RAW:      showRaw = !showRaw; saveSettings(); break;
            case MI_CONTRAST: contrastIdx = (contrastIdx + 1) % 3; u8g2.setContrast(CONTRAST[contrastIdx]); saveSettings(); break;
            case MI_SLEEP:    goToSleep(); break;
          }
        }
        break;
      case SCR_POWER:
        if (ev == BTN_SHORT) { screen = SCR_MENU; menuOpenedMs = now; }
        else screen = SCR_RADAR;
        break;
    }
  }
  if (screen == SCR_MENU && now - menuOpenedMs > MENU_TIMEOUT) screen = SCR_RADAR;

  static uint32_t lastPrintMs = 0;
  if (now - lastPrintMs > 1000) {
    lastPrintMs = now;
    for (int t = 0; t < MAX_TRACKS; t++)
      if (trackShown(t))
        Serial.printf("T%d x=%.0f mm  y=%.0f mm  v=%d cm/s\n", t + 1, tracks[t].x, tracks[t].y, tracks[t].speed);
    if (pw.ok)
      Serial.printf("BAT %.2f V %.3f A | 5V %.2f V %.3f A\n", pw.vBat, pw.iBat, pw.v5, pw.i5);
  }

  static uint32_t lastDraw = 0;
  if (now - lastDraw > 40) {
    lastDraw = now;
    u8g2.clearBuffer();
    if (screen == SCR_RADAR)      drawRadar();
    else if (screen == SCR_MENU)  drawMenu();
    else                          drawPower();
    u8g2.sendBuffer();
  }
}
