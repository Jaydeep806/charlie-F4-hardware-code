#include <Arduino.h>
#include <Wire.h>
#include <TFT_eSPI.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include <Preferences.h>

#define PROJECT_NAME   "charlie_F4"
#define BUILT_BY_1     "Jaydeep Kumar, Jay Srivastav"
#define BUILT_BY_2     "Ankur Mishra, Abhiraj Kumar"
#define SPLASH_MS      2800

#define BATTERY_PIN  3
#define POT_PIN      11

#define CHARGER_SENSE_PIN  -1

#define LCD_D0    4
#define LCD_D1    5
#define LCD_D2   12
#define LCD_D3   13
#define LCD_D4   14
#define LCD_D5   15
#define LCD_D6   16
#define LCD_D7   17

#define LCD_CS    1
#define LCD_DC    2
#define LCD_WR   18
#define LCD_RD   21
#define LCD_RST  48

#define BUZZER_PIN  47
#define BUTTON_PIN  10

#define MPU_SDA      8
#define MPU_SCL      9

#define MPU_SMPLRT_DIV   0x19
#define MPU_CONFIG       0x1A
#define MPU_GYRO_CONFIG  0x1B
#define MPU_ACCEL_CONFIG 0x1C
#define MPU_ACCEL_XOUT   0x3B
#define MPU_PWR_MGMT_1   0x6B
#define MPU_WHO_AM_I     0x75

#define SERVICE_UUID    "4fafc201-1fb5-459e-8fcc-c5c9c331914b"
#define NAV_CHAR_UUID   "beb5483e-36e1-4688-b7f5-ea07361b26a8"
#define TELEM_CHAR_UUID "1c95d5e3-d8f7-413a-bf3d-7a2e5d7be87e"

const float BATT_DIVIDER_RATIO = 4.33f;
const float BATT_DISCONNECTED_V = 0.2f;
const float BATT_MIN_V = 0.0f;
const float BATT_MAX_V = 12.0f;

const float CHG_RISE_V = 0.15f;
const float CHG_FALL_MARGIN_V = 0.05f;
const unsigned long CHG_ANIM_MS = 250;

const float CRASH_LEAN_DEG = 55.0f;
const float CRASH_G_THRESHOLD = 2.8f;
const int   CRASH_CONFIRM_SAMPLES = 5;

const float FWD_REF[3] = {1.0f, 0.0f, 0.0f};

const float G = 9.80665f;
const float MAHONY_KP = 1.0f;
const float MAHONY_KI = 0.002f;
const float PHONE_SPEED_GAIN = 0.6f;
const unsigned long PHONE_SPEED_TIMEOUT_MS = 3000;
const unsigned long LONG_PRESS_MS = 700;

const int BIKE_DIAL_CX = 240;
const int BIKE_DIAL_CY = 144;
const int BIKE_DIAL_R = 96;
const int MAP_BOX_X = 10;
const int MAP_BOX_Y = 34;
const int MAP_BOX_W = 460;
const int MAP_BOX_H = 224;
const int ROUTE_CANVAS_X = 18;
const int ROUTE_CANVAS_Y = 44;
const int ROUTE_CANVAS_W = 226;
const int ROUTE_CANVAS_H = 204;
const int MAX_ROUTE_PTS = 24;

struct Theme {
  const char *name;
  uint16_t primary;
  uint16_t dim;
  uint16_t ring;
  uint16_t panel;
  uint16_t track;
  uint16_t grid;
  uint16_t secondary;
  uint16_t needle;
  uint16_t needleDim;
  uint16_t accent;
};

#define RGB565(r, g, b) ((((r) & 0xF8) << 8) | (((g) & 0xFC) << 3) | ((b) >> 3))

const Theme THEMES[] = {
  { "CITY",  RGB565(0,255,255),   RGB565(0,130,130),   RGB565(0,240,255),   RGB565(8,16,16),    RGB565(8,16,24),    RGB565(16,20,20),   RGB565(0,255,0),     RGB565(255,0,0),      RGB565(96,0,0),       RGB565(255,255,0)  },
  { "SPORT", RGB565(255,60,40),   RGB565(130,25,15),   RGB565(255,120,60),  RGB565(24,8,8),     RGB565(32,8,8),     RGB565(28,12,12),   RGB565(255,170,0),   RGB565(255,255,255),  RGB565(110,110,110),  RGB565(255,200,0)  },
  { "ECO",   RGB565(80,255,120),  RGB565(30,120,50),   RGB565(140,255,170), RGB565(8,22,12),    RGB565(8,24,12),    RGB565(14,24,16),   RGB565(180,255,60),  RGB565(255,220,0),    RGB565(110,90,0),     RGB565(180,255,60) },
  { "NIGHT", RGB565(255,170,40),  RGB565(110,70,10),   RGB565(200,130,30),  RGB565(20,12,4),    RGB565(24,14,4),    RGB565(22,14,6),    RGB565(200,120,30),  RGB565(255,90,20),    RGB565(100,35,8),     RGB565(255,190,80) },
};
const int THEME_COUNT = sizeof(THEMES) / sizeof(THEMES[0]);

uint8_t themeIdx = 0;
const Theme *T = &THEMES[0];
Preferences prefs;
volatile int pendingTheme = -1;

TFT_eSPI tft = TFT_eSPI();
BLECharacteristic *pTelemChar = nullptr;

uint8_t mpuAddr = 0;
bool bleConnected = false;
bool mpuReady = false;
volatile bool crashAlert = false;
volatile bool staticUiDrawn = false;
bool navDirty = true;
bool prevBlinkState = false;
uint8_t uiMode = 0;

String navDir = "READY";
String navDist = "--";
String navStreet = "Connect Phone";

int routeX[MAX_ROUTE_PTS];
int routeY[MAX_ROUTE_PTS];
int routeCount = 0;

volatile int currentSpeed = 0;
float displaySpeed = 0.0f;
int prevSpeed = -1;

volatile bool bleSpeedActive = false;
volatile bool newPhoneSpeed = false;
volatile float phoneSpeedMps = 0.0f;
volatile unsigned long phoneSpeedMs = 0;

float q0 = 1, q1 = 0, q2 = 0, q3 = 0;
float gyroBias[3] = {0, 0, 0};
float accelBias[3] = {0, 0, 0};
float fwdVec[3] = {1, 0, 0};
float eInt[3] = {0, 0, 0};
float vFwd = 0.0f;
float aFwdPrev = 0.0f;
int restCount = 0;
int crashCount = 0;
int imuFailCount = 0;

#define DEBUG_IMU 1
const int   STILL_WIN = 40;
const int   STILL_HOLD_SAMPLES = 10;
const float STILL_ACC_STD_G = 0.020f;
const float STILL_GYRO_RAD  = 0.04f;
const float STILL_DEV_G     = 0.04f;
float winA[STILL_WIN][3];
float winW[STILL_WIN];
int winIdx = 0, winFill = 0;
float stillStd = 0, stillGyro = 0, stillDev = 0;
volatile float leanAngle = 0.0f;
volatile float gForce = 1.0f;
int prevLeanInt = 999;

float batteryVolts = 0.0f;
bool batteryConnected = false;
int batteryPct = 0;
float smoothBatteryPct = 0.0f;
float animBattPct = 0.0f;
int prevBatteryPct = -1;
float prevBatteryVolts = -1.0f;
int fuelPct = 0;
float animFuelPct = 0.0f;
int prevFuelPct = -1;

bool charging = false;
bool prevCharging = false;
bool chargingByVolt = false;
bool chargerInit = false;
float vFast = 0.0f, vSlow = 0.0f, vBase = 0.0f;
int chgFrame = 0;
unsigned long lastChgAnimMs = 0;
volatile bool pendingSplash = false;

unsigned long lastSensorMs = 0;
unsigned long lastUiMs = 0;
unsigned long lastBleMs = 0;
volatile unsigned long buzzerOffMs = 0;

void applyTheme(uint8_t idx, bool save = true) {
  themeIdx = idx % THEME_COUNT;
  T = &THEMES[themeIdx];
  staticUiDrawn = false;
  if (save) {
    prefs.begin("cluster", false);
    prefs.putUChar("theme", themeIdx);
    prefs.end();
  }
}

void showThemeToast() {
  tft.fillRoundRect(170, 120, 140, 40, 8, T->panel);
  tft.drawRoundRect(170, 120, 140, 40, 8, T->primary);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(T->primary, T->panel);
  tft.drawString(T->name, 240, 140, 4);
  delay(450);
}

void triggerBeep(unsigned long durationMs) {
  digitalWrite(BUZZER_PIN, HIGH);
  buzzerOffMs = millis() + durationMs;
}

String getBatteryLevelText(bool connected, int pct) {
  if (!connected) return "NO BATT";
  if (pct <= 15) return "LOW";
  if (pct <= 50) return "MED";
  if (pct <= 85) return "HIGH";
  return "FULL";
}

String getFuelLevelText(int pct) {
  if (pct <= 15) return "LOW";
  if (pct <= 50) return "MED";
  if (pct <= 85) return "HIGH";
  return "FULL";
}

void drawLightningBolt(int cx, int cy, int s, uint16_t col) {
  tft.fillTriangle(cx + s / 3, cy - s, cx - s / 2, cy + s / 6, cx + s / 12, cy + s / 6, col);
  tft.fillTriangle(cx - s / 3, cy + s, cx + s / 2, cy - s / 6, cx - s / 12, cy - s / 6, col);
}

void showSplash(unsigned long durationMs) {
  tft.fillScreen(TFT_BLACK);

  tft.drawRoundRect(8, 8, 464, 304, 14, T->dim);
  tft.drawRoundRect(12, 12, 456, 296, 12, T->primary);

  tft.setTextDatum(MC_DATUM);
  tft.setTextSize(2);
  tft.setTextColor(T->primary, TFT_BLACK);
  tft.drawString(PROJECT_NAME, 240, 100, 4);
  tft.setTextSize(1);

  tft.drawFastHLine(90, 145, 300, T->dim);

  tft.setTextColor(T->accent, TFT_BLACK);
  tft.drawString("Built by", 240, 175, 2);
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.drawString(BUILT_BY_1, 240, 205, 2);
  tft.drawString(BUILT_BY_2, 240, 228, 2);

  const int bx = 100, by = 268, bw = 280, bh = 12;
  tft.drawRoundRect(bx - 2, by - 2, bw + 4, bh + 4, 4, T->dim);
  unsigned long start = millis();
  while (true) {
    unsigned long el = millis() - start;
    if (el >= durationMs) break;
    int w = (int)((bw * el) / durationMs);
    tft.fillRect(bx, by, w, bh, T->primary);
    delay(20);
  }
  tft.fillRect(bx, by, bw, bh, T->primary);
  delay(150);
}

void mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(mpuAddr);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

bool probeAndWakeMpu(uint8_t addr) {
  Wire.beginTransmission(addr);
  if (Wire.endTransmission() != 0) return false;
  Wire.beginTransmission(addr);
  Wire.write(MPU_WHO_AM_I);
  if (Wire.endTransmission(false) != 0) return false;
  Wire.requestFrom(addr, (uint8_t)1);
  if (!Wire.available()) return false;
  Wire.read();
  Wire.beginTransmission(addr);
  Wire.write(MPU_PWR_MGMT_1);
  Wire.write(0x01);
  if (Wire.endTransmission() != 0) return false;
  return true;
}

void mpuConfigure() {
  mpuWrite(MPU_SMPLRT_DIV, 0);
  mpuWrite(MPU_CONFIG, 0x03);
  mpuWrite(MPU_GYRO_CONFIG, 0x08);
  mpuWrite(MPU_ACCEL_CONFIG, 0x08);
}

bool readIMU(float a[3], float w[3]) {
  if (mpuAddr == 0) return false;
  Wire.beginTransmission(mpuAddr);
  Wire.write(MPU_ACCEL_XOUT);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(mpuAddr, (uint8_t)14) != 14) return false;
  int16_t r[7];
  for (int i = 0; i < 7; i++) {
    int hi = Wire.read();
    int lo = Wire.read();
    r[i] = (int16_t)((hi << 8) | lo);
  }
  a[0] = r[0] / 8192.0f;
  a[1] = r[1] / 8192.0f;
  a[2] = r[2] / 8192.0f;
  const float d2r = 0.0174532925f / 65.5f;
  w[0] = r[4] * d2r - gyroBias[0];
  w[1] = r[5] * d2r - gyroBias[1];
  w[2] = r[6] * d2r - gyroBias[2];
  return true;
}

void calibrateIMU() {
  float sa[3] = {0, 0, 0}, sw[3] = {0, 0, 0};
  int n = 0;
  gyroBias[0] = gyroBias[1] = gyroBias[2] = 0;
  for (int i = 0; i < 400; i++) {
    float a[3], w[3];
    if (readIMU(a, w)) {
      for (int k = 0; k < 3; k++) { sa[k] += a[k]; sw[k] += w[k]; }
      n++;
    }
    delay(3);
  }
  if (n < 100) { mpuReady = false; return; }
  for (int k = 0; k < 3; k++) { gyroBias[k] = sw[k] / n; sa[k] /= n; }

  float norm = sqrtf(sa[0]*sa[0] + sa[1]*sa[1] + sa[2]*sa[2]);
  float down[3] = { sa[0]/norm, sa[1]/norm, sa[2]/norm };
  for (int k = 0; k < 3; k++) accelBias[k] = sa[k] - down[k];

  float dot = FWD_REF[0]*down[0] + FWD_REF[1]*down[1] + FWD_REF[2]*down[2];
  float f[3] = { FWD_REF[0]-dot*down[0], FWD_REF[1]-dot*down[1], FWD_REF[2]-dot*down[2] };
  float fn = sqrtf(f[0]*f[0] + f[1]*f[1] + f[2]*f[2]);
  if (fn < 0.01f) { f[0] = 1; f[1] = 0; f[2] = 0; fn = 1; }
  for (int k = 0; k < 3; k++) fwdVec[k] = f[k] / fn;

  float roll  = atan2f(down[1], down[2]);
  float pitch = atan2f(-down[0], sqrtf(down[1]*down[1] + down[2]*down[2]));
  float cr = cosf(roll/2), sr = sinf(roll/2), cp = cosf(pitch/2), sp = sinf(pitch/2);
  q0 = cr*cp; q1 = sr*cp; q2 = cr*sp; q3 = -sr*sp;

  eInt[0] = eInt[1] = eInt[2] = 0;
  vFwd = 0; aFwdPrev = 0; restCount = 0; crashCount = 0;
  winFill = 0; winIdx = 0;
}

void mahonyUpdate(const float a[3], const float w[3], float dt) {
  float an = sqrtf(a[0]*a[0] + a[1]*a[1] + a[2]*a[2]);
  float vx = 2*(q1*q3 - q0*q2);
  float vy = 2*(q0*q1 + q2*q3);
  float vz = q0*q0 - q1*q1 - q2*q2 + q3*q3;
  float linG = sqrtf((a[0]-vx)*(a[0]-vx) + (a[1]-vy)*(a[1]-vy) + (a[2]-vz)*(a[2]-vz));
  float trust = constrain(1.0f - fabsf(an - 1.0f) * 4.0f, 0.0f, 1.0f)
              * constrain(1.0f - linG * 8.0f, 0.0f, 1.0f);

  float gx = w[0], gy = w[1], gz = w[2];
  if (trust > 0.0f && an > 0.01f) {
    float ax = a[0]/an, ay = a[1]/an, az = a[2]/an;
    float ex = (ay*vz - az*vy) * trust;
    float ey = (az*vx - ax*vz) * trust;
    float ez = (ax*vy - ay*vx) * trust;
    eInt[0] += ex * MAHONY_KI * dt;
    eInt[1] += ey * MAHONY_KI * dt;
    eInt[2] += ez * MAHONY_KI * dt;
    gx += MAHONY_KP*ex + eInt[0];
    gy += MAHONY_KP*ey + eInt[1];
    gz += MAHONY_KP*ez + eInt[2];
  }
  gx *= 0.5f*dt; gy *= 0.5f*dt; gz *= 0.5f*dt;
  float qa = q0, qb = q1, qc = q2;
  q0 += (-qb*gx - qc*gy - q3*gz);
  q1 += ( qa*gx + qc*gz - q3*gy);
  q2 += ( qa*gy - qb*gz + q3*gx);
  q3 += ( qa*gz + qb*gy - qc*gx);
  float n = 1.0f / sqrtf(q0*q0 + q1*q1 + q2*q2 + q3*q3);
  q0 *= n; q1 *= n; q2 *= n; q3 *= n;
}

void pushStillWindow(const float a[3], float wMag) {
  winA[winIdx][0] = a[0]; winA[winIdx][1] = a[1]; winA[winIdx][2] = a[2];
  winW[winIdx] = wMag;
  winIdx = (winIdx + 1) % STILL_WIN;
  if (winFill < STILL_WIN) winFill++;
}

bool isStationary(const float gv[3]) {
  if (winFill < STILL_WIN) return false;
  float m[3] = {0, 0, 0}, mw = 0;
  for (int i = 0; i < STILL_WIN; i++) {
    m[0] += winA[i][0]; m[1] += winA[i][1]; m[2] += winA[i][2]; mw += winW[i];
  }
  for (int k = 0; k < 3; k++) m[k] /= STILL_WIN;
  mw /= STILL_WIN;
  float var = 0;
  for (int i = 0; i < STILL_WIN; i++) {
    for (int k = 0; k < 3; k++) { float d = winA[i][k] - m[k]; var += d * d; }
  }
  stillStd  = sqrtf(var / STILL_WIN);
  stillGyro = mw;
  stillDev  = sqrtf((m[0]-gv[0])*(m[0]-gv[0]) + (m[1]-gv[1])*(m[1]-gv[1]) + (m[2]-gv[2])*(m[2]-gv[2]));
  return (stillStd < STILL_ACC_STD_G) && (stillGyro < STILL_GYRO_RAD) && (stillDev < STILL_DEV_G);
}

void updateSpeed(float dt) {
  float a[3], w[3];
  if (!readIMU(a, w)) {
    if (++imuFailCount > 50) mpuReady = false;
    return;
  }
  imuFailCount = 0;

  mahonyUpdate(a, w, dt);

  float gv[3] = {
    2*(q1*q3 - q0*q2),
    2*(q0*q1 + q2*q3),
    q0*q0 - q1*q1 - q2*q2 + q3*q3
  };

  leanAngle = atan2f(gv[1], gv[2]) * 180.0f / PI;
  float aMag = sqrtf(a[0]*a[0] + a[1]*a[1] + a[2]*a[2]);
  gForce = aMag;

  float lin[3];
  for (int k = 0; k < 3; k++) lin[k] = (a[k] - gv[k] - accelBias[k]) * G;

  float aFwd = lin[0]*fwdVec[0] + lin[1]*fwdVec[1] + lin[2]*fwdVec[2];

  bool phoneFresh = bleSpeedActive && (millis() - phoneSpeedMs < PHONE_SPEED_TIMEOUT_MS);

  float wMag = sqrtf(w[0]*w[0] + w[1]*w[1] + w[2]*w[2]);
  pushStillWindow(a, wMag);
  bool still;
  if (phoneFresh) still = (phoneSpeedMps < 0.5f) && (wMag < 0.08f);
  else            still = isStationary(gv);
  restCount = still ? restCount + 1 : 0;
  float aFwdRaw = aFwd;

  if (restCount > STILL_HOLD_SAMPLES) {
    vFwd = 0; aFwdPrev = 0;
    for (int k = 0; k < 3; k++) {
      gyroBias[k]  += 0.002f * w[k];
      accelBias[k] += 0.01f * ((a[k] - gv[k]) - accelBias[k]);
    }
  } else {
    if (fabsf(aFwd) < 0.10f) aFwd = 0;
    vFwd += 0.5f * (aFwdPrev + aFwd) * dt;
    aFwdPrev = aFwd;
  }

#if DEBUG_IMU
  static int dbgCnt = 0;
  if (++dbgCnt >= 25) {
    dbgCnt = 0;
    Serial.printf("aFwd=%6.2f m/s2  std=%.4f g  dev=%.3f g  gyro=%.3f rad/s  still=%d  v=%5.1f km/h\n",
                  aFwdRaw, stillStd, stillDev, stillGyro, still ? 1 : 0, vFwd * 3.6f);
  }
#endif

  if (newPhoneSpeed) {
    newPhoneSpeed = false;
    vFwd += PHONE_SPEED_GAIN * (phoneSpeedMps - vFwd);
  }

  vFwd = constrain(vFwd, 0.0f, 38.88f);
  currentSpeed = constrain((int)roundf(vFwd * 3.6f), 0, 140);

  if (fabsf(leanAngle) > CRASH_LEAN_DEG || aMag > CRASH_G_THRESHOLD) crashCount++;
  else crashCount = 0;
  if (crashCount >= CRASH_CONFIRM_SAMPLES && !crashAlert) {
    crashAlert = true;
    staticUiDrawn = false;
    triggerBeep(400);
  }
}

void imuTask(void *param) {
  TickType_t last = xTaskGetTickCount();
  unsigned long prevUs = micros();
  for (;;) {
    vTaskDelayUntil(&last, pdMS_TO_TICKS(8));
    unsigned long nowUs = micros();
    float dt = (nowUs - prevUs) / 1e6f;
    prevUs = nowUs;
    if (dt <= 0.0f || dt > 0.1f) dt = 0.008f;
    if (mpuReady) updateSpeed(dt);
  }
}

void parseRoutePoints(const String &pointsStr) {
  routeCount = 0;
  int startIdx = 0;
  while (startIdx < (int)pointsStr.length() && routeCount < MAX_ROUTE_PTS) {
    int semiIdx = pointsStr.indexOf(';', startIdx);
    String pair = (semiIdx >= 0) ? pointsStr.substring(startIdx, semiIdx) : pointsStr.substring(startIdx);
    int commaIdx = pair.indexOf(',');
    if (commaIdx > 0) {
      int px = pair.substring(0, commaIdx).toInt();
      int py = pair.substring(commaIdx + 1).toInt();
      routeX[routeCount] = constrain(px, ROUTE_CANVAS_X + 6, ROUTE_CANVAS_X + ROUTE_CANVAS_W - 6);
      routeY[routeCount] = constrain(py, ROUTE_CANVAS_Y + 6, ROUTE_CANVAS_Y + ROUTE_CANVAS_H - 6);
      routeCount++;
    }
    if (semiIdx < 0) break;
    startIdx = semiIdx + 1;
  }
}

void applyNavFields(const String &dirStr, const String &distStr, const String &streetStr, bool hasSpeed, const String &spdStr) {
  navDir = dirStr;
  navDir.trim();
  navDir.toUpperCase();
  navDist = distStr;
  navDist.trim();
  navStreet = streetStr;
  navStreet.trim();
  if (hasSpeed && spdStr.length() > 0) {
    int kmh = constrain(spdStr.toInt(), 0, 140);
    phoneSpeedMps = kmh / 3.6f;
    phoneSpeedMs = millis();
    bleSpeedActive = true;
    newPhoneSpeed = true;
  }
}

void parseNavigationPayload(const String &payload) {
  if (payload.startsWith("THEME|")) {
    pendingTheme = payload.substring(6).toInt();
    return;
  }

  if (payload.startsWith("MAP|")) {
    int p1 = payload.indexOf('|', 4);
    int p2 = (p1 > 0) ? payload.indexOf('|', p1 + 1) : -1;
    int p3 = (p2 > 0) ? payload.indexOf('|', p2 + 1) : -1;
    int p4 = (p3 > 0) ? payload.indexOf('|', p3 + 1) : -1;
    if (p1 > 4 && p2 > p1 && p3 > p2) {
      parseRoutePoints(payload.substring(4, p1));
      String dirStr = payload.substring(p1 + 1, p2);
      String distStr = payload.substring(p2 + 1, p3);
      if (p4 > p3) {
        applyNavFields(dirStr, distStr, payload.substring(p3 + 1, p4), true, payload.substring(p4 + 1));
      } else {
        applyNavFields(dirStr, distStr, payload.substring(p3 + 1), false, "");
      }
      navDirty = true;
      triggerBeep(80);
      return;
    }
  }
  int sep1 = payload.indexOf('|');
  int sep2 = (sep1 > 0) ? payload.indexOf('|', sep1 + 1) : -1;
  int sep3 = (sep2 > 0) ? payload.indexOf('|', sep2 + 1) : -1;
  if (sep1 > 0 && sep2 > sep1) {
    String dirStr = payload.substring(0, sep1);
    String distStr = payload.substring(sep1 + 1, sep2);
    if (sep3 > sep2) {
      applyNavFields(dirStr, distStr, payload.substring(sep2 + 1, sep3), true, payload.substring(sep3 + 1));
    } else {
      applyNavFields(dirStr, distStr, payload.substring(sep2 + 1), false, "");
    }
  } else {
    navDir = "INFO";
    navDist = "";
    navStreet = payload;
  }
  navDirty = true;
  triggerBeep(100);
}

class ClusterServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer *pServer) override {
    bleConnected = true;
    navDirty = true;
    triggerBeep(80);
  }
  void onDisconnect(BLEServer *pServer) override {
    bleConnected = false;
    bleSpeedActive = false;
    newPhoneSpeed = false;
    routeCount = 0;
    navDir = "READY";
    navDist = "--";
    navStreet = "Connect Phone";
    navDirty = true;
    BLEDevice::startAdvertising();
  }
};

class NavCharCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *pCharacteristic) override {
    String rxValue = pCharacteristic->getValue();
    rxValue.trim();
    if (rxValue.length() > 0) {
      parseNavigationPayload(rxValue);
    }
  }
};

int readAveragedMilliVolts(uint8_t pin) {
  long total = 0;
  for (int i = 0; i < 16; i++) {
    total += analogReadMilliVolts(pin);
  }
  return total / 16;
}

float calculateBatteryTargetPct(float volts) {
  if (volts <= BATT_MIN_V) return 0.0f;
  if (volts >= BATT_MAX_V) return 100.0f;
  return ((volts - BATT_MIN_V) / (BATT_MAX_V - BATT_MIN_V)) * 100.0f;
}

void updateChargingState() {
  bool hw = false;
#if CHARGER_SENSE_PIN >= 0
  hw = (digitalRead(CHARGER_SENSE_PIN) == HIGH);
#endif

  if (!batteryConnected) {
    chargerInit = false;
    chargingByVolt = false;
    charging = hw;
    return;
  }

  if (!chargerInit) {
    vFast = vSlow = vBase = batteryVolts;
    chargerInit = true;
    chargingByVolt = false;
  }

  vFast += 0.20f * (batteryVolts - vFast);
  if (!chargingByVolt) {
    vSlow += 0.01f * (batteryVolts - vSlow);
    if (vFast - vSlow > CHG_RISE_V) {
      chargingByVolt = true;
      vBase = vSlow;
    }
  } else {
    if (vFast < vBase + CHG_FALL_MARGIN_V) {
      chargingByVolt = false;
      vSlow = vFast;
    }
  }
  charging = chargingByVolt || hw;
}

void updateSensors() {
  static bool firstRun = true;
  static bool prevConnected = false;

  int battMv = readAveragedMilliVolts(BATTERY_PIN);
  float measuredVolts = (battMv / 1000.0f) * BATT_DIVIDER_RATIO;
  float targetPct = 0.0f;
  if (measuredVolts < BATT_DISCONNECTED_V) {
    batteryConnected = false;
    batteryVolts = 0.0f;
    targetPct = 0.0f;
  } else {
    batteryConnected = true;
    batteryVolts = measuredVolts;
    targetPct = calculateBatteryTargetPct(batteryVolts);
  }

  if (!firstRun && batteryConnected && !prevConnected) pendingSplash = true;
  prevConnected = batteryConnected;
  firstRun = false;

  float diffPct = targetPct - smoothBatteryPct;
  if (fabs(diffPct) >= 0.25f) {
    float step = constrain(diffPct * 0.35f, -1.0f, 1.0f);
    smoothBatteryPct += step;
  } else {
    smoothBatteryPct = targetPct;
  }
  batteryPct = constrain((int)round(smoothBatteryPct), 0, 100);

  updateChargingState();

  int fuelMv = readAveragedMilliVolts(POT_PIN);
  fuelPct = constrain(map(fuelMv, 50, 3250, 0, 100), 0, 100);
}

void drawDirectionArrow(int cx, int cy, int size, const String &dir, uint16_t bgCol = TFT_BLACK) {
  tft.fillRect(cx - size, cy - size, size * 2, size * 2, bgCol);
  uint16_t col = T->primary;
  if (dir == "LEFT") {
    tft.fillTriangle(cx - size + 2, cy, cx + 2, cy - size + 4, cx + 2, cy + size - 4, col);
    tft.fillRect(cx + 2, cy - size / 3, size - 4, (size * 2) / 3, col);
  } else if (dir == "RIGHT") {
    tft.fillTriangle(cx + size - 2, cy, cx - 2, cy - size + 4, cx - 2, cy + size - 4, col);
    tft.fillRect(cx - size + 2, cy - size / 3, size - 4, (size * 2) / 3, col);
  } else if (dir == "STRAIGHT") {
    tft.fillTriangle(cx, cy - size + 2, cx - size + 4, cy + 2, cx + size - 4, cy + 2, col);
    tft.fillRect(cx - size / 3, cy + 2, (size * 2) / 3, size - 4, col);
  } else if (dir == "ARRIVED") {
    tft.fillCircle(cx, cy, size - 3, TFT_GREEN);
    tft.fillCircle(cx, cy, size / 2, bgCol);
  } else {
    tft.drawCircle(cx, cy, size - 4, TFT_DARKGREY);
  }
}

void drawCurvedBand(int cx, int cy, int rOuter, int thickness, float startDeg, float endDeg, uint16_t color) {
  float step = 2.0f;
  float dir = (endDeg >= startDeg) ? step : -step;
  for (float a = startDeg; (dir > 0) ? (a <= endDeg) : (a >= endDeg); a += dir) {
    float rad = a * PI / 180.0f;
    int x1 = cx + cos(rad) * (rOuter - thickness);
    int y1 = cy + sin(rad) * (rOuter - thickness);
    int x2 = cx + cos(rad) * rOuter;
    int y2 = cy + sin(rad) * rOuter;
    tft.drawLine(x1, y1, x2, y2, color);
  }
}

void drawSideArcGauge(bool leftSide, int pct, uint16_t activeCol) {
  int cx = leftSide ? 116 : 364;
  int cy = 144;
  int rOuter = 112;
  int thick = 10;
  float startA = leftSide ? 215.0f : -35.0f;
  float sweepA = leftSide ? -70.0f : 70.0f;
  float fillEndA = startA + (sweepA * constrain(pct, 0, 100)) / 100.0f;
  drawCurvedBand(cx, cy, rOuter, thick, startA, startA + sweepA, T->track);
  if (pct > 0) {
    drawCurvedBand(cx, cy, rOuter, thick, startA, fillEndA, activeCol);
  }
  int ix = leftSide ? 56 : 410;
  int iy = 88;
  tft.fillRect(ix - 18, iy - 10, 36, 20, TFT_BLACK);
  if (leftSide) {
    tft.drawRoundRect(ix - 13, iy - 7, 22, 14, 2, activeCol);
    tft.fillRect(ix - 10, iy - 4, max(2, (16 * pct) / 100), 8, activeCol);
    tft.fillRect(ix + 9, iy - 3, 3, 6, activeCol);
  } else {
    tft.drawRoundRect(ix - 9, iy - 8, 15, 16, 2, activeCol);
    tft.fillRect(ix - 6, iy - 5, 9, 4, activeCol);
    tft.drawLine(ix + 6, iy - 2, ix + 10, iy - 6, activeCol);
    tft.drawLine(ix + 10, iy - 6, ix + 10, iy + 5, activeCol);
  }
}

void eraseNeedleLine(int spd) {
  if (spd < 0) return;
  float rad = (142.0f + (spd / 140.0f) * 256.0f) * PI / 180.0f;
  int x1 = BIKE_DIAL_CX + cos(rad) * 32;
  int y1 = BIKE_DIAL_CY + sin(rad) * 32;
  int x2 = BIKE_DIAL_CX + cos(rad) * (BIKE_DIAL_R - 8);
  int y2 = BIKE_DIAL_CY + sin(rad) * (BIKE_DIAL_R - 8);
  tft.drawLine(x1 - 1, y1, x2 - 1, y2, TFT_BLACK);
  tft.drawLine(x1 + 1, y1, x2 + 1, y2, TFT_BLACK);
  tft.drawLine(x1, y1, x2, y2, TFT_BLACK);
}

void drawNeedle(int spd) {
  float angleDeg = 142.0f + (constrain(spd, 0, 140) / 140.0f) * 256.0f;
  float rad = angleDeg * PI / 180.0f;
  int x1 = BIKE_DIAL_CX + cos(rad) * 32;
  int y1 = BIKE_DIAL_CY + sin(rad) * 32;
  int x2 = BIKE_DIAL_CX + cos(rad) * (BIKE_DIAL_R - 8);
  int y2 = BIKE_DIAL_CY + sin(rad) * (BIKE_DIAL_R - 8);
  tft.drawLine(x1 - 1, y1, x2 - 1, y2, T->needleDim);
  tft.drawLine(x1 + 1, y1, x2 + 1, y2, T->needleDim);
  tft.drawLine(x1, y1, x2, y2, T->needle);
}

void drawCenterSpeed(int spd) {
  tft.fillCircle(BIKE_DIAL_CX, BIKE_DIAL_CY, 30, T->panel);
  tft.drawCircle(BIKE_DIAL_CX, BIKE_DIAL_CY, 30, T->dim);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(T->primary, T->panel);
  tft.drawString(String(spd), BIKE_DIAL_CX, BIKE_DIAL_CY - 6, 4);
  tft.setTextColor(TFT_LIGHTGREY, T->panel);
  tft.drawString("km/h", BIKE_DIAL_CX, BIKE_DIAL_CY + 14, 1);
}

void drawStatusIndicators() {
  tft.setTextDatum(ML_DATUM);
  tft.fillRect(10, 4, 120, 22, TFT_BLACK);
  tft.setTextColor(mpuReady ? T->primary : TFT_RED, TFT_BLACK);
  tft.drawString(mpuReady ? "MPU OK" : "MPU ERR", 12, 15, 2);

  tft.fillRect(132, 4, 56, 22, TFT_BLACK);
  if (charging) {
    drawLightningBolt(142, 15, 9, TFT_GREEN);
    tft.setTextColor(TFT_GREEN, TFT_BLACK);
    tft.drawString("CHG", 152, 15, 2);
  }

  tft.fillRect(190, 4, 100, 22, TFT_BLACK);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(T->dim, TFT_BLACK);
  tft.drawString(T->name, 240, 15, 2);

  tft.setTextDatum(MR_DATUM);
  tft.fillRect(320, 4, 154, 22, TFT_BLACK);
  tft.setTextColor(TFT_GREEN, TFT_BLACK);
  tft.drawString("(N)", 365, 15, 2);
  tft.setTextColor(bleConnected ? T->primary : TFT_ORANGE, TFT_BLACK);
  tft.drawString(bleConnected ? "BLE ON" : "BLE WAIT", 468, 15, 2);
}

void drawDialFrame() {
  tft.drawCircle(BIKE_DIAL_CX, BIKE_DIAL_CY, BIKE_DIAL_R + 4, T->dim);
  tft.drawCircle(BIKE_DIAL_CX, BIKE_DIAL_CY, BIKE_DIAL_R, T->primary);
  tft.drawCircle(BIKE_DIAL_CX, BIKE_DIAL_CY, BIKE_DIAL_R - 2, T->ring);
  tft.drawLine(12, 68, 84, 118, T->dim);
  tft.drawLine(12, 218, 84, 168, T->dim);
  tft.drawLine(468, 68, 396, 118, T->dim);
  tft.drawLine(468, 218, 396, 168, T->dim);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  for (int spd = 0; spd <= 140; spd += 10) {
    float angleDeg = 142.0f + (spd / 140.0f) * 256.0f;
    float rad = angleDeg * PI / 180.0f;
    bool major = (spd % 20 == 0);
    int rOut = BIKE_DIAL_R - 4;
    int rIn = major ? (BIKE_DIAL_R - 13) : (BIKE_DIAL_R - 9);
    tft.drawLine(BIKE_DIAL_CX + cos(rad) * rIn, BIKE_DIAL_CY + sin(rad) * rIn,
                 BIKE_DIAL_CX + cos(rad) * rOut, BIKE_DIAL_CY + sin(rad) * rOut,
                 major ? T->primary : T->dim);
    if (major) {
      int tx = BIKE_DIAL_CX + cos(rad) * (BIKE_DIAL_R - 25);
      int ty = BIKE_DIAL_CY + sin(rad) * (BIKE_DIAL_R - 25);
      tft.drawString(String(spd), tx, ty, 2);
    }
  }
}

void drawBottomNavCard() {
  tft.fillRoundRect(140, 246, 200, 68, 10, T->panel);
  tft.drawRoundRect(140, 246, 200, 68, 10, T->dim);
  drawDirectionArrow(170, 280, 15, navDir, T->panel);
  tft.setTextDatum(ML_DATUM);
  tft.setTextColor(T->primary, T->panel);
  tft.drawString(navDist, 196, 265, 2);
  tft.setTextColor(TFT_WHITE, T->panel);
  tft.drawString(navStreet.substring(0, 14), 196, 293, 2);
}

void drawBikeModeStatic() {
  tft.fillScreen(TFT_BLACK);
  drawStatusIndicators();
  drawDialFrame();
  drawBottomNavCard();
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(T->primary, TFT_BLACK);
  tft.drawString("BATTERY", 56, 246, 2);
  tft.setTextColor(T->secondary, TFT_BLACK);
  tft.drawString("FUEL", 410, 246, 2);
  prevSpeed = -1;
  prevBatteryPct = -1;
  prevBatteryVolts = -1.0f;
  prevFuelPct = -1;
  prevLeanInt = 999;
  navDirty = true;
  staticUiDrawn = true;
}

void runStartupSweep() {
  drawBikeModeStatic();
  for (int s = 0; s <= 140; s += 5) {
    eraseNeedleLine(prevSpeed);
    drawDialFrame();
    drawNeedle(s);
    drawCenterSpeed(s);
    prevSpeed = s;
    int pct = (s * 100) / 140;
    drawSideArcGauge(true, pct, T->primary);
    drawSideArcGauge(false, pct, T->secondary);
    delay(10);
  }
  for (int s = 140; s >= 0; s -= 5) {
    eraseNeedleLine(prevSpeed);
    drawDialFrame();
    drawNeedle(s);
    drawCenterSpeed(s);
    prevSpeed = s;
    int pct = (s * 100) / 140;
    drawSideArcGauge(true, pct, T->primary);
    drawSideArcGauge(false, pct, T->secondary);
    delay(10);
  }
  displaySpeed = 0.0f;
  animBattPct = 0.0f;
  animFuelPct = 0.0f;
  prevSpeed = -1;
  prevBatteryPct = -1;
  prevBatteryVolts = -1.0f;
  prevFuelPct = -1;
}

void updateBikeMode() {
  if (!staticUiDrawn) drawBikeModeStatic();

  int target = currentSpeed;
  if (fabs(target - displaySpeed) < 0.35f) {
    displaySpeed = target;
  } else {
    displaySpeed += (target - displaySpeed) * 0.28f;
  }
  animBattPct += (batteryPct - animBattPct) * 0.25f;
  animFuelPct += (fuelPct - animFuelPct) * 0.25f;

  int shownSpeed = (int)round(displaySpeed);
  if (shownSpeed != prevSpeed) {
    eraseNeedleLine(prevSpeed);
    drawDialFrame();
    drawNeedle(shownSpeed);
    drawCenterSpeed(shownSpeed);
    prevSpeed = shownSpeed;
  }

  int leanInt = (int)round(leanAngle);
  if (leanInt != prevLeanInt) {
    tft.fillRect(188, 214, 104, 16, TFT_BLACK);
    tft.setTextDatum(MC_DATUM);
    tft.setTextColor(T->accent, TFT_BLACK);
    tft.drawString("TILT: " + String(leanInt) + " deg", BIKE_DIAL_CX, 222, 1);
    prevLeanInt = leanInt;
  }

  bool blinkState = (millis() / 400) % 2 == 0;
  bool blinkChanged = (blinkState != prevBlinkState);
  bool lowBatt = (!batteryConnected || batteryPct < 20) && !charging;
  bool lowFuel = (fuelPct < 15);

  unsigned long nowMs = millis();
  bool chgTick = false;
  if (charging && (nowMs - lastChgAnimMs >= CHG_ANIM_MS)) {
    lastChgAnimMs = nowMs;
    chgFrame = (chgFrame + 1) % 7;
    chgTick = true;
  }
  bool chgChanged = (charging != prevCharging);
  if (chgChanged) {
    prevCharging = charging;
    chgFrame = 0;
    navDirty = true;
    if (charging) triggerBeep(60);
  }

  if (batteryPct != prevBatteryPct || fabs(batteryVolts - prevBatteryVolts) >= 0.1f ||
      (lowBatt && blinkChanged) || chgTick || chgChanged) {
    uint16_t bCol = charging ? TFT_GREEN : (lowBatt ? (blinkState ? TFT_RED : 0x4000) : T->primary);
    int arcPct;
    if (charging) {
      arcPct = batteryPct + ((100 - batteryPct) * chgFrame) / 6;
    } else {
      arcPct = (int)round(animBattPct);
    }
    drawSideArcGauge(true, arcPct, bCol);
    tft.setTextDatum(MC_DATUM);
    tft.fillRect(14, 108, 86, 86, TFT_BLACK);
    tft.setTextColor(TFT_WHITE, TFT_BLACK);
    tft.drawString(String(batteryPct) + "%", 56, 124, 4);
    tft.setTextColor(bCol, TFT_BLACK);
    tft.drawString(String(batteryVolts, 1) + "V", 56, 152, 2);
    tft.setTextColor(bCol, TFT_BLACK);
    if (charging) {
      if (chgFrame % 2 == 0) drawLightningBolt(30, 174, 9, TFT_YELLOW);
      tft.drawString("CHARGING", 66, 174, 2);
    } else {
      tft.drawString(getBatteryLevelText(batteryConnected, batteryPct), 56, 174, 2);
    }
    prevBatteryPct = batteryPct;
    prevBatteryVolts = batteryVolts;
  }

  if (fuelPct != prevFuelPct || (lowFuel && blinkChanged)) {
    uint16_t fCol = lowFuel ? (blinkState ? TFT_RED : 0x4000) : T->secondary;
    drawSideArcGauge(false, (int)round(animFuelPct), fCol);
    tft.setTextDatum(MC_DATUM);
    tft.fillRect(368, 108, 86, 86, TFT_BLACK);
    tft.setTextColor(TFT_WHITE, TFT_BLACK);
    tft.drawString(String(fuelPct) + "%", 410, 128, 4);
    tft.setTextColor(fCol, TFT_BLACK);
    tft.drawString(getFuelLevelText(fuelPct), 410, 160, 2);
    prevFuelPct = fuelPct;
  }
  prevBlinkState = blinkState;

  if (navDirty) {
    drawStatusIndicators();
    drawBottomNavCard();
    navDirty = false;
  }
}

void drawMapRouteCanvas() {
  tft.fillRoundRect(ROUTE_CANVAS_X, ROUTE_CANVAS_Y, ROUTE_CANVAS_W, ROUTE_CANVAS_H, 8, T->panel);
  tft.drawRoundRect(ROUTE_CANVAS_X, ROUTE_CANVAS_Y, ROUTE_CANVAS_W, ROUTE_CANVAS_H, 8, T->dim);
  for (int gx = ROUTE_CANVAS_X + 36; gx < ROUTE_CANVAS_X + ROUTE_CANVAS_W - 10; gx += 36) {
    tft.drawFastVLine(gx, ROUTE_CANVAS_Y + 6, ROUTE_CANVAS_H - 12, T->grid);
  }
  for (int gy = ROUTE_CANVAS_Y + 36; gy < ROUTE_CANVAS_Y + ROUTE_CANVAS_H - 10; gy += 36) {
    tft.drawFastHLine(ROUTE_CANVAS_X + 6, gy, ROUTE_CANVAS_W - 12, T->grid);
  }
  if (routeCount >= 2) {
    for (int i = 0; i < routeCount - 1; i++) {
      tft.drawLine(routeX[i], routeY[i], routeX[i + 1], routeY[i + 1], T->dim);
      tft.drawLine(routeX[i], routeY[i] + 1, routeX[i + 1], routeY[i + 1] + 1, T->primary);
      tft.drawLine(routeX[i] + 1, routeY[i], routeX[i + 1] + 1, routeY[i + 1], T->primary);
    }
    tft.fillCircle(routeX[routeCount - 1], routeY[routeCount - 1], 5, TFT_RED);
    tft.fillCircle(routeX[0], routeY[0], 6, TFT_GREEN);
    tft.drawCircle(routeX[0], routeY[0], 9, TFT_WHITE);
  } else {
    int midX = ROUTE_CANVAS_X + ROUTE_CANVAS_W / 2;
    int midY = ROUTE_CANVAS_Y + ROUTE_CANVAS_H / 2;
    tft.drawLine(midX - 50, midY + 45, midX + 55, midY - 45, T->dim);
    tft.fillCircle(midX, midY, 5, T->primary);
    tft.setTextDatum(MC_DATUM);
    tft.setTextColor(TFT_LIGHTGREY, T->panel);
    tft.drawString("Waiting Route Points", midX, midY + 26, 2);
  }
}

void drawMapModeStatic() {
  tft.fillScreen(TFT_BLACK);
  drawStatusIndicators();
  tft.drawRoundRect(MAP_BOX_X, MAP_BOX_Y, MAP_BOX_W, MAP_BOX_H, 10, T->dim);
  tft.drawFastHLine(0, 268, 480, T->grid);
  navDirty = true;
  prevSpeed = -1;
  prevBatteryPct = -1;
  prevBatteryVolts = -1.0f;
  prevFuelPct = -1;
  staticUiDrawn = true;
}

void updateMapMode() {
  if (!staticUiDrawn) drawMapModeStatic();

  if (charging != prevCharging) {
    prevCharging = charging;
    drawStatusIndicators();
    prevBatteryPct = -1;
  }

  if (navDirty) {
    drawStatusIndicators();
    tft.fillRect(16, 40, 448, 212, TFT_BLACK);
    if (!bleConnected) {
      tft.setTextDatum(MC_DATUM);
      tft.setTextColor(T->primary, TFT_BLACK);
      tft.drawString("PHONE MAP DISCONNECTED", 240, 120, 4);
      tft.setTextColor(TFT_WHITE, TFT_BLACK);
      tft.drawString("Connect 'VisteonCluster' in App", 240, 160, 2);
    } else {
      drawMapRouteCanvas();
      drawDirectionArrow(282, 92, 28, navDir);
      tft.setTextDatum(ML_DATUM);
      tft.setTextColor(T->primary, TFT_BLACK);
      tft.drawString(navDir, 324, 74, 2);
      tft.setTextColor(T->accent, TFT_BLACK);
      tft.drawString(navDist, 324, 104, 4);
      tft.setTextColor(TFT_WHITE, TFT_BLACK);
      tft.drawString(navStreet.substring(0, 14), 258, 165, 2);
    }
    navDirty = false;
  }
  int spd = currentSpeed;
  if (spd != prevSpeed || fuelPct != prevFuelPct || batteryPct != prevBatteryPct) {
    tft.fillRect(10, 274, 460, 40, TFT_BLACK);
    tft.setTextDatum(ML_DATUM);
    tft.setTextColor(TFT_WHITE, TFT_BLACK);
    tft.drawString("SPD: " + String(spd) + " km/h", 20, 294, 2);
    tft.drawString("FUEL: " + String(fuelPct) + "% (" + getFuelLevelText(fuelPct) + ")", 165, 294, 2);
    tft.drawString("BATT: " + String(batteryPct) + "% (" + String(batteryVolts, 1) + "V)" + (charging ? " CHG" : ""), 325, 294, 2);
    prevSpeed = spd;
    prevFuelPct = fuelPct;
    prevBatteryPct = batteryPct;
  }
}

void renderCrashAlert() {
  if (!staticUiDrawn) {
    tft.fillScreen(TFT_RED);
    tft.setTextDatum(MC_DATUM);
    tft.setTextColor(TFT_WHITE, TFT_RED);
    tft.drawString("TILT / IMPACT ALERT!", 240, 130, 4);
    tft.drawString("Press Switch to Dismiss", 240, 190, 2);
    staticUiDrawn = true;
  }
}

void handleButton() {
  static bool wasDown = false, longDone = false;
  static unsigned long downMs = 0;
  unsigned long now = millis();
  bool down = (digitalRead(BUTTON_PIN) == LOW);

  if (down && !wasDown) {
    wasDown = true;
    longDone = false;
    downMs = now;
  } else if (down && wasDown && !longDone && now - downMs >= LONG_PRESS_MS) {
    longDone = true;
    if (!crashAlert) {
      applyTheme(themeIdx + 1);
      triggerBeep(120);
      tft.fillScreen(TFT_BLACK);
      showThemeToast();
    }
  } else if (!down && wasDown) {
    wasDown = false;
    if (!longDone && now - downMs >= 30) {
      if (crashAlert) {
        crashAlert = false;
        crashCount = 0;
        staticUiDrawn = false;
        triggerBeep(60);
      } else {
        uiMode = (uiMode + 1) % 2;
        staticUiDrawn = false;
        triggerBeep(50);
      }
    }
  }
}

void sendBleTelemetry() {
  if (!bleConnected || pTelemChar == nullptr) return;
  String json = "{\"fuel\":" + String(fuelPct) +
                ",\"batt\":" + String(batteryVolts, 1) +
                ",\"battPct\":" + String(batteryPct) +
                ",\"charging\":" + String(charging ? 1 : 0) +
                ",\"lean\":" + String((int)round(leanAngle)) +
                ",\"speed\":" + String(currentSpeed) +
                ",\"theme\":" + String(themeIdx) +
                ",\"crash\":" + String(crashAlert ? 1 : 0) + "}";
  pTelemChar->setValue(json.c_str());
  pTelemChar->notify();
}

void setupBle() {
  BLEDevice::init("VisteonCluster");
  BLEServer *pServer = BLEDevice::createServer();
  pServer->setCallbacks(new ClusterServerCallbacks());
  BLEService *pService = pServer->createService(SERVICE_UUID);

  BLECharacteristic *pNavChar = pService->createCharacteristic(
    NAV_CHAR_UUID,
    BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR
  );
  pNavChar->setCallbacks(new NavCharCallbacks());

  pTelemChar = pService->createCharacteristic(
    TELEM_CHAR_UUID,
    BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY
  );
  pTelemChar->addDescriptor(new BLE2902());

  pService->start();
  BLEAdvertising *pAdvertising = BLEDevice::getAdvertising();
  pAdvertising->addServiceUUID(SERVICE_UUID);
  pAdvertising->setScanResponse(true);
  BLEDevice::startAdvertising();
}

void setup() {
  Serial.begin(115200);
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);
  pinMode(BUTTON_PIN, INPUT_PULLUP);
#if CHARGER_SENSE_PIN >= 0
  pinMode(CHARGER_SENSE_PIN, INPUT_PULLDOWN);
#endif
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);

  tft.init();
  tft.setRotation(1);
  tft.fillScreen(TFT_BLACK);

  prefs.begin("cluster", true);
  uint8_t savedTheme = prefs.getUChar("theme", 0);
  prefs.end();
  applyTheme(savedTheme, false);

  triggerBeep(100);
  showSplash(SPLASH_MS);
  digitalWrite(BUZZER_PIN, LOW);
  buzzerOffMs = 0;
  tft.fillScreen(TFT_BLACK);

  Wire.begin(MPU_SDA, MPU_SCL);
  Wire.setClock(400000);

  if (probeAndWakeMpu(0x68)) {
    mpuAddr = 0x68;
    mpuReady = true;
  } else if (probeAndWakeMpu(0x69)) {
    mpuAddr = 0x69;
    mpuReady = true;
  }

  if (mpuReady) {
    mpuConfigure();
    delay(100);
    calibrateIMU();
  }

  setupBle();
  triggerBeep(100);
  runStartupSweep();

  if (mpuReady) {
    xTaskCreatePinnedToCore(imuTask, "imu", 4096, nullptr, 2, nullptr, 1);
  }
}

void loop() {
  unsigned long now = millis();

  if (buzzerOffMs > 0 && now >= buzzerOffMs) {
    digitalWrite(BUZZER_PIN, LOW);
    buzzerOffMs = 0;
  }

  if (pendingTheme >= 0) {
    int t = pendingTheme;
    pendingTheme = -1;
    applyTheme((uint8_t)t);
    triggerBeep(60);
  }

  handleButton();

  if (now - lastSensorMs >= 40) {
    lastSensorMs = now;
    updateSensors();
  }

  if (pendingSplash) {
    pendingSplash = false;
    if (!crashAlert) {
      triggerBeep(100);
      showSplash(2000);
      staticUiDrawn = false;
      prevCharging = !charging;
    }
  }

  if (now - lastUiMs >= 25) {
    lastUiMs = now;
    if (crashAlert) {
      renderCrashAlert();
    } else if (uiMode == 0) {
      updateBikeMode();
    } else {
      updateMapMode();
    }
  }

  if (now - lastBleMs >= 1000) {
    lastBleMs = now;
    sendBleTelemetry();
  }
}
