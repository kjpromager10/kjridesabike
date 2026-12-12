/*
  ==========================================================================
  TELEMETRY V2 - OS v2.2  (R15 CAN bus + DJI Osmo Action 4 auto-logging)
  Board : ESP32-S3 (YD-ESP32-S3 style, N8R2)  |  Arduino core 3.x, IDE 1.8
  Tools : Board "ESP32S3 Dev Module", Flash Size 8MB, PSRAM "QSPI PSRAM",
          Partition Scheme "8M with spiffs (3MB APP/1.5MB SPIFFS)"
          (WiFi + Bluetooth together do not fit the default 1.2 MB app space)
  Libraries: Adafruit SSD1306, Adafruit GFX, Adafruit INA219,
             WebSockets (by Markus Sattler)
  ==========================================================================
  TASKS (each bus has exactly one owner)
    Core 1  imuTask  prio 3  I2C0: MPU6500 @100 Hz (INT) + INA219 @10 Hz
    Core 1  logTask  prio 2  SD: CSV logging (SD shared with web/UI via mutex)
    Core 0  canTask  prio 2  TWAI listen-only 500 kbit/s on IO3 (TX) / IO38 (RX)
    Core 0  uiTask   prio 2  I2C1: OLED menus, buttons, port monitor
    Core 0  netTask  prio 1  WiFi AP, web app (live / logs / settings), WebSocket

  R15 CAN SIGNALS (decoded from can_006 / can_009 / can_010 logs)
    0x209 bytes 0-1 big-endian    / 2.56  = engine rpm
    0x758 bytes 0-1 little-endian / 8     = speed km/h (checked 10/20/30/40 holds)
    0x23E byte 0 - 100                    = coolant C (1 Hz)
    0x23E byte 3                          = engine load, raw units (1 Hz)
    Gear is calculated from rpm / speed (see GEAR_K). "-" = stopped, or
    clutch in / no match for over 1.5 s. No upshifts while slowing down. Brake, clutch and neutral are not on the bus.
    Listen-only: the ESP never transmits on the bike's bus.

  CAMERA (DJI Osmo Action 4, Bluetooth, DJI R SDK protocol)
    camTask finds the camera, links as a remote and subscribes to its status.
    Camera starts recording -> a new ride log starts. Camera stops -> log stops.
    The log's "cam" column is 1 while the camera records, so the overlay
    script knows where each video starts. SC (hold) still starts/stops a
    log by hand; a hand-started log is never stopped by the camera.
    First time only: the camera shows a pairing prompt - accept it on the
    camera. Afterwards it reconnects by itself whenever the camera is on.
    Turn the link off in Settings > Camera link (applies after a restart).

  BUTTONS
    Home screens  LEFT/RIGHT : Dash, Lean, G-meter, Stats, Battery
                  OK         : open menu
                  OK (hold)  : zero / level (bike upright)
                  UP/DOWN    : brightness
    In menus      UP/DOWN    : move     OK : select / change value
                  LEFT       : back
    Anywhere      SC         : mark an event in the log
                  SC (hold)  : start / stop logging
    Screen off    any button only wakes the screen (no action)
    Low-battery sleep: SC wakes the unit

  LEAN ANGLE (v2.2 rework)
    Gyro carries the lean between corrections. Corrections come from:
      * moving (CAN speed >= 12 km/h): tan(lean) = speed x turn rate / g.
        Unaffected by engine vibration or cornering force.
      * slow / stopped: accelerometer, only when calm and close to 1 g.
    Accelerometer filtered at ~10 Hz (MPU6500 ACCEL_CONFIG2) so engine
    vibration cannot alias into it. Pitch is corrected for the bike's own
    acceleration / braking using the CAN speed.
    MOUNT: do Menu > Zero / level ONCE with the bike upright (off the side
    stand, held straight or on a paddock stand) and still for 1 s. That
    measures how the box is tilted on the bike and removes it from both
    angles. Redo it only if the box is moved.

  AXES: board flat, MPU X to the front, Y to the left, Z up. Bench check:
    lean right -> lean positive (R) | nose up -> pitch positive.
    Flip LEAN_SIGN / PITCH_SIGN if either is backwards.
  ==========================================================================
*/
#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <SD.h>
#include <WiFi.h>
#include <WebServer.h>
#include <WebSocketsServer.h>
#include <Preferences.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Adafruit_INA219.h>
#include "driver/rtc_io.h"
#include "driver/twai.h"
#include <BLEDevice.h>
#include <BLEClient.h>
#include <BLEScan.h>
#include <BLEAdvertisedDevice.h>
#include "esp_mac.h"
#include "freertos/stream_buffer.h"
#include <math.h>

// ======== ALL TYPES FIRST (Arduino IDE puts prototypes above the first function) ========
enum Btn { B_NONE, B_UP, B_DOWN, B_LEFT, B_RIGHT, B_OK, B_SC };
enum Screen { SCR_HOME, SCR_MENU, SCR_SETTINGS, SCR_FILES, SCR_FILEINFO, SCR_CONFIRM, SCR_PORTS, SCR_SYSINFO };
enum CamState { CAM_OFF, CAM_SCAN, CAM_LINK, CAM_PAIR, CAM_READY };

struct DjiFrame {             // one parsed DJI R SDK frame
  uint8_t cmdType, cmdSet, cmdId;
  uint16_t seq;
  uint8_t payload[200];
  uint16_t len;
};

struct Sample {
  uint32_t t;
  float lean, pitch;
  float aLon, aLat, aUp;      // level-frame g: lon + = accelerating, lat + = turning right
  float rRoll, rPitch, rYaw;  // deg/s
  float v, mA;
  float rpm, kmh;             // 0 when no CAN data
  int8_t gear;                // 0 = unknown / stopped
  int16_t cool;               // coolant C, -100 = no data
  int16_t load;               // raw engine load, -1 = no data
  uint8_t cam;                // 1 while the camera is recording
  uint16_t mark;
};

struct Vehicle {
  bool  canOk;                // frames seen in the last second
  float rpm, kmh;
  int8_t gear;
  int16_t cool, load;
  uint32_t frames, errors;
};

struct State {
  Sample s;
  Vehicle veh;
  float topKmh, maxRpm, distM;
  int16_t maxCool;
  float peakL, peakR, peakG, peakAcc, peakBrake;
  uint32_t sessionStart;
  float soc, mAh;
  bool battPresent, lowBatt;
  bool calibrating, imuOk, inaOk, intOk;
  bool logging, sdOk;
  char file[24];
  uint32_t logLines, logStart;
  int clients;
  bool wifiUp;
  uint8_t camState;           // CamState
  bool camRec;                // camera is recording
  int8_t camBatt;             // camera battery %, -1 = unknown
  uint16_t camRecTime;        // camera's own record timer, s
};

struct Settings {
  uint8_t bright;       // index into BRIGHT_LV
  uint8_t scrTimeout;   // index into TIMEOUT_S
  bool    wifiOn;
  bool    camLink;      // Bluetooth link to the DJI camera
  uint8_t logRate;      // index into LOG_DIV
  char    ssid[33];
  char    pass[65];
};

struct Kalman {
  float Qa = 0.005f, Qb = 0.003f;               // process noise: angle, gyro bias
  float angle = 0, bias = 0, P[2][2] = {{0, 0}, {0, 0}};
  // R = measurement noise in deg^2 (bigger = trust that measurement less)
  float update(float meas, float rate, float dt, bool useMeas, float R) {
    float r = rate - bias;
    angle += dt * r;
    P[0][0] += dt * (dt * P[1][1] - P[0][1] - P[1][0] + Qa);
    P[0][1] -= dt * P[1][1];
    P[1][0] -= dt * P[1][1];
    P[1][1] += Qb * dt;
    if (useMeas) {
      float S = P[0][0] + R;
      float K0 = P[0][0] / S, K1 = P[1][0] / S;
      float y = meas - angle;
      angle += K0 * y;
      bias  += K1 * y;
      float p00 = P[0][0], p01 = P[0][1];
      P[0][0] -= K0 * p00; P[0][1] -= K0 * p01;
      P[1][0] -= K1 * p00; P[1][1] -= K1 * p01;
    }
    return angle;
  }
};

// ----------------------------- PINS ---------------------------------------
#define I2C0_SDA 12
#define I2C0_SCL 13
#define I2C1_SDA 14
#define I2C1_SCL 21
#define IMU_INT  15
#define NAV_ADC  10      // UP/DOWN/LEFT/RIGHT/OK ladder
#define BTN_SC   16      // shortcut, direct, RTC pin (deep-sleep wake)
#define SD_CS    39
#define SD_MOSI  40
#define SD_SCK   41
#define SD_MISO  42
#define MPU_ADDR  0x68
#define INA_ADDR  0x40
#define OLED_ADDR 0x3C
#define CAN_TX   GPIO_NUM_3      // to TJA1050 TXD (never driven: listen-only)
#define CAN_RX   GPIO_NUM_38     // from TJA1050 RXD (through the divider)

// ----------------------------- R15 CAN ------------------------------------
const uint32_t ID_RPM   = 0x209;
const uint32_t ID_SPEED = 0x758;
const uint32_t ID_ENG   = 0x23E;
const float RPM_DIV   = 2.56f;
const float SPEED_DIV = 8.0f;
// rpm per km/h in each gear, measured from your rides (1st..6th)
const float GEAR_K[6] = {222.0f, 143.0f, 103.0f, 85.0f, 70.0f, 62.5f};
const float GEAR_TOL  = 0.07f;   // +-7 % around a gear's value counts as that gear
const float RPM_MAX_BAR = 11000; // full scale of the OLED / web rpm bar

// expansion port signal pins (for the port monitor)
const uint8_t PORT3_PINS[10] = {1, 2, 4, 5, 6, 7, 8, 9, 11, 48};   // J1..J10 (J1-J8 analog capable)
const uint8_t PORT5_INT[5]   = {37, 17, 18, 35, 36};               // J16..J20 pin 5

// ----------------------------- AXIS MAPPING -------------------------------
const int   AX_FWD = 0;  const float S_FWD = +1.0f;
const int   AX_LAT = 1;  const float S_LAT = +1.0f;
const int   AX_UP  = 2;  const float S_UP  = +1.0f;
const float LEAN_SIGN  = +1.0f;
const float PITCH_SIGN = -1.0f;

// ----------------------------- BATTERY ------------------------------------
const int   CELLS        = 2;               // 2 = current pack, 3 = 3S pack
const float V_WARN       = 3.30f * CELLS;
const float V_CUTOFF     = 3.00f * CELLS;   // shut down below this for 30 s (protects the cells)
const float V_PRESENT    = 5.0f;
const float PACK_R_OHM   = 0.15f;
const float WIRING_R_OHM = 0.0f;

// ----------------------------- OPTION TABLES ------------------------------
const uint8_t  BRIGHT_LV[5]   = {1, 20, 60, 140, 255};
const uint16_t TIMEOUT_S[4]   = {0, 30, 60, 300};                 // 0 = never
const char    *TIMEOUT_TXT[4] = {"never", "30 s", "1 min", "5 min"};
const uint8_t  LOG_DIV[4]     = {1, 2, 4, 10};
const char    *LOG_TXT[4]     = {"100 Hz", "50 Hz", "25 Hz", "10 Hz"};

// ----------------------------- GLOBALS ------------------------------------
State st = {};
Settings cfg;
portMUX_TYPE stMux = portMUX_INITIALIZER_UNLOCKED;

volatile bool reqLogToggle = false, reqZero = false, reqResetSession = false;
volatile bool reqShutdown = false, logClosed = false, reqWifiApply = false, reqBright = false;
volatile uint16_t markCount = 0;

QueueHandle_t logQ;
SemaphoreHandle_t imuSem, sdMutex, prefsMutex;
Preferences prefs;
volatile bool canReady = false;
float mountRoll = 0, mountPitch = 0;   // how the box sits on the bike (deg), set by Zero / level
float accScale = 1.0f;               // measured at boot: makes this chip read exactly 1 g at rest
SPIClass sdSPI(FSPI);
bool sdMounted = false;

Adafruit_SSD1306 oled(128, 64, &Wire1, -1);
WebServer server(80);
WebSocketsServer ws(81);

const int MAX_FILES = 32;
char fileNames[MAX_FILES][20];       // UI copy
uint32_t fileSizes[MAX_FILES];
int fileCount = 0;
char webNames[MAX_FILES][20];        // web copy
uint32_t webSizes[MAX_FILES];
int webCount = 0;

// ============================== SMALL HELPERS ===============================
State snap() { State c; portENTER_CRITICAL(&stMux); c = st; portEXIT_CRITICAL(&stMux); return c; }

void loadSettings() {
  xSemaphoreTake(prefsMutex, portMAX_DELAY);
  cfg.bright     = prefs.getUChar("bright", 2);
  cfg.scrTimeout = prefs.getUChar("tmo", 2);
  cfg.wifiOn     = prefs.getBool("wifi", true);
  cfg.camLink    = prefs.getBool("cam", true);
  cfg.logRate    = prefs.getUChar("rate", 0);
  String s = prefs.getString("ssid", "TelemetryV2");
  String p = prefs.getString("pass", "kjtelemetry");
  mountRoll  = prefs.getFloat("mRoll", 0);
  mountPitch = prefs.getFloat("mPitch", 0);
  xSemaphoreGive(prefsMutex);
  strncpy(cfg.ssid, s.c_str(), sizeof(cfg.ssid) - 1); cfg.ssid[sizeof(cfg.ssid) - 1] = 0;
  strncpy(cfg.pass, p.c_str(), sizeof(cfg.pass) - 1); cfg.pass[sizeof(cfg.pass) - 1] = 0;
  if (cfg.bright > 4) cfg.bright = 2;
  if (cfg.scrTimeout > 3) cfg.scrTimeout = 2;
  if (cfg.logRate > 3) cfg.logRate = 0;
}

void saveSettings() {
  xSemaphoreTake(prefsMutex, portMAX_DELAY);
  prefs.putUChar("bright", cfg.bright);
  prefs.putUChar("tmo", cfg.scrTimeout);
  prefs.putBool("wifi", cfg.wifiOn);
  prefs.putBool("cam", cfg.camLink);
  prefs.putUChar("rate", cfg.logRate);
  prefs.putString("ssid", cfg.ssid);
  prefs.putString("pass", cfg.pass);
  xSemaphoreGive(prefsMutex);
}

void saveZero() {
  xSemaphoreTake(prefsMutex, portMAX_DELAY);
  prefs.putFloat("mRoll", mountRoll);
  prefs.putFloat("mPitch", mountPitch);
  xSemaphoreGive(prefsMutex);
}

void IRAM_ATTR onImuInt() {
  BaseType_t woke = pdFALSE;
  xSemaphoreGiveFromISR(imuSem, &woke);
  if (woke) portYIELD_FROM_ISR();
}

void mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR); Wire.write(reg); Wire.write(val); Wire.endTransmission();
}
uint8_t mpuRead(uint8_t reg) {
  Wire.beginTransmission(MPU_ADDR); Wire.write(reg); Wire.endTransmission(false);
  Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)1);
  return Wire.available() ? Wire.read() : 0xFF;
}
bool mpuReadRaw(int16_t a[3], int16_t g[3]) {
  Wire.beginTransmission(MPU_ADDR); Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)14) != 14) return false;
  uint8_t b[14];
  for (int i = 0; i < 14; i++) b[i] = Wire.read();
  for (int i = 0; i < 3; i++) {
    a[i] = (int16_t)((b[2 * i] << 8) | b[2 * i + 1]);
    g[i] = (int16_t)((b[8 + 2 * i] << 8) | b[9 + 2 * i]);
  }
  return true;
}

float cellSoc(float vc) {
  static const float vT[] = {3.20, 3.30, 3.40, 3.50, 3.60, 3.70, 3.80, 3.90, 4.00, 4.10, 4.20};
  static const float pT[] = {0,    4,    9,    17,   28,   40,   52,   65,   78,   90,   100};
  if (vc <= vT[0]) return 0;
  if (vc >= vT[10]) return 100;
  for (int i = 1; i < 11; i++)
    if (vc < vT[i]) return pT[i - 1] + (pT[i] - pT[i - 1]) * (vc - vT[i - 1]) / (vT[i] - vT[i - 1]);
  return 100;
}

void fmtDuration(char *out, size_t n, uint32_t sec) {
  if (sec >= 3600) snprintf(out, n, "%lu:%02lu:%02lu", (unsigned long)(sec / 3600), (unsigned long)((sec / 60) % 60), (unsigned long)(sec % 60));
  else snprintf(out, n, "%02lu:%02lu", (unsigned long)(sec / 60), (unsigned long)(sec % 60));
}

// valid log file name: ride_NNN.csv, no paths
bool validLogName(const String &n) {
  return n.length() >= 9 && n.length() < 19 && n.startsWith("ride_") && n.endsWith(".csv") && n.indexOf('/') < 0;
}

// ============================== SD HELPERS ==================================
// Caller must NOT hold sdMutex.
void refreshFileList(char names[][20], uint32_t sizes[], int &count) {
  count = 0;
  if (!sdMounted) return;
  xSemaphoreTake(sdMutex, portMAX_DELAY);
  File root = SD.open("/");
  if (root) {
    File f = root.openNextFile();
    while (f && count < MAX_FILES) {
      String n = f.name();
      if (n.startsWith("/")) n = n.substring(1);
      if (!f.isDirectory() && validLogName(n)) {
        strncpy(names[count], n.c_str(), 19);
        names[count][19] = 0;
        sizes[count] = f.size();
        count++;
      }
      f.close();
      f = root.openNextFile();
    }
    root.close();
  }
  xSemaphoreGive(sdMutex);
  // simple sort by name (newest number last)
  for (int i = 0; i < count - 1; i++)
    for (int j = i + 1; j < count; j++)
      if (strcmp(names[i], names[j]) > 0) {
        char t[20]; strcpy(t, names[i]); strcpy(names[i], names[j]); strcpy(names[j], t);
        uint32_t z = sizes[i]; sizes[i] = sizes[j]; sizes[j] = z;
      }
}

// duration from first and last t_ms in the file, in seconds
uint32_t fileDurationS(const char *name) {
  if (!sdMounted) return 0;
  char path[24]; snprintf(path, sizeof(path), "/%s", name);
  uint32_t first = 0, last = 0;
  xSemaphoreTake(sdMutex, portMAX_DELAY);
  File f = SD.open(path);
  if (f) {
    String l1;
    while (f.available()) {                         // skip header line(s) to the first data row
      l1 = f.readStringUntil('\n');
      if (l1.length() && isdigit((unsigned char)l1[0])) break;
    }
    first = strtoul(l1.c_str(), nullptr, 10);
    size_t sz = f.size();
    if (sz > 200) f.seek(sz - 200);
    String tail = f.readString();
    tail.trim();
    int nl = tail.lastIndexOf('\n');
    String lastLine = nl >= 0 ? tail.substring(nl + 1) : tail;
    last = strtoul(lastLine.c_str(), nullptr, 10);
    f.close();
  }
  xSemaphoreGive(sdMutex);
  return last > first ? (last - first) / 1000 : 0;
}

bool deleteLog(const char *name) {
  if (!sdMounted || snap().logging) return false;
  char path[24]; snprintf(path, sizeof(path), "/%s", name);
  xSemaphoreTake(sdMutex, portMAX_DELAY);
  bool ok = SD.remove(path);
  xSemaphoreGive(sdMutex);
  return ok;
}

// ============================ IMU + BATTERY TASK ===========================
void imuTask(void *) {
  Wire.begin(I2C0_SDA, I2C0_SCL);
  Wire.setClock(400000);

  mpuWrite(0x6B, 0x80); vTaskDelay(pdMS_TO_TICKS(100));
  mpuWrite(0x6B, 0x01); vTaskDelay(pdMS_TO_TICKS(50));
  uint8_t who = mpuRead(0x75);
  bool imuOk = (who == 0x70 || who == 0x71 || who == 0x73);
  mpuWrite(0x1A, 0x04);   // gyro DLPF ~20 Hz (engine vibration is 50-150 Hz)
  mpuWrite(0x19, 9);      // 100 Hz
  mpuWrite(0x1B, 0x08);   // +-500 dps -> 65.5 LSB/dps
  mpuWrite(0x1C, 0x08);   // +-4 g     -> 8192 LSB/g
  mpuWrite(0x1D, 0x05);   // ACCEL_CONFIG2: accel DLPF ~10 Hz. On the MPU6500 the accel
                          // filter is separate; without this it ran at ~218 Hz and the
                          // engine vibration aliased straight into the lean angle.
  mpuWrite(0x37, 0x00);   // INT active high pulse
  mpuWrite(0x38, 0x01);   // data-ready interrupt

  Adafruit_INA219 ina(INA_ADDR);
  bool inaOk = ina.begin(&Wire);

  portENTER_CRITICAL(&stMux);
  st.imuOk = imuOk; st.inaOk = inaOk; st.calibrating = true; st.sessionStart = millis();
  portEXIT_CRITICAL(&stMux);

  // boot calibration (keep still): gyro bias + accelerometer scale
  float gb[3] = {0, 0, 0};
  double magSum = 0;
  int n = 0;
  int16_t a[3], g[3];
  uint32_t calStart = millis();
  while (n < 200 && millis() - calStart < 4000) {
    xSemaphoreTake(imuSem, pdMS_TO_TICKS(15));
    if (mpuReadRaw(a, g)) {
      for (int i = 0; i < 3; i++) gb[i] += g[i];
      float ax = a[0] / 8192.0f, ay = a[1] / 8192.0f, az = a[2] / 8192.0f;
      magSum += sqrtf(ax * ax + ay * ay + az * az);
      n++;
    }
  }
  if (n) {
    for (int i = 0; i < 3; i++) gb[i] /= n;
    float m = magSum / n;
    if (m > 0.8f && m < 1.25f) accScale = 1.0f / m;          // ignore if it was moved during calibration
  }

  Kalman kLean, kPitch;
  bool seeded = false;
  uint32_t lastUs = micros(), intHits = 0, loops = 0, lowSince = 0;
  float v = 0, mA = 0, soc = 0, mAh = 0;
  int div = 0, logCnt = 0;
  float vEma = 0, dvdt = 0;                 // speed (m/s) and its rate, for pitch correction
  int zeroN = 0;                            // Zero / level: averaging counter
  double zx = 0, zy = 0, zz = 0;

  portENTER_CRITICAL(&stMux); st.calibrating = false; portEXIT_CRITICAL(&stMux);

  for (;;) {
    if (xSemaphoreTake(imuSem, pdMS_TO_TICKS(20)) == pdTRUE) intHits++;
    loops++;
    if (!mpuReadRaw(a, g)) continue;

    uint32_t nowUs = micros();
    float dt = (nowUs - lastUs) * 1e-6f;
    lastUs = nowUs;
    if (dt <= 0 || dt > 0.1f) dt = 0.01f;

    float ac[3], gr[3];
    for (int i = 0; i < 3; i++) { ac[i] = a[i] / 8192.0f * accScale; gr[i] = (g[i] - gb[i]) / 65.5f; }
    float sF = S_FWD * ac[AX_FWD], sL = S_LAT * ac[AX_LAT], sU = S_UP * ac[AX_UP];   // sensor frame
    float qF = S_FWD * gr[AX_FWD], qL = S_LAT * gr[AX_LAT], qU = S_UP * gr[AX_UP];

    // ---- Zero / level: average 1 s of gravity (bike upright, still) = how the box is mounted
    if (reqZero && zeroN == 0) { zx = zy = zz = 0; }
    if (reqZero) {
      zx += sF; zy += sL; zz += sU;
      if (++zeroN >= 100) {
        mountRoll  = atan2f(zy, zz) * RAD_TO_DEG;
        mountPitch = atan2f(-zx, sqrtf(zy * zy + zz * zz)) * RAD_TO_DEG;
        saveZero();
        kLean.angle = 0; kPitch.angle = 0;
        zeroN = 0; reqZero = false;
      }
    }

    // ---- rotate sensor axes into bike axes (undo mount roll, then mount pitch)
    float cr = cosf(mountRoll * DEG_TO_RAD), sr = sinf(mountRoll * DEG_TO_RAD);
    float cp = cosf(mountPitch * DEG_TO_RAD), sp = sinf(mountPitch * DEG_TO_RAD);
    float y1 = sL * cr - sU * sr, z1 = sL * sr + sU * cr;
    float aF = sF * cp + z1 * sp, aL = y1, aU = -sF * sp + z1 * cp;
    y1 = qL * cr - qU * sr; z1 = qL * sr + qU * cr;
    float rR = qF * cp + z1 * sp, rP = y1, rY = -qF * sp + z1 * cp;

    // ---- vehicle speed from CAN (for the lean and pitch measurements)
    float kmh; bool canOk;
    portENTER_CRITICAL(&stMux); kmh = st.veh.kmh; canOk = st.veh.canOk; portEXIT_CRITICAL(&stMux);
    float vms = canOk ? kmh / 3.6f : 0;
    float vPrev = vEma;
    vEma += 0.05f * (vms - vEma);
    dvdt += 0.05f * ((vEma - vPrev) / dt - dvdt);

    float mag = sqrtf(aF * aF + aL * aL + aU * aU);
    float phiEst = kLean.angle * DEG_TO_RAD;

    // ---- LEAN measurement
    // Moving (CAN speed >= 12 km/h): lean from speed x turn rate, tan(lean) = v * yaw / g.
    //   Vibration and cornering force do not affect it.
    // Slow / stopped / no CAN: accelerometer, only when calm and close to 1 g.
    float leanMeas = 0, leanR = 0;
    bool leanUse = false;
    if (canOk && kmh >= 12.0f) {
      float yawW = rY * cosf(phiEst) + rP * sinf(phiEst);          // turn rate about true vertical
      leanMeas = atanf(-vms * yawW * DEG_TO_RAD / 9.81f) * RAD_TO_DEG;
      leanR = 4.0f; leanUse = true;
    } else if (fabsf(mag - 1.0f) < 0.05f && fabsf(rR) < 15 && fabsf(rY) < 15) {
      leanMeas = atan2f(aL, aU) * RAD_TO_DEG;
      leanR = 9.0f; leanUse = true;
    }

    // ---- PITCH measurement: accelerometer minus the bike's own speeding up / braking
    float aFc = aF - (canOk ? dvdt / 9.81f : 0);
    float pitchMeas = atan2f(-aFc, sqrtf(aL * aL + aU * aU)) * RAD_TO_DEG;
    bool pitchUse = fabsf(mag - 1.0f) < (canOk ? 0.15f : 0.05f) && fabsf(rP) < 20;

    if (!seeded) { kLean.angle = atan2f(aL, aU) * RAD_TO_DEG; kPitch.angle = pitchMeas; seeded = true; }
    float rawLean  = kLean.update(leanMeas, rR, dt, leanUse, leanR);
    float rawPitch = kPitch.update(pitchMeas, rP, dt, pitchUse, 9.0f);

    float lean  = LEAN_SIGN  * rawLean;
    float pitch = PITCH_SIGN * rawPitch;

    float phi = rawLean * DEG_TO_RAD, th = rawPitch * DEG_TO_RAD;
    float latG = LEAN_SIGN * -(aL * cosf(phi) - aU * sinf(phi));
    float lonG = aF + sinf(th);

    if (++div >= 10) {
      div = 0;
      if (inaOk) {
        v = ina.getBusVoltage_V() + ina.getShuntVoltage_mV() / 1000.0f;
        mA = ina.getCurrent_mA();
        mAh += mA * (0.1f / 3600.0f);
        float vBatt = v + (mA / 1000.0f) * WIRING_R_OHM;
        float newSoc = cellSoc((vBatt + (mA / 1000.0f) * PACK_R_OHM) / CELLS);
        soc = (soc == 0) ? newSoc : soc * 0.95f + newSoc * 0.05f;
      }
      float vBattNow = v + (mA / 1000.0f) * WIRING_R_OHM;
      bool present = v > V_PRESENT;
      if (present && vBattNow < V_CUTOFF) {
        if (!lowSince) lowSince = millis();
        if (millis() - lowSince > 30000) reqShutdown = true;
      } else lowSince = 0;

      portENTER_CRITICAL(&stMux);
      st.battPresent = present;
      st.lowBatt = present && vBattNow < V_WARN;
      st.soc = present ? soc : 0;
      st.mAh = mAh;
      st.intOk = intHits > loops / 2;
      portEXIT_CRITICAL(&stMux);
    }

    Sample s;
    s.t = millis(); s.lean = lean; s.pitch = pitch;
    s.aLon = lonG; s.aLat = latG; s.aUp = aU;
    s.rRoll = rR; s.rPitch = rP; s.rYaw = rY;
    s.v = v; s.mA = mA; s.mark = markCount;

    float gH = sqrtf(lonG * lonG + latG * latG);
    portENTER_CRITICAL(&stMux);
    s.rpm = st.veh.rpm; s.kmh = st.veh.kmh; s.gear = st.veh.gear;
    s.cool = st.veh.cool; s.load = st.veh.load; s.cam = st.camRec ? 1 : 0;
    st.s = s;
    if (reqResetSession) {
      st.peakL = st.peakR = st.peakG = st.peakAcc = st.peakBrake = 0;
      st.topKmh = st.maxRpm = st.distM = 0; st.maxCool = -100;
      st.sessionStart = millis();
      reqResetSession = false;
    }
    if (lean < -st.peakL) st.peakL = -lean;
    if (lean >  st.peakR) st.peakR =  lean;
    if (gH > st.peakG) st.peakG = gH;
    if (lonG > st.peakAcc) st.peakAcc = lonG;
    if (-lonG > st.peakBrake) st.peakBrake = -lonG;
    bool logging = st.logging;
    portEXIT_CRITICAL(&stMux);

    if (logging) {
      if (++logCnt >= LOG_DIV[cfg.logRate]) { logCnt = 0; xQueueSend(logQ, &s, 0); }
    } else logCnt = 0;
  }
}

// ================================ LOG TASK ==================================
void logTask(void *) {
  sdSPI.begin(SD_SCK, SD_MISO, SD_MOSI, SD_CS);
  xSemaphoreTake(sdMutex, portMAX_DELAY);
  sdMounted = SD.begin(SD_CS, sdSPI, 20000000);
  xSemaphoreGive(sdMutex);
  portENTER_CRITICAL(&stMux); st.sdOk = sdMounted; portEXIT_CRITICAL(&stMux);

  File f;
  uint32_t lastFlush = millis(), lines = 0;
  Sample s;

  for (;;) {
    if (reqLogToggle) {
      reqLogToggle = false;
      xSemaphoreTake(sdMutex, portMAX_DELAY);
      if (f) {
        f.close();
        portENTER_CRITICAL(&stMux); st.logging = false; portEXIT_CRITICAL(&stMux);
      } else {
        if (!sdMounted) sdMounted = SD.begin(SD_CS, sdSPI, 20000000);
        if (sdMounted) {
          char name[24];
          for (int i = 1; i < 1000; i++) {
            snprintf(name, sizeof(name), "/ride_%03d.csv", i);
            if (!SD.exists(name)) break;
          }
          f = SD.open(name, FILE_WRITE);
          if (f) {
            f.println("t_ms,lean_deg,pitch_deg,a_lon_g,a_lat_g,a_up_g,roll_dps,pitch_dps,yaw_dps,pack_V,pack_mA,"
                      "rpm,speed_kmh,gear,coolant_C,load_raw,cam,mark");
            lines = 0;
            portENTER_CRITICAL(&stMux);
            st.logging = true; st.logLines = 0; st.logStart = millis();
            strncpy(st.file, name + 1, sizeof(st.file) - 1); st.file[sizeof(st.file) - 1] = 0;
            portEXIT_CRITICAL(&stMux);
          }
        }
        portENTER_CRITICAL(&stMux); st.sdOk = sdMounted; portEXIT_CRITICAL(&stMux);
      }
      xSemaphoreGive(sdMutex);
    }

    if (xQueueReceive(logQ, &s, pdMS_TO_TICKS(f ? 20 : 100)) == pdTRUE) {
      if (f) {
        xSemaphoreTake(sdMutex, portMAX_DELAY);
        do {
          f.printf("%lu,%.2f,%.2f,%.3f,%.3f,%.3f,%.1f,%.1f,%.1f,%.2f,%.0f,%.0f,%.1f,%d,",
                   (unsigned long)s.t, s.lean, s.pitch, s.aLon, s.aLat, s.aUp,
                   s.rRoll, s.rPitch, s.rYaw, s.v, s.mA, s.rpm, s.kmh, s.gear);
          if (s.cool > -100) f.print(s.cool);              // empty field = no data
          f.print(',');
          if (s.load >= 0) f.print(s.load);
          f.printf(",%u,%u\n", s.cam, s.mark);
          lines++;
        } while (xQueueReceive(logQ, &s, 0) == pdTRUE);
        xSemaphoreGive(sdMutex);
      }
    }

    if (f && millis() - lastFlush > 1000) {
      xSemaphoreTake(sdMutex, portMAX_DELAY);
      f.flush();
      xSemaphoreGive(sdMutex);
      lastFlush = millis();
      portENTER_CRITICAL(&stMux); st.logLines = lines; portEXIT_CRITICAL(&stMux);
    }

    if (reqShutdown && !logClosed) {
      xSemaphoreTake(sdMutex, portMAX_DELAY);
      if (f) f.close();
      xSemaphoreGive(sdMutex);
      portENTER_CRITICAL(&stMux); st.logging = false; portEXIT_CRITICAL(&stMux);
      logClosed = true;
    }
  }
}

// ================================ CAN TASK ==================================
// Listen-only: reads the bike's broadcasts, never sends or acknowledges.
int8_t gearFromRatio(float rpm, float kmh) {
  if (rpm < 1500 || kmh < 3) return 0;        // near idle while rolling = clutch in
  float r = rpm / kmh, best = 1e9f;
  int bi = 0;
  for (int i = 0; i < 6; i++) {
    float d = fabsf(logf(r / GEAR_K[i]));
    if (d < best) { best = d; bi = i; }
  }
  return best < GEAR_TOL ? bi + 1 : 0;
}

void canTask(void *) {
  vTaskDelay(pdMS_TO_TICKS(1500));                     // let power settle after boot
  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX, CAN_RX, TWAI_MODE_LISTEN_ONLY);
  g.rx_queue_len = 64;                                 // bus carries ~1000 frames/s
  twai_timing_config_t t = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  bool ok = (twai_driver_install(&g, &t, &f) == ESP_OK) && (twai_start() == ESP_OK);
  canReady = ok;
  if (!ok) vTaskDelete(nullptr);                       // CAN shows "off" in System info

  float rpm = 0, kmh = 0;
  int16_t cool = -100, load = -1;
  int8_t gear = 0, cand = 0;
  uint32_t tRpm = 0, tSpd = 0, tEng = 0, tAny = 0;
  uint32_t lastTick = millis(), candSince = 0, slowSince = 0, lastStat = 0, missSince = 0;
  float kmhHist[20] = {0};                           // last 1 s of speed (20 Hz), for "slowing down"
  int histIdx = 0;
  uint32_t frames = 0, errors = 0;

  for (;;) {
    twai_message_t m;
    if (twai_receive(&m, pdMS_TO_TICKS(10)) == ESP_OK) {
      frames++;
      uint32_t now = millis();
      tAny = now;
      if (!m.extd && !m.rtr) {
        if (m.identifier == ID_RPM && m.data_length_code >= 2) {
          rpm = ((m.data[0] << 8) | m.data[1]) / RPM_DIV; tRpm = now;
        } else if (m.identifier == ID_SPEED && m.data_length_code >= 2) {
          kmh = (m.data[0] | (m.data[1] << 8)) / SPEED_DIV; tSpd = now;
        } else if (m.identifier == ID_ENG && m.data_length_code >= 4) {
          cool = (int16_t)m.data[0] - 100; load = m.data[3]; tEng = now;
        }
      }
    }

    uint32_t now = millis();
    if (now - lastTick < 50) continue;                 // derived values at 20 Hz
    float dt = (now - lastTick) / 1000.0f;
    lastTick = now;

    if (now - tRpm > 1000) rpm = 0;
    if (now - tSpd > 1000) kmh = 0;
    if (now - tEng > 3000) { cool = -100; load = -1; }

    // gear rules:
    //  - a gear must be seen for 250 ms before it is shown
    //  - no upshift while slowing down (clutch-in downshifts briefly look like a higher gear)
    //  - no match while rolling (clutch in / mid-shift): hold the last gear for 1.5 s, then "-"
    //  - stopped for 1 s: "-"
    float slope = kmh - kmhHist[histIdx];              // km/h change over the last 1 s
    kmhHist[histIdx] = kmh; histIdx = (histIdx + 1) % 20;
    if (kmh < 3) {
      if (!slowSince) slowSince = now;
      if (now - slowSince > 1000) gear = 0;
      cand = 0; candSince = now; missSince = 0;
    } else {
      slowSince = 0;
      int8_t c = gearFromRatio(rpm, kmh);
      if (c && gear && c > gear && slope < -3.0f) c = 0;
      if (c != cand) { cand = c; candSince = now; }
      if (cand) {
        missSince = 0;
        if (cand != gear && now - candSince >= 250) gear = cand;
      } else {
        if (!missSince) missSince = now;
        if (now - missSince >= 1500) gear = 0;
      }
    }

    if (now - lastStat > 1000) {
      lastStat = now;
      twai_status_info_t s;
      if (twai_get_status_info(&s) == ESP_OK) errors = s.rx_missed_count + s.bus_error_count;
    }

    portENTER_CRITICAL(&stMux);
    st.veh.canOk = tAny && (now - tAny < 1000);
    st.veh.rpm = rpm; st.veh.kmh = kmh; st.veh.gear = gear;
    st.veh.cool = cool; st.veh.load = load;
    st.veh.frames = frames; st.veh.errors = errors;
    st.distM += kmh / 3.6f * dt;
    if (kmh > st.topKmh) st.topKmh = kmh;
    if (rpm > st.maxRpm) st.maxRpm = rpm;
    if (cool > st.maxCool) st.maxCool = cool;
    portEXIT_CRITICAL(&stMux);
  }
}

// ============================== CAMERA TASK =================================
// DJI R SDK over Bluetooth LE (service FFF0, notify FFF4, write FFF5).
// Frame: AA | len(10 bit) | cmdType | enc | res x3 | seq | CRC16 | set | id | data | CRC32
// CRC16: reflected poly 0xA001, init 0x3AA3. CRC32: reflected 0xEDB88320, init 0x3AA3.
const uint32_t CAM_DEVICE_ID = 0x12345678;          // same id DJI's own demo uses
StreamBufferHandle_t camRx = nullptr;
BLEAdvertisedDevice *camFound = nullptr;
volatile bool camScanHit = false;
uint16_t camSeq = 1;
uint8_t djiBuf[320];
uint16_t djiHave = 0;

uint16_t djiCrc16(const uint8_t *d, size_t n) {
  uint16_t c = 0x3AA3;
  while (n--) { c ^= *d++; for (int k = 0; k < 8; k++) c = (c & 1) ? (c >> 1) ^ 0xA001 : c >> 1; }
  return c;
}
uint32_t djiCrc32(const uint8_t *d, size_t n) {
  uint32_t c = 0x3AA3;
  while (n--) { c ^= *d++; for (int k = 0; k < 8; k++) c = (c & 1) ? (c >> 1) ^ 0xEDB88320UL : c >> 1; }
  return c;
}

class CamScanCb : public BLEAdvertisedDeviceCallbacks {
  void onResult(BLEAdvertisedDevice dev) {
    if (camScanHit || !dev.haveManufacturerData()) return;
    auto md = dev.getManufacturerData();
    // DJI camera advert: manufacturer bytes 0,1,4 = AA 08 .. .. FA
    if (md.length() >= 5 && (uint8_t)md[0] == 0xAA && (uint8_t)md[1] == 0x08 && (uint8_t)md[4] == 0xFA) {
      camFound = new BLEAdvertisedDevice(dev);
      camScanHit = true;
      BLEDevice::getScan()->stop();
    }
  }
};

void camNotify(BLERemoteCharacteristic *, uint8_t *data, size_t len, bool) {
  if (camRx) xStreamBufferSend(camRx, data, len, 0);
}

void djiSend(BLERemoteCharacteristic *w, uint8_t cmdType, uint8_t set, uint8_t id,
             const uint8_t *pl, uint16_t plLen, uint16_t seq, bool withResp) {
  uint8_t f[96];
  uint16_t n = 18 + plLen;                              // 12 header + 2 cmd + data + 4 CRC32
  if (n > sizeof(f)) return;
  f[0] = 0xAA; f[1] = n & 0xFF; f[2] = (n >> 8) & 0x03;
  f[3] = cmdType; f[4] = 0; f[5] = f[6] = f[7] = 0;
  f[8] = seq & 0xFF; f[9] = seq >> 8;
  uint16_t c16 = djiCrc16(f, 10);
  f[10] = c16 & 0xFF; f[11] = c16 >> 8;
  f[12] = set; f[13] = id;
  memcpy(f + 14, pl, plLen);
  uint32_t c32 = djiCrc32(f, 14 + plLen);
  memcpy(f + 14 + plLen, &c32, 4);                      // little-endian
  w->writeValue(f, n, withResp);
}

// Waits up to waitMs for the next valid frame from the camera.
bool djiPoll(DjiFrame &fr, uint32_t waitMs) {
  uint32_t t0 = millis();
  for (;;) {
    while (djiHave && djiBuf[0] != 0xAA) { djiHave--; memmove(djiBuf, djiBuf + 1, djiHave); }
    if (djiHave >= 12) {
      uint16_t n = (djiBuf[1] | (djiBuf[2] << 8)) & 0x3FF;
      bool hdrOk = n >= 18 && n <= sizeof(djiBuf) &&
                   djiCrc16(djiBuf, 10) == (uint16_t)(djiBuf[10] | (djiBuf[11] << 8));
      if (!hdrOk) { djiHave--; memmove(djiBuf, djiBuf + 1, djiHave); continue; }
      if (djiHave >= n) {
        uint32_t c; memcpy(&c, djiBuf + n - 4, 4);
        bool ok = djiCrc32(djiBuf, n - 4) == c;
        if (ok) {
          fr.cmdType = djiBuf[3];
          fr.seq = djiBuf[8] | (djiBuf[9] << 8);
          fr.cmdSet = djiBuf[12]; fr.cmdId = djiBuf[13];
          fr.len = n - 18;
          if (fr.len > sizeof(fr.payload)) fr.len = sizeof(fr.payload);
          memcpy(fr.payload, djiBuf + 14, fr.len);
        }
        djiHave -= n; memmove(djiBuf, djiBuf + n, djiHave);
        if (ok) return true;
        continue;
      }
    }
    int32_t left = (int32_t)waitMs - (int32_t)(millis() - t0);
    if (djiHave >= sizeof(djiBuf)) djiHave = 0;           // garbage guard
    size_t got = xStreamBufferReceive(camRx, djiBuf + djiHave, sizeof(djiBuf) - djiHave,
                                      left > 0 ? pdMS_TO_TICKS(left < 50 ? left : 50) : 0);
    djiHave += got;
    if (!got && left <= 0) return false;
  }
}

void camSetState(uint8_t s) {
  portENTER_CRITICAL(&stMux);
  st.camState = s;
  if (s != CAM_READY) st.camRec = false;
  portEXIT_CRITICAL(&stMux);
}

void camTask(void *) {
  vTaskDelay(pdMS_TO_TICKS(5000));                     // start after WiFi is up
  camRx = xStreamBufferCreate(1024, 1);
  BLEDevice::init("TelemetryV2");
  BLEDevice::setMTU(500);
  BLEScan *scan = BLEDevice::getScan();
  scan->setAdvertisedDeviceCallbacks(new CamScanCb());
  scan->setActiveScan(true);
  scan->setInterval(160);
  scan->setWindow(80);
  BLEClient *cl = BLEDevice::createClient();
  uint8_t mac[6];
  esp_read_mac(mac, ESP_MAC_BT);
  bool camOwnsLog = false, wasRec = false;
  DjiFrame fr;

  for (;;) {
    // 1. find a DJI camera
    camSetState(CAM_SCAN);
    camScanHit = false;
    if (camFound) { delete camFound; camFound = nullptr; }
    scan->start(4, false);
    scan->clearResults();
    if (!camScanHit || !camFound) { vTaskDelay(pdMS_TO_TICKS(1000)); continue; }

    // 2. Bluetooth link
    camSetState(CAM_LINK);
    if (!cl->connect(camFound)) { vTaskDelay(pdMS_TO_TICKS(2000)); continue; }
    BLERemoteService *svc = cl->getService(BLEUUID((uint16_t)0xFFF0));
    BLERemoteCharacteristic *nCh = svc ? svc->getCharacteristic(BLEUUID((uint16_t)0xFFF4)) : nullptr;
    BLERemoteCharacteristic *wCh = svc ? svc->getCharacteristic(BLEUUID((uint16_t)0xFFF5)) : nullptr;
    if (!nCh || !wCh || !nCh->canNotify()) { cl->disconnect(); vTaskDelay(pdMS_TO_TICKS(2000)); continue; }
    xStreamBufferReset(camRx);
    djiHave = 0;
    nCh->registerForNotify(camNotify);
    vTaskDelay(pdMS_TO_TICKS(300));

    // 3. pairing handshake (camera shows a prompt the first time: accept it on the camera)
    camSetState(CAM_PAIR);
    uint8_t req[33] = {0};
    uint32_t did = CAM_DEVICE_ID;
    memcpy(req, &did, 4);
    req[4] = 6;                                         // MAC length
    memcpy(req + 5, mac, 6);
    req[26] = 0;                                        // verify_mode 0: camera decides from its pairing history
    uint16_t code = esp_random() % 10000;
    req[27] = code & 0xFF; req[28] = code >> 8;
    djiSend(wCh, 0x02, 0x00, 0x19, req, sizeof(req), camSeq++, true);

    bool paired = false;
    uint32_t t0 = millis();
    while (millis() - t0 < 30000 && cl->isConnected()) {
      if (!djiPoll(fr, 200)) continue;
      if (fr.cmdSet != 0x00 || fr.cmdId != 0x19) continue;
      if (fr.cmdType & 0x20) {                          // camera's reply to our request
        if (fr.len >= 5 && fr.payload[4] != 0) break;   // non-zero = refused
        continue;
      }
      if (fr.len >= 29 && fr.payload[26] == 2) {        // camera's own request = the verdict
        uint16_t vd = fr.payload[27] | (fr.payload[28] << 8);
        if (vd == 0) {
          uint8_t ack[9] = {0};
          memcpy(ack, &did, 4);                         // ret_code 0, camera number 0
          djiSend(wCh, 0x20, 0x00, 0x19, ack, sizeof(ack), fr.seq, false);
          paired = true;
        }
        break;
      }
    }
    if (!paired) { cl->disconnect(); vTaskDelay(pdMS_TO_TICKS(3000)); continue; }

    // 4. status push: every 0.5 s plus one on every change
    vTaskDelay(pdMS_TO_TICKS(200));
    uint8_t sub[6] = {3, 20, 0, 0, 0, 0};
    djiSend(wCh, 0x00, 0x1D, 0x05, sub, sizeof(sub), camSeq++, false);
    camSetState(CAM_READY);
    uint32_t lastPush = millis();

    // 5. follow the camera's record state
    while (cl->isConnected()) {
      if (djiPoll(fr, 200) && fr.cmdSet == 0x1D && fr.cmdId == 0x02 && fr.len >= 7) {
        lastPush = millis();
        uint8_t mode = fr.payload[0], status = fr.payload[1];
        bool rec = (status == 0x03) && (mode != 0x05);  // 3 = recording; mode 5 = photo
        int8_t batt = fr.len >= 38 ? (int8_t)fr.payload[37] : -1;
        uint16_t rt = fr.payload[5] | (fr.payload[6] << 8);
        portENTER_CRITICAL(&stMux);
        st.camRec = rec; st.camBatt = batt; st.camRecTime = rt;
        bool logging = st.logging;
        portEXIT_CRITICAL(&stMux);
        if (rec && !wasRec && !logging) { reqLogToggle = true; camOwnsLog = true; }
        if (!rec && wasRec) {
          if (logging && camOwnsLog) reqLogToggle = true;
          camOwnsLog = false;
        }
        wasRec = rec;
      }
      if (millis() - lastPush > 5000) { cl->disconnect(); break; }   // camera went quiet
    }

    // link lost (camera off / out of range): close a camera-started log
    if (wasRec && camOwnsLog && snap().logging) reqLogToggle = true;
    camOwnsLog = false; wasRec = false;
    camSetState(CAM_SCAN);
    vTaskDelay(pdMS_TO_TICKS(2000));
  }
}

// ================================= UI ======================================
volatile int ladderMv = 0;           // last ladder reading, shown in System info and on the web page
volatile uint8_t btnNow = B_NONE;    // button currently seen (after debounce)

Btn readLadder() {
  long sum = 0;
  for (int i = 0; i < 4; i++) sum += analogReadMilliVolts(NAV_ADC);
  int mv = sum / 4;
  ladderMv = mv;
  if (mv < 550)  return B_UP;
  if (mv < 1375) return B_DOWN;
  if (mv < 1815) return B_LEFT;
  if (mv < 2090) return B_RIGHT;
  if (mv < 2750) return B_OK;
  return B_NONE;
}

void setBrightness(uint8_t lv) {
  oled.ssd1306_command(SSD1306_SETCONTRAST);
  oled.ssd1306_command(BRIGHT_LV[lv]);
}

// draws a scrolling list with 5 visible rows below the title bar
void drawList(const char *title, char lines[][22], int count, int cursor) {
  oled.setTextSize(1);
  oled.setCursor(0, 0); oled.print(title);
  oled.drawFastHLine(0, 9, 128, SSD1306_WHITE);
  int top = cursor - 2;
  if (top > count - 5) top = count - 5;
  if (top < 0) top = 0;
  for (int i = 0; i < 5 && top + i < count; i++) {
    int y = 12 + i * 10;
    if (top + i == cursor) { oled.fillRect(0, y - 1, 128, 10, SSD1306_WHITE); oled.setTextColor(SSD1306_BLACK); }
    oled.setCursor(2, y); oled.print(lines[top + i]);
    oled.setTextColor(SSD1306_WHITE);
  }
  if (count > 5) {                                   // scroll bar
    int h = 50 * 5 / count, y = 11 + (50 - h) * top / (count - 5);
    oled.drawFastVLine(127, y, h, SSD1306_WHITE);
  }
}

void drawStatusBar(const State &c, int page) {
  oled.setTextSize(1);
  oled.setCursor(0, 0);
  if (c.battPresent) oled.printf("%3.0f%%", c.soc); else oled.print("USB ");
  if (c.lowBatt && (millis() / 500) % 2) oled.print("!");
  oled.setCursor(36, 0); oled.print(c.logging ? "REC" : (c.sdOk ? "SD" : "noSD"));
  oled.setCursor(66, 0);
  if (c.wifiUp) oled.printf("W%d", c.clients); else oled.print("W-");
  oled.setCursor(82, 0); oled.print(c.veh.canOk ? "CAN" : "---");
  // camera: CAM = linked, inverted CAM = camera recording, ... = searching
  if (c.camState == CAM_READY) {
    if (c.camRec) { oled.fillRect(104, 0, 20, 8, SSD1306_WHITE); oled.setTextColor(SSD1306_BLACK); }
    oled.setCursor(105, 0); oled.print("CAM");
    oled.setTextColor(SSD1306_WHITE);
  } else if (c.camState != CAM_OFF) {
    oled.setCursor(105, 0); oled.print((millis() / 400) % 2 ? "c.." : "c. ");
  }
  (void)page;
  oled.drawFastHLine(0, 9, 128, SSD1306_WHITE);
}

void uiTask(void *) {
  vTaskDelay(pdMS_TO_TICKS(500));
  Wire1.begin(I2C1_SDA, I2C1_SCL);
  Wire1.setClock(400000);
  bool oledOk = oled.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR);
  oled.setTextColor(SSD1306_WHITE);
  oled.setTextWrap(false);
  if (oledOk) {
    setBrightness(cfg.bright);
    oled.clearDisplay();
    oled.setTextSize(2); oled.setCursor(4, 12); oled.print("TELEMETRY");
    oled.setTextSize(1); oled.setCursor(40, 40); oled.print("V2  OS 2.1");
    oled.display();
  }
  vTaskDelay(pdMS_TO_TICKS(1200));

  for (int i = 0; i < 10; i++) pinMode(PORT3_PINS[i], INPUT);
  for (int i = 0; i < 5; i++)  pinMode(PORT5_INT[i], INPUT);

  Screen scr = SCR_HOME;
  int homePage = 0, menuCur = 0, setCur = 0, fileCur = 0, portCur = 0, sysCur = 0;
  char lines[32][22];
  uint32_t fileDur = 0;
  uint8_t i2cFound[16]; int i2cCount = 0; uint32_t lastScan = 0;

  Btn held = B_NONE, stable = B_NONE, lastRaw = B_NONE;
  int sameCount = 0;
  uint32_t pressAt = 0, lastInput = millis(), lastDraw = 0, toastUntil = 0;
  bool longFired = false, screenOn = true, swallow = false;
  char toast[22] = "";

  auto showToast = [&](const char *m) { strncpy(toast, m, sizeof(toast) - 1); toast[sizeof(toast) - 1] = 0; toastUntil = millis() + 1500; };

  const char *MENU[] = {"Reset session", "Zero / level", "Start/stop logging", "Ride logs", "Port monitor", "Settings", "System info"};
  const int MENU_N = 7;
  const int SET_N = 7;

  for (;;) {
    // ---------------- buttons: debounce + short/long ----------------
    Btn raw = readLadder();
    if (digitalRead(BTN_SC) == LOW) raw = B_SC;
    sameCount = (raw == lastRaw) ? sameCount + 1 : 0;
    lastRaw = raw;
    if (sameCount >= 2) stable = raw;
    btnNow = stable;

    Btn shortEv = B_NONE, longEv = B_NONE;
    if (stable != held) {
      if (held == B_NONE && stable != B_NONE) {        // new press
        lastInput = millis();
        if (!screenOn) {                               // wake only, swallow this press
          screenOn = true; swallow = true;
          if (oledOk) oled.ssd1306_command(SSD1306_DISPLAYON);
        }
      }
      if (held != B_NONE && !longFired && !swallow) shortEv = held;
      if (stable == B_NONE) swallow = false;
      held = stable; pressAt = millis(); longFired = false;
    } else if (held != B_NONE && !longFired && !swallow && millis() - pressAt > 800) {
      longFired = true; longEv = held;
    }

    // ---------------- global actions ----------------
    if (shortEv == B_SC) { markCount = markCount + 1; char m[22]; snprintf(m, sizeof(m), "MARK %u", markCount); showToast(m); }
    if (longEv == B_SC)  { State c = snap(); reqLogToggle = true; showToast(c.logging ? "LOG STOP" : "LOG START"); }

    // ---------------- per-screen actions ----------------
    switch (scr) {
      case SCR_HOME:
        if (shortEv == B_LEFT)  homePage = (homePage + 4) % 5;
        if (shortEv == B_RIGHT) homePage = (homePage + 1) % 5;
        if (shortEv == B_UP   && cfg.bright < 4) { cfg.bright++; setBrightness(cfg.bright); saveSettings(); }
        if (shortEv == B_DOWN && cfg.bright > 0) { cfg.bright--; setBrightness(cfg.bright); saveSettings(); }
        if (shortEv == B_OK)  { scr = SCR_MENU; menuCur = 0; }
        if (longEv == B_OK)   { reqZero = true; showToast("ZEROED"); }
        break;

      case SCR_MENU:
        if (shortEv == B_UP)   menuCur = (menuCur + MENU_N - 1) % MENU_N;
        if (shortEv == B_DOWN) menuCur = (menuCur + 1) % MENU_N;
        if (shortEv == B_LEFT) scr = SCR_HOME;
        if (shortEv == B_OK) {
          if (menuCur == 0) { reqResetSession = true; showToast("SESSION RESET"); scr = SCR_HOME; }
          if (menuCur == 1) { reqZero = true; showToast("ZEROED"); scr = SCR_HOME; }
          if (menuCur == 2) { State c = snap(); reqLogToggle = true; showToast(c.logging ? "LOG STOP" : "LOG START"); scr = SCR_HOME; }
          if (menuCur == 3) { refreshFileList(fileNames, fileSizes, fileCount); fileCur = fileCount ? fileCount - 1 : 0; scr = SCR_FILES; }
          if (menuCur == 4) { portCur = 0; lastScan = 0; scr = SCR_PORTS; }
          if (menuCur == 5) { setCur = 0; scr = SCR_SETTINGS; }
          if (menuCur == 6) { sysCur = 0; scr = SCR_SYSINFO; }
        }
        break;

      case SCR_SETTINGS:
        if (shortEv == B_UP)   setCur = (setCur + SET_N - 1) % SET_N;
        if (shortEv == B_DOWN) setCur = (setCur + 1) % SET_N;
        if (shortEv == B_LEFT) scr = SCR_MENU;
        if (shortEv == B_OK) {
          if (setCur == 0) { cfg.bright = (cfg.bright + 1) % 5; setBrightness(cfg.bright); }
          if (setCur == 1) { cfg.scrTimeout = (cfg.scrTimeout + 1) % 4; }
          if (setCur == 2) { cfg.wifiOn = !cfg.wifiOn; reqWifiApply = true; }
          if (setCur == 3) { if (!snap().logging) cfg.logRate = (cfg.logRate + 1) % 4; else showToast("STOP LOG FIRST"); }
          if (setCur == 4) { cfg.camLink = !cfg.camLink; showToast("RESTART TO APPLY"); }
          if (setCur == 6) { scr = SCR_MENU; }
          if (setCur <= 4) saveSettings();
        }
        break;

      case SCR_FILES:
        if (shortEv == B_UP && fileCount)   fileCur = (fileCur + fileCount - 1) % fileCount;
        if (shortEv == B_DOWN && fileCount) fileCur = (fileCur + 1) % fileCount;
        if (shortEv == B_LEFT) scr = SCR_MENU;
        if (shortEv == B_OK && fileCount) { fileDur = fileDurationS(fileNames[fileCur]); scr = SCR_FILEINFO; }
        break;

      case SCR_FILEINFO:
        if (shortEv == B_LEFT) scr = SCR_FILES;
        if (shortEv == B_OK) {
          if (snap().logging) showToast("STOP LOG FIRST");
          else scr = SCR_CONFIRM;
        }
        break;

      case SCR_CONFIRM:
        if (shortEv == B_LEFT) scr = SCR_FILEINFO;
        if (shortEv == B_OK) {
          showToast(deleteLog(fileNames[fileCur]) ? "DELETED" : "DELETE FAILED");
          refreshFileList(fileNames, fileSizes, fileCount);
          if (fileCur >= fileCount) fileCur = fileCount ? fileCount - 1 : 0;
          scr = SCR_FILES;
        }
        break;

      case SCR_PORTS:
        if (shortEv == B_UP && portCur > 0) portCur--;
        if (shortEv == B_DOWN) portCur++;
        if (shortEv == B_LEFT) scr = SCR_MENU;
        break;

      case SCR_SYSINFO:
        if (shortEv == B_UP && sysCur > 0) sysCur--;
        if (shortEv == B_DOWN) sysCur++;
        if (shortEv == B_LEFT) scr = SCR_MENU;
        break;
    }

    if (reqBright) { reqBright = false; if (oledOk) setBrightness(cfg.bright); }

    // ---------------- screen timeout ----------------
    uint16_t tmo = TIMEOUT_S[cfg.scrTimeout];
    if (screenOn && tmo && millis() - lastInput > (uint32_t)tmo * 1000 && !reqShutdown) {
      screenOn = false;
      if (oledOk) oled.ssd1306_command(SSD1306_DISPLAYOFF);
    }

    // ---------------- low-battery shutdown ----------------
    if (reqShutdown && logClosed) {
      if (oledOk) {
        oled.ssd1306_command(SSD1306_DISPLAYON);
        oled.clearDisplay();
        oled.setTextSize(2); oled.setCursor(4, 8);  oled.print("BATT LOW");
        oled.setCursor(4, 34); oled.print("SWITCH OFF");
        oled.display();
      }
      vTaskDelay(pdMS_TO_TICKS(4000));
      if (oledOk) { oled.clearDisplay(); oled.display(); oled.ssd1306_command(SSD1306_DISPLAYOFF); }
      rtc_gpio_pullup_en((gpio_num_t)BTN_SC);
      rtc_gpio_pulldown_dis((gpio_num_t)BTN_SC);
      esp_sleep_enable_ext0_wakeup((gpio_num_t)BTN_SC, 0);
      esp_deep_sleep_start();
    }

    // ---------------- draw at 10 Hz ----------------
    if (oledOk && screenOn && millis() - lastDraw >= 100) {
      lastDraw = millis();
      State c = snap();
      oled.clearDisplay();
      oled.setTextSize(1);
      oled.setTextColor(SSD1306_WHITE);
      char tbuf[16];

      if (scr == SCR_HOME) {
        drawStatusBar(c, homePage);
        if (c.calibrating) {
          oled.setTextSize(2); oled.setCursor(4, 24); oled.print("KEEP STILL");
        } else if (homePage == 0) {                              // DASH
          bool live = c.veh.canOk;
          oled.setTextSize(3); oled.setCursor(0, 13);
          if (live) oled.printf("%3.0f", c.veh.kmh); else oled.print("---");
          oled.setTextSize(1); oled.setCursor(56, 13); oled.print("km/h");
          oled.setCursor(56, 25);
          if (c.veh.cool > -100) oled.printf("%3dC", c.veh.cool); else oled.print(" --C");
          oled.setCursor(56, 34);
          if (c.logging) oled.print("REC");
          oled.drawRect(98, 11, 30, 30, SSD1306_WHITE);           // gear box
          oled.setTextSize(3); oled.setCursor(105, 15);
          if (live && c.veh.gear > 0) oled.print((int)c.veh.gear); else oled.print("-");
          int bw = live ? constrain((int)(c.veh.rpm / RPM_MAX_BAR * 126), 0, 126) : 0;
          oled.drawRect(0, 42, 128, 6, SSD1306_WHITE);            // rpm bar
          oled.fillRect(1, 43, bw, 4, SSD1306_WHITE);
          oled.setTextSize(1);
          oled.setCursor(0, 50);
          if (live) oled.printf("%5.0f rpm", c.veh.rpm); else oled.print("no CAN data");
          oled.setCursor(66, 50); oled.printf("lean %c%2.0f", c.s.lean >= 0 ? 'R' : 'L', fabsf(c.s.lean));
          oled.setCursor(0, 57); oled.printf("trip %5.1f km", c.distM / 1000.0f);
          oled.setCursor(84, 57); oled.printf("top %3.0f", c.topKmh);
        } else if (homePage == 1) {                              // LEAN
          oled.setTextSize(3); oled.setCursor(4, 14);
          oled.printf("%c%2.0f", c.s.lean >= 0 ? 'R' : 'L', fabsf(c.s.lean));
          oled.setTextSize(1);
          oled.setCursor(80, 14); oled.printf("L%3.0f", c.peakL);
          oled.setCursor(80, 24); oled.printf("R%3.0f", c.peakR);
          oled.setCursor(80, 34); oled.printf("G%4.2f", c.peakG);
          fmtDuration(tbuf, sizeof(tbuf), (millis() - c.sessionStart) / 1000);
          oled.setCursor(0, 44); oled.printf("pitch %+5.1f  %s", c.s.pitch, tbuf);
          oled.setCursor(0, 55); oled.printf("lat %+4.2f lon %+4.2f", c.s.aLat, c.s.aLon);
        } else if (homePage == 2) {                              // G-METER
          const int cx = 31, cy = 37, r = 26;
          oled.drawCircle(cx, cy, r, SSD1306_WHITE);
          oled.drawCircle(cx, cy, r / 1.5f, SSD1306_WHITE);
          oled.drawFastHLine(cx - r, cy, 2 * r, SSD1306_WHITE);
          oled.drawFastVLine(cx, cy - r, 2 * r, SSD1306_WHITE);
          int dx = constrain((int)( c.s.aLat / 1.5f * r), -r, r);
          int dy = constrain((int)(-c.s.aLon / 1.5f * r), -r, r);
          oled.fillCircle(cx + dx, cy + dy, 3, SSD1306_WHITE);
          oled.setCursor(66, 14); oled.printf("lat %+4.2f", c.s.aLat);
          oled.setCursor(66, 25); oled.printf("lon %+4.2f", c.s.aLon);
          oled.setCursor(66, 36); oled.printf("max %4.2f", c.peakG);
          oled.setCursor(66, 54); oled.print("ring=1g");
        } else if (homePage == 3) {                              // STATS
          fmtDuration(tbuf, sizeof(tbuf), (millis() - c.sessionStart) / 1000);
          oled.setCursor(0, 12); oled.printf("Time %s  %5.1fkm", tbuf, c.distM / 1000.0f);
          oled.setCursor(0, 21); oled.printf("Top %3.0fkm/h %5.0frpm", c.topKmh, c.maxRpm);
          oled.setCursor(0, 30); oled.printf("Max lean  L%2.0f  R%2.0f", c.peakL, c.peakR);
          oled.setCursor(0, 39); oled.printf("Max g     %4.2f", c.peakG);
          oled.setCursor(0, 48); oled.printf("Accel %4.2f Brake %4.2f", c.peakAcc, c.peakBrake);
          oled.setCursor(0, 57);
          if (c.maxCool > -100) oled.printf("Max coolant %dC", c.maxCool); else oled.print("Max coolant --");
        } else {                                                 // BATTERY
          oled.setTextSize(2); oled.setCursor(0, 13);
          if (c.battPresent) oled.printf("%5.2fV", c.s.v); else oled.print("NO BATT");
          oled.setTextSize(1);
          oled.setCursor(0, 33); oled.printf("current %6.0f mA", c.s.mA);
          oled.setCursor(0, 43); oled.printf("charge  %3.0f %%  %dS", c.soc, CELLS);
          oled.setCursor(0, 54);
          if (!c.battPresent) oled.print("running on USB");
          else if (c.s.mA < -20) oled.print("CHARGING");
          else oled.printf("used %.0f mAh", c.mAh);
        }

      } else if (scr == SCR_MENU) {
        for (int i = 0; i < MENU_N; i++) { strncpy(lines[i], MENU[i], 21); lines[i][21] = 0; }
        drawList("MENU      LEFT=back", lines, MENU_N, menuCur);

      } else if (scr == SCR_SETTINGS) {
        snprintf(lines[0], 22, "Brightness   %d/5", cfg.bright + 1);
        snprintf(lines[1], 22, "Screen off   %s", TIMEOUT_TXT[cfg.scrTimeout]);
        snprintf(lines[2], 22, "WiFi         %s", cfg.wifiOn ? "ON" : "OFF");
        snprintf(lines[3], 22, "Log rate     %s", LOG_TXT[cfg.logRate]);
        snprintf(lines[4], 22, "Camera link  %s", cfg.camLink ? "ON" : "OFF");
        snprintf(lines[5], 22, "SSID %s", cfg.ssid);
        snprintf(lines[6], 22, "< Back");
        drawList("SETTINGS   OK=change", lines, SET_N, setCur);

      } else if (scr == SCR_FILES) {
        if (!sdMounted) { oled.setCursor(0, 0); oled.print("RIDE LOGS"); oled.setCursor(0, 28); oled.print("No SD card (needs 5V:"); oled.setCursor(0, 38); oled.print("battery + switch on)"); }
        else if (!fileCount) { oled.setCursor(0, 0); oled.print("RIDE LOGS"); oled.setCursor(0, 30); oled.print("No logs yet"); }
        else {
          int n = min(fileCount, 32);
          for (int i = 0; i < n; i++) snprintf(lines[i], 22, "%-13s%5luK", fileNames[i], (unsigned long)((fileSizes[i] + 1023) / 1024));
          char title[22]; snprintf(title, sizeof(title), "RIDE LOGS (%d)", fileCount);
          drawList(title, lines, n, min(fileCur, n - 1));
        }

      } else if (scr == SCR_FILEINFO) {
        oled.setCursor(0, 0); oled.print(fileNames[fileCur]);
        oled.drawFastHLine(0, 9, 128, SSD1306_WHITE);
        oled.setCursor(0, 14); oled.printf("Size     %lu KB", (unsigned long)((fileSizes[fileCur] + 1023) / 1024));
        fmtDuration(tbuf, sizeof(tbuf), fileDur);
        oled.setCursor(0, 25); oled.printf("Duration %s", tbuf);
        oled.setCursor(0, 36); oled.print("Download: web > Logs");
        oled.setCursor(0, 54); oled.print("OK=delete  LEFT=back");

      } else if (scr == SCR_CONFIRM) {
        oled.setCursor(0, 0); oled.print("DELETE?");
        oled.drawFastHLine(0, 9, 128, SSD1306_WHITE);
        oled.setCursor(0, 22); oled.print(fileNames[fileCur]);
        oled.setCursor(0, 40); oled.print("OK = yes, delete");
        oled.setCursor(0, 52); oled.print("LEFT = no");

      } else if (scr == SCR_PORTS) {
        if (millis() - lastScan > 2000) {                // I2C1 scan every 2 s
          lastScan = millis(); i2cCount = 0;
          for (uint8_t ad = 1; ad < 127 && i2cCount < 16; ad++) {
            if (ad == OLED_ADDR) continue;
            Wire1.beginTransmission(ad);
            if (Wire1.endTransmission() == 0) i2cFound[i2cCount++] = ad;
          }
        }
        int n = 0;
        for (int i = 0; i < 10; i++) {
          if (i < 8) snprintf(lines[n++], 22, "J%-2d IO%-2d %4dmV", i + 1, PORT3_PINS[i], analogReadMilliVolts(PORT3_PINS[i]));
          else       snprintf(lines[n++], 22, "J%-2d IO%-2d %s", i + 1, PORT3_PINS[i], digitalRead(PORT3_PINS[i]) ? "HIGH" : "LOW");
        }
        for (int i = 0; i < 5; i++) snprintf(lines[n++], 22, "J%d INT IO%d %s", 16 + i, PORT5_INT[i], digitalRead(PORT5_INT[i]) ? "HI" : "LO");
        if (!i2cCount) snprintf(lines[n++], 22, "I2C1: none found");
        for (int i = 0; i < i2cCount && n < 32; i++) snprintf(lines[n++], 22, "I2C1 device 0x%02X", i2cFound[i]);
        if (portCur > n - 1) portCur = n - 1;
        drawList("PORTS (unwired=noise)", lines, n, portCur);

      } else if (scr == SCR_SYSINFO) {
        int n = 0;
        {
          const char *bn[] = {"-", "UP", "DOWN", "LEFT", "RIGHT", "OK", "SC"};
          snprintf(lines[n++], 22, "Btn %4dmV %s", (int)ladderMv, bn[btnNow]);
        }
        snprintf(lines[n++], 22, "IMU %s  INT %s", c.imuOk ? "ok" : "ERR", c.intOk ? "ok" : "poll");
        snprintf(lines[n++], 22, "INA %s  SD %s", c.inaOk ? "ok" : "ERR", c.sdOk ? "ok" : "--");
        snprintf(lines[n++], 22, "CAN %s", !canReady ? "off (init fail)" : (c.veh.canOk ? "receiving" : "no frames"));
        snprintf(lines[n++], 22, "CAN frames %lu", (unsigned long)c.veh.frames);
        snprintf(lines[n++], 22, "CAN errors %lu", (unsigned long)c.veh.errors);
        {
          const char *cs[] = {"off", "searching", "linking", "pairing", "linked"};
          snprintf(lines[n++], 22, "Camera %s%s", cs[c.camState], c.camRec ? " REC" : "");
          if (c.camBatt >= 0) snprintf(lines[n++], 22, "Camera batt %d%%", c.camBatt);
        }
        snprintf(lines[n++], 22, "WiFi %s %d client", c.wifiUp ? "on" : "off", c.clients);
        snprintf(lines[n++], 22, "%s", cfg.ssid);
        snprintf(lines[n++], 22, "192.168.4.1");
        fmtDuration(tbuf, sizeof(tbuf), millis() / 1000);
        snprintf(lines[n++], 22, "Uptime %s", tbuf);
        snprintf(lines[n++], 22, "Heap %u KB", (unsigned)(ESP.getFreeHeap() / 1024));
        snprintf(lines[n++], 22, "Log rate %s", LOG_TXT[cfg.logRate]);
        snprintf(lines[n++], 22, "Battery %dS", CELLS);
        snprintf(lines[n++], 22, "Mount R%+.1f P%+.1f", mountRoll, mountPitch);
        snprintf(lines[n++], 22, "Acc scale %.3f", accScale);
        if (sysCur > n - 1) sysCur = n - 1;
        drawList("SYSTEM", lines, n, sysCur);
      }

      static uint32_t pairSince = 0;                     // first-time camera pairing prompt
      if (c.camState == CAM_PAIR) { if (!pairSince) pairSince = millis(); } else pairSince = 0;
      if (pairSince && millis() - pairSince > 2000 && millis() >= toastUntil) {
        oled.fillRect(0, 18, 128, 30, SSD1306_BLACK);
        oled.drawRect(0, 18, 128, 30, SSD1306_WHITE);
        oled.setTextSize(1); oled.setTextColor(SSD1306_WHITE);
        oled.setCursor(6, 23); oled.print("CAMERA FOUND");
        oled.setCursor(6, 35); oled.print("Accept on the camera");
      }

      if (millis() < toastUntil) {
        oled.fillRect(0, 22, 128, 20, SSD1306_BLACK);
        oled.drawRect(0, 22, 128, 20, SSD1306_WHITE);
        oled.setTextSize(1); oled.setTextColor(SSD1306_WHITE);
        oled.setCursor(6, 28); oled.print(toast);
      }
      oled.display();
    }
    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

// ================================= WEB APP ==================================
const char PAGE_HTML[] PROGMEM = R"HTML(<!DOCTYPE html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>Telemetry V2</title>
<style>
body{margin:0;background:#0b0d11;color:#eef2f6;font:15px system-ui,sans-serif}
.w{max-width:1100px;margin:auto;padding:10px}
h1{font-size:18px;margin:2px 0 8px;display:flex;justify-content:space-between;align-items:center}
#st{font-size:13px;color:#8b949e;font-weight:400}
nav{display:flex;gap:6px;margin-bottom:10px}
nav button{flex:1;background:#161b22;color:#eef2f6;border:1px solid #30363d;border-radius:8px;padding:10px;font-size:15px}
nav button.on{background:#238636;border-color:#238636}
.c{background:#14181e;border:1px solid #2a3038;border-radius:14px;padding:12px;margin-bottom:10px}
.g{display:grid;grid-template-columns:repeat(auto-fit,minmax(120px,1fr));gap:8px;margin-bottom:10px}
.t{background:#14181e;border:1px solid #2a3038;border-radius:10px;padding:8px 10px}
.l{color:#8b949e;font-size:12px}.v{font-size:21px;font-weight:600}
canvas{width:100%;display:block}
table{width:100%;border-collapse:collapse}td,th{padding:8px 6px;border-bottom:1px solid #30363d;text-align:left}
td.n{text-align:right;font-variant-numeric:tabular-nums}
a.b,button.b{background:#21262d;color:#eef2f6;border:1px solid #30363d;border-radius:6px;padding:6px 10px;text-decoration:none;font-size:14px}
button.d{color:#f85149}
label{display:block;margin:10px 0 4px;color:#8b949e;font-size:13px}
input,select{width:100%;box-sizing:border-box;background:#0b0d11;color:#eef2f6;border:1px solid #30363d;border-radius:6px;padding:9px;font-size:16px}
.key{font-size:12px;color:#8b949e;margin-top:4px}.k1{color:#3fcd5a}.k2{color:#58a6ff}
.hide{display:none}
/* ---- dash ---- */
.dash{padding:14px 16px 10px}
.seg{display:flex;gap:3px;height:34px}
.seg i{flex:1;border-radius:4px;background:#3c424a}
.ticks{display:flex;justify-content:space-between;color:#8b949e;font-size:12px;margin:4px 0 6px}
.dg{display:grid;grid-template-columns:1.25fr .7fr 1.6fr;align-items:center;gap:10px}
.spd{font-size:clamp(64px,11vw,150px);font-weight:800;line-height:.95;font-variant-numeric:tabular-nums}
.spd small{font-size:18px;font-weight:400;color:#8b949e;margin-left:6px}
.rp{font-size:22px;font-weight:700;margin-top:6px;font-variant-numeric:tabular-nums}
.gb{border:3px solid #eef2f6;border-radius:16px;text-align:center;padding:2px 0 6px}
.gb div{font-size:clamp(64px,10vw,130px);font-weight:800;line-height:1}
.gb span{font-size:12px;color:#8b949e}
.info{display:flex;gap:18px;flex-wrap:wrap;justify-content:flex-end;color:#9aa4ae;font-size:17px;margin-top:6px}
.pill{padding:1px 8px;border-radius:10px;border:1px solid #30363d}
.pill.rec{background:#f85149;border-color:#f85149;color:#fff}
.pill.ok{border-color:#3fcd5a;color:#3fcd5a}
@media (orientation:portrait){
 .dg{grid-template-columns:1.3fr .7fr}
 .ln{grid-column:1/3}
 .spd{font-size:clamp(64px,24vw,150px)}
 .gb div{font-size:clamp(64px,20vw,130px)}
 .info{justify-content:space-between}
}
</style></head><body><div class="w">
<h1>Telemetry V2 <span id="st">connecting...</span></h1>
<nav><button id="bLive" class="on" onclick="tab('Live')">Live</button><button id="bLogs" onclick="tab('Logs')">Logs</button><button id="bSet" onclick="tab('Set')">Settings</button></nav>

<div id="Live">
<div class="c dash">
<div class="seg" id="seg"></div>
<div class="ticks" id="tk"></div>
<div class="dg">
<div><div class="spd"><span id="kmh">--</span><small>km/h</small></div><div class="rp" id="rpm">-- rpm</div></div>
<div class="gb"><div id="gr">-</div><span>GEAR</span></div>
<div class="ln"><canvas id="lean" width="600" height="320"></canvas></div>
</div>
<div class="info"><span id="cl">--°C</span><span id="tr">0.0 km</span><span id="cam" class="pill">CAM --</span><span id="lg" class="pill">LOG off</span><span id="bt"></span></div>
</div>

<div class="g">
<div class="t"><div class="l">Pitch</div><div class="v" id="p">-</div></div>
<div class="t"><div class="l">Peak L / R</div><div class="v" id="pk">-</div></div>
<div class="t"><div class="l">Max g</div><div class="v" id="mg">-</div></div>
<div class="t"><div class="l">Top speed</div><div class="v" id="ts">-</div></div>
<div class="t"><div class="l">Max rpm</div><div class="v" id="mr">-</div></div>
<div class="t"><div class="l">Max coolant</div><div class="v" id="mc">-</div></div>
<div class="t"><div class="l">Engine load (raw)</div><div class="v" id="ld">-</div></div>
<div class="t"><div class="l">Session</div><div class="v" id="ss">-</div></div>
</div>
<div class="c"><div class="l">Speed (km/h) and rpm, last 60 s</div><canvas id="ch4" width="900" height="170"></canvas>
<div class="key"><span class="k2">&#9632; speed</span> &nbsp; <span class="k1">&#9632; rpm / 100</span></div></div>
<div class="c"><div class="l">Lean / pitch, last 60 s</div><canvas id="ch1" width="900" height="170"></canvas>
<div class="key"><span class="k1">&#9632; lean</span> &nbsp; <span class="k2">&#9632; pitch</span> &nbsp; deg</div></div>
<div class="c"><div class="l">Lateral / longitudinal g, last 60 s</div><canvas id="ch2" width="900" height="170"></canvas>
<div class="key"><span class="k1">&#9632; lateral</span> &nbsp; <span class="k2">&#9632; longitudinal</span></div></div>
<div class="c"><div class="l">Pack voltage, last 60 s</div><canvas id="ch3" width="900" height="110"></canvas></div>
<div class="c l" id="btn">Buttons: -</div>
</div>

<div id="Logs" class="hide"><div class="c">
<div style="display:flex;justify-content:space-between;align-items:center"><b>Ride logs on SD</b><button class="b" onclick="loadFiles()">Refresh</button></div>
<p class="l">Downloads and deletes are blocked while logging. Stop the camera recording (or hold SC) first.</p>
<table><thead><tr><th>File</th><th style="text-align:right">Size</th><th></th></tr></thead><tbody id="ft"><tr><td colspan="3">loading...</td></tr></tbody></table>
</div></div>

<div id="Set" class="hide">
<div class="c"><b>Calibrate lean / pitch (zero)</b>
<p class="l">Bike OFF the side stand and held upright (or on a paddock stand), not moving. Press the button and keep it still for 2 seconds. Needed once after mounting the box, or after moving it.</p>
<button class="b" style="width:100%;padding:12px" onclick="zero()">Calibrate now</button>
<p id="zMsg" class="l"></p></div>
<div class="c">
<label>Screen brightness</label><select id="sBr"><option value="0">1</option><option value="1">2</option><option value="2">3</option><option value="3">4</option><option value="4">5</option></select>
<label>Screen off after</label><select id="sTo"><option value="0">never</option><option value="1">30 s</option><option value="2">1 min</option><option value="3">5 min</option></select>
<label>Log rate</label><select id="sRt"><option value="0">100 Hz</option><option value="1">50 Hz</option><option value="2">25 Hz</option><option value="3">10 Hz</option></select>
<label>Camera link (DJI Osmo Action 4, applies after restart)</label><select id="sCm"><option value="1">ON: camera recording starts/stops the log</option><option value="0">OFF</option></select>
<label>WiFi name</label><input id="sId" maxlength="32">
<label>WiFi password (8+ characters, leave empty to keep)</label><input id="sPw" type="password" maxlength="64">
<p class="l">Changing the WiFi name or password restarts WiFi: reconnect to the new network afterwards.</p>
<button class="b" style="width:100%;padding:12px;margin-top:6px" onclick="saveSet()">Save</button>
<p id="sMsg" class="l"></p>
</div></div>
</div>
<script>
const $=id=>document.getElementById(id);
function tab(n){['Live','Logs','Set'].forEach(t=>{$(t).classList.toggle('hide',t!==n);$('b'+t).classList.toggle('on',t===n)});
if(n==='Logs')loadFiles();if(n==='Set')loadSet()}
const RPMMAX=11000,SEGS=44,N=600,lean=[],pit=[],lat=[],lon=[],volt=[],spd=[],rpmA=[];let tick=0;
for(let i=0;i<SEGS;i++)$('seg').appendChild(document.createElement('i'));
for(let k=0;k<=11;k++){const s=document.createElement('span');s.textContent=k;$('tk').appendChild(s)}
const segs=[...$('seg').children];
function rc(r){return r>=9000?'#f8483e':r>=7000?'#f0af28':'#3fcd5a'}
function bar(r){const lit=r/RPMMAX*SEGS;segs.forEach((s,i)=>{s.style.background=i<lit?rc((i+.5)/SEGS*RPMMAX):'#3c424a'})}
function leanG(a,ok){const c=$('lean'),x=c.getContext('2d'),cx=300,cy=300,r=250;x.clearRect(0,0,600,320);
x.lineCap='butt';x.lineWidth=24;x.strokeStyle='#3c424a';x.beginPath();x.arc(cx,cy,r,(210)*Math.PI/180,(330)*Math.PI/180);x.stroke();
if(!ok){x.fillStyle='#8b949e';x.font='bold 40px system-ui';x.textAlign='center';x.fillText('--',cx,cy-90);return}
const L=Math.max(-65,Math.min(65,a));
if(Math.abs(L)>.5){x.strokeStyle=Math.abs(L)>45?'#f8483e':'#3fcd5a';x.beginPath();
const a0=270*Math.PI/180,a1=(270+L)*Math.PI/180;x.arc(cx,cy,r,Math.min(a0,a1),Math.max(a0,a1));x.stroke()}
x.strokeStyle='#8b949e';x.lineWidth=3;for(let d=-60;d<=60;d+=15){const t=(270+d)*Math.PI/180;x.beginPath();x.moveTo(cx+(r-34)*Math.cos(t),cy+(r-34)*Math.sin(t));x.lineTo(cx+(r-18)*Math.cos(t),cy+(r-18)*Math.sin(t));x.stroke()}
const t=(270+L)*Math.PI/180;x.strokeStyle='#eef2f6';x.lineWidth=10;x.beginPath();x.moveTo(cx+(r-64)*Math.cos(t),cy+(r-64)*Math.sin(t));x.lineTo(cx+(r+14)*Math.cos(t),cy+(r+14)*Math.sin(t));x.stroke();
x.fillStyle='#eef2f6';x.font='bold 76px system-ui';x.textAlign='center';x.fillText((L<0?'L ':'R ')+Math.abs(a).toFixed(0)+'°',cx,cy-70);
x.fillStyle='#8b949e';x.font='22px system-ui';x.fillText('LEAN',cx,cy-28)}
function chart(id,series,cols,lo,hi){const c=$(id),x=c.getContext('2d'),W=c.width,H=c.height;x.clearRect(0,0,W,H);
x.strokeStyle='#30363d';x.lineWidth=1;x.fillStyle='#8b949e';x.font='12px system-ui';x.textAlign='left';
for(let k=0;k<=4;k++){const v=lo+(hi-lo)*k/4,y=H-(v-lo)/(hi-lo)*H;x.beginPath();x.moveTo(0,y);x.lineTo(W,y);x.stroke();x.fillText(+v.toFixed(2),2,Math.min(H-2,Math.max(12,y-2)))}
series.forEach((s,i)=>{x.strokeStyle=cols[i];x.lineWidth=2;x.beginPath();s.forEach((v,j)=>{const px=W-(s.length-1-j)*W/(N-1),py=H-(Math.max(lo,Math.min(hi,v))-lo)/(hi-lo)*H;j?x.lineTo(px,py):x.moveTo(px,py)});x.stroke()})}
function push(a,v){a.push(v);if(a.length>N)a.shift()}
function fmt(s){const h=Math.floor(s/3600),m=Math.floor(s/60)%60,ss=s%60;return(h?h+':':'')+String(m).padStart(2,'0')+':'+String(ss).padStart(2,'0')}
const CS=['CAM off','CAM searching','CAM linking','CAM pairing: accept on camera','CAM linked'];
let ws;function go(){ws=new WebSocket('ws://'+location.hostname+':81/');
ws.onopen=()=>$('st').textContent='live';ws.onclose=()=>{$('st').textContent='reconnecting...';setTimeout(go,1000)};
ws.onmessage=e=>{const d=JSON.parse(e.data),ok=d.can===1;
$('kmh').textContent=ok?d.kmh.toFixed(0):'--';$('gr').textContent=ok&&d.gr>0?d.gr:'-';
$('rpm').textContent=ok?d.rpm.toFixed(0)+' rpm':'no CAN data';$('rpm').style.color=ok?rc(d.rpm):'#8b949e';bar(ok?d.rpm:0);
leanG(d.lean,true);
$('cl').textContent=d.cl>-100?d.cl+'°C':'--°C';$('tr').textContent=(d.tr/1000).toFixed(1)+' km';
const cm=$('cam');cm.textContent=d.cr?'CAM REC':CS[d.cs]||'CAM';cm.className='pill'+(d.cr?' rec':d.cs===4?' ok':'');
const lg=$('lg');lg.textContent=d.log?'LOG REC':'LOG off';lg.className='pill'+(d.log?' rec':'');
$('btn').textContent='Buttons: ladder '+d.bmv+' mV  -> '+['none','UP','DOWN','LEFT','RIGHT','OK','SC'][d.bn]+'  (idle should be above 2750 mV)';$('bt').textContent=d.bp?d.v.toFixed(1)+'V '+d.soc.toFixed(0)+'%':'USB';
$('p').textContent=d.pitch.toFixed(1)+'°';$('pk').textContent=d.pl.toFixed(0)+' / '+d.pr.toFixed(0);
$('mg').textContent=d.pg.toFixed(2);$('ss').textContent=fmt(d.ss);$('ts').textContent=d.ts.toFixed(0)+' km/h';
$('mr').textContent=d.mr.toFixed(0);$('mc').textContent=d.mc>-100?d.mc+'°C':'-';$('ld').textContent=d.ld>=0?d.ld:'-';
if(++tick%2===0){push(lean,d.lean);push(pit,d.pitch);push(lat,d.lat);push(lon,d.lon);push(volt,d.v);push(spd,d.kmh);push(rpmA,d.rpm/100);
if(!$('Live').classList.contains('hide')){const sm=Math.max(60,Math.ceil(Math.max(...spd,...rpmA)/20)*20);
chart('ch4',[spd,rpmA],['#58a6ff','#3fcd5a'],0,sm);chart('ch1',[lean,pit],['#3fcd5a','#58a6ff'],-60,60);chart('ch2',[lat,lon],['#3fcd5a','#58a6ff'],-1.5,1.5);
const vs=volt.filter(v=>v>1),lo=vs.length?Math.min(...vs)-0.2:0,hi=vs.length?Math.max(...vs)+0.2:1;chart('ch3',[volt],['#d29922'],lo,hi)}}}}
bar(0);leanG(0,false);go();
function loadFiles(){fetch('/api/files').then(r=>r.json()).then(d=>{const t=$('ft');
if(!d.sd){t.innerHTML='<tr><td colspan="3">No SD card (needs battery + switch on)</td></tr>';return}
if(!d.files.length){t.innerHTML='<tr><td colspan="3">No logs yet</td></tr>';return}
t.innerHTML=d.files.map(f=>'<tr><td>'+f.n+'</td><td class="n">'+(f.s/1024).toFixed(0)+' KB</td><td style="text-align:right;white-space:nowrap"><a class="b" href="/dl?f='+f.n+'">Download</a> <button class="b d" onclick="del(\''+f.n+'\')">Delete</button></td></tr>').join('')})
.catch(()=>$('ft').innerHTML='<tr><td colspan="3">Could not load list</td></tr>')}
function del(n){if(!confirm('Delete '+n+'?'))return;fetch('/del?f='+n,{method:'POST'}).then(r=>r.text()).then(t=>{if(t!=='ok')alert(t);loadFiles()})}
function zero(){if(!confirm('Bike upright and still?'))return;$('zMsg').textContent='Calibrating, keep still...';
fetch('/api/zero',{method:'POST'}).then(r=>r.text()).then(t=>{if(t!=='ok'){$('zMsg').textContent=t;return}
setTimeout(()=>fetch('/api/settings').then(r=>r.json()).then(d=>{$('zMsg').textContent='Done. Box mounted at roll '+d.mr+'°, pitch '+d.mp+'°. Lean and pitch now read 0 upright.'}),2000)})
.catch(()=>$('zMsg').textContent='Failed: not connected')}
function loadSet(){fetch('/api/settings').then(r=>r.json()).then(d=>{$('sBr').value=d.bright;$('sTo').value=d.tmo;$('sRt').value=d.rate;$('sCm').value=d.cam;$('sId').value=d.ssid;$('sPw').value='';$('sMsg').textContent='';$('zMsg').textContent='Current mount: roll '+d.mr+'°, pitch '+d.mp+'°'})}
function saveSet(){const pw=$('sPw').value;if(pw&&pw.length<8){$('sMsg').textContent='Password must be at least 8 characters.';return}
const b=new URLSearchParams({bright:$('sBr').value,tmo:$('sTo').value,rate:$('sRt').value,cam:$('sCm').value,ssid:$('sId').value,pass:pw});
fetch('/api/settings',{method:'POST',body:b}).then(r=>r.text()).then(t=>$('sMsg').textContent=t)}
</script></body></html>)HTML";

void handleFiles() {
  refreshFileList(webNames, webSizes, webCount);
  String j = "{\"sd\":";
  j += sdMounted ? "true" : "false";
  j += ",\"files\":[";
  for (int i = webCount - 1; i >= 0; i--) {                  // newest first
    j += "{\"n\":\""; j += webNames[i]; j += "\",\"s\":"; j += webSizes[i]; j += "}";
    if (i) j += ",";
  }
  j += "]}";
  server.send(200, "application/json", j);
}

void handleDownload() {
  String n = server.arg("f");
  if (!validLogName(n)) { server.send(400, "text/plain", "bad file name"); return; }
  if (snap().logging) { server.send(409, "text/plain", "Stop logging first (hold SC)"); return; }
  if (!sdMounted) { server.send(503, "text/plain", "No SD card"); return; }
  xSemaphoreTake(sdMutex, portMAX_DELAY);
  File f = SD.open("/" + n);
  if (!f) { xSemaphoreGive(sdMutex); server.send(404, "text/plain", "not found"); return; }
  server.sendHeader("Content-Disposition", "attachment; filename=" + n);
  server.streamFile(f, "text/csv");
  f.close();
  xSemaphoreGive(sdMutex);
}

void handleDelete() {
  String n = server.arg("f");
  if (!validLogName(n)) { server.send(400, "text/plain", "bad file name"); return; }
  if (snap().logging) { server.send(409, "text/plain", "Stop logging first (hold SC)"); return; }
  server.send(200, "text/plain", deleteLog(n.c_str()) ? "ok" : "delete failed");
}

void handleGetSettings() {
  char j[200];
  snprintf(j, sizeof(j), "{\"bright\":%u,\"tmo\":%u,\"rate\":%u,\"wifi\":%s,\"cam\":%u,\"mr\":%.1f,\"mp\":%.1f,\"ssid\":\"%s\"}",
           cfg.bright, cfg.scrTimeout, cfg.logRate, cfg.wifiOn ? "true" : "false", cfg.camLink ? 1 : 0,
           mountRoll, mountPitch, cfg.ssid);
  server.send(200, "application/json", j);
}

void handlePostSettings() {
  bool wifiChanged = false;
  if (server.hasArg("bright")) cfg.bright = constrain(server.arg("bright").toInt(), 0, 4);
  if (server.hasArg("tmo"))    cfg.scrTimeout = constrain(server.arg("tmo").toInt(), 0, 3);
  if (server.hasArg("rate") && !snap().logging) cfg.logRate = constrain(server.arg("rate").toInt(), 0, 3);
  bool camChanged = false;
  if (server.hasArg("cam")) {
    bool v = server.arg("cam").toInt() != 0;
    if (v != cfg.camLink) { cfg.camLink = v; camChanged = true; }
  }
  if (server.hasArg("ssid")) {
    String s = server.arg("ssid"); s.trim();
    if (s.length() >= 1 && s.length() <= 32 && s != cfg.ssid) { strncpy(cfg.ssid, s.c_str(), 32); cfg.ssid[32] = 0; wifiChanged = true; }
  }
  if (server.hasArg("pass")) {
    String p = server.arg("pass");
    if (p.length() >= 8 && p.length() <= 64 && p != cfg.pass) { strncpy(cfg.pass, p.c_str(), 64); cfg.pass[64] = 0; wifiChanged = true; }
  }
  saveSettings();
  reqBright = true;                                           // UI task applies it (it owns the OLED bus)
  server.send(200, "text/plain", wifiChanged ? "Saved. WiFi restarting: reconnect to the new network." :
                                 camChanged  ? "Saved. Camera link changes after a restart." : "Saved.");
  if (wifiChanged) reqWifiApply = true;
}

void netTask(void *) {
  vTaskDelay(pdMS_TO_TICKS(3000));
  bool serversStarted = false, apUp = false;
  uint32_t lastTx = 0;
  char buf[480];

  for (;;) {
    // start / stop / restart the access point when settings ask for it
    if (!apUp && cfg.wifiOn) {
      WiFi.mode(WIFI_AP);
      WiFi.softAP(cfg.ssid, cfg.pass);
      WiFi.setTxPower(WIFI_POWER_8_5dBm);
      apUp = true;
      if (!serversStarted) {
        server.on("/", []() { server.send_P(200, "text/html", PAGE_HTML); });
        server.on("/api/files", HTTP_GET, handleFiles);
        server.on("/dl", HTTP_GET, handleDownload);
        server.on("/del", HTTP_POST, handleDelete);
        server.on("/api/settings", HTTP_GET, handleGetSettings);
        server.on("/api/settings", HTTP_POST, handlePostSettings);
        server.on("/api/zero", HTTP_POST, []() {
          if (reqZero) { server.send(409, "text/plain", "Already calibrating"); return; }
          reqZero = true;                                   // imuTask averages 1 s of gravity
          server.send(200, "text/plain", "ok");
        });
        server.begin();
        ws.begin();
        ws.onEvent([](uint8_t, WStype_t, uint8_t *, size_t) {});
        serversStarted = true;
      }
    }
    if (reqWifiApply) {
      reqWifiApply = false;
      vTaskDelay(pdMS_TO_TICKS(300));                     // let the HTTP reply go out first
      if (apUp) { ws.disconnect(); WiFi.softAPdisconnect(true); WiFi.mode(WIFI_OFF); apUp = false; }
      // if wifiOn is still true, the block above restarts it next loop with the new name/password
    }

    portENTER_CRITICAL(&stMux); st.wifiUp = apUp; portEXIT_CRITICAL(&stMux);

    if (apUp) {
      server.handleClient();
      ws.loop();
      if (millis() - lastTx >= 50) {
        lastTx = millis();
        int clients = ws.connectedClients();
        portENTER_CRITICAL(&stMux); st.clients = clients; portEXIT_CRITICAL(&stMux);
        if (clients) {
          State c = snap();
          snprintf(buf, sizeof(buf),
                   "{\"lean\":%.1f,\"pitch\":%.1f,\"lat\":%.2f,\"lon\":%.2f,\"pl\":%.0f,\"pr\":%.0f,\"pg\":%.2f,"
                   "\"v\":%.2f,\"soc\":%.0f,\"bp\":%d,\"log\":%d,\"ss\":%lu,"
                   "\"can\":%d,\"kmh\":%.1f,\"rpm\":%.0f,\"gr\":%d,\"cl\":%d,\"ld\":%d,"
                   "\"tr\":%.0f,\"ts\":%.1f,\"mr\":%.0f,\"mc\":%d,\"cs\":%u,\"cr\":%d,\"cb\":%d,"
                   "\"bmv\":%d,\"bn\":%u}",
                   c.s.lean, c.s.pitch, c.s.aLat, c.s.aLon, c.peakL, c.peakR, c.peakG,
                   c.s.v, c.soc, c.battPresent ? 1 : 0, c.logging ? 1 : 0,
                   (unsigned long)((millis() - c.sessionStart) / 1000),
                   c.veh.canOk ? 1 : 0, c.veh.kmh, c.veh.rpm, c.veh.gear, c.veh.cool, c.veh.load,
                   c.distM, c.topKmh, c.maxRpm, c.maxCool,
                   c.camState, c.camRec ? 1 : 0, c.camBatt, (int)ladderMv, (unsigned)btnNow);
          ws.broadcastTXT(buf);
        }
      }
    } else {
      portENTER_CRITICAL(&stMux); st.clients = 0; portEXIT_CRITICAL(&stMux);
      vTaskDelay(pdMS_TO_TICKS(100));
    }
    vTaskDelay(pdMS_TO_TICKS(2));
  }
}

// ================================== SETUP ===================================
void setup() {
  setCpuFrequencyMhz(160);
  Serial.begin(115200);
  pinMode(IMU_INT, INPUT);
  pinMode(BTN_SC, INPUT_PULLUP);
  analogSetPinAttenuation(NAV_ADC, ADC_11db);
  analogSetAttenuation(ADC_11db);

  imuSem     = xSemaphoreCreateBinary();
  sdMutex    = xSemaphoreCreateMutex();
  prefsMutex = xSemaphoreCreateMutex();
  logQ       = xQueueCreate(256, sizeof(Sample));

  prefs.begin("telemv2", false);
  loadSettings();
  st.veh.cool = -100; st.veh.load = -1; st.maxCool = -100;
  st.camState = CAM_OFF; st.camBatt = -1;

  attachInterrupt(digitalPinToInterrupt(IMU_INT), onImuInt, RISING);

  xTaskCreatePinnedToCore(imuTask, "imu", 6144, nullptr, 3, nullptr, 1);
  xTaskCreatePinnedToCore(logTask, "log", 6144, nullptr, 2, nullptr, 1);
  xTaskCreatePinnedToCore(canTask, "can", 4096, nullptr, 2, nullptr, 0);
  if (cfg.camLink) xTaskCreatePinnedToCore(camTask, "cam", 8192, nullptr, 1, nullptr, 0);
  xTaskCreatePinnedToCore(uiTask,  "ui",  8192, nullptr, 2, nullptr, 0);
  xTaskCreatePinnedToCore(netTask, "net", 8192, nullptr, 1, nullptr, 0);
}

void loop() { vTaskDelete(nullptr); }
