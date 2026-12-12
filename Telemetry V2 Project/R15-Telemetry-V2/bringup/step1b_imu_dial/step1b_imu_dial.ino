/*
  ==========================================================================
  REBUILD STEP 1b - IMU angle dial on the OLED (same filtering as OS v2.2)
  ==========================================================================
  Wiring:  OLED VCC 3V3, GND, SDA 14, SCL 21
           IMU  VCC 3V3, GND, SDA 12, SCL 13, INT 15
  Power:   USB.

  Filtering (as in OS v2.2, bench version: no CAN speed here):
    - IMU DLPF: gyro ~20 Hz (0x1A=4), accel ~10 Hz (0x1D=5), 100 Hz sampling
    - Boot: 2 s still -> gyro bias + accel scale (fake/clone chips read >1 g)
    - Mount calibration: gravity direction at boot = "level". Sensor axes are
      rotated into that frame (undo roll, then pitch).
    - Kalman filter per axis (angle + gyro bias). Gyro drives it; the
      accelerometer corrects it only when calm (|a| within 0.05 g of 1 g and
      rotation < 15 deg/s), so shaking does not throw the angle around.

  KEEP THE BOARD STILL AND IN ITS "LEVEL" POSITION FOR 2 s AFTER POWER-UP.
  Press the BOOT button (GPIO0) any time to re-zero (hold still 1 s).

  OLED: lean dial (needle, +-60 deg), lean value L/R, pitch value + bar.
  Flip LEAN_SIGN / PITCH_SIGN if a direction reads backwards.
  ==========================================================================
*/
#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

// ----------------------------- types first (Arduino IDE prototypes) -------
struct Kalman {
  float Qa = 0.005f, Qb = 0.003f;
  float angle = 0, bias = 0, P[2][2] = {{0, 0}, {0, 0}};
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
      angle += K0 * y; bias += K1 * y;
      float p00 = P[0][0], p01 = P[0][1];
      P[0][0] -= K0 * p00; P[0][1] -= K0 * p01;
      P[1][0] -= K1 * p00; P[1][1] -= K1 * p01;
    }
    return angle;
  }
};

// ----------------------------- pins / axes ----------------------------------
#define SDA0 12
#define SCL0 13
#define SDA1 14
#define SCL1 21
#define IMU_INT 15
#define BTN_ZERO 0          // BOOT button on the ESP board

const int   AX_FWD = 0;  const float S_FWD = +1.0f;   // same mapping as OS v2.2
const int   AX_LAT = 1;  const float S_LAT = +1.0f;
const int   AX_UP  = 2;  const float S_UP  = +1.0f;
const float LEAN_SIGN  = +1.0f;
const float PITCH_SIGN = -1.0f;

Adafruit_SSD1306 oled(128, 64, &Wire1, -1);
uint8_t imuAddr = 0;
volatile bool dataReady = false;
float gBias[3] = {0, 0, 0}, accScale = 1.0f;
float mountRoll = 0, mountPitch = 0;          // deg
Kalman kLean, kPitch;

void IRAM_ATTR onInt() { dataReady = true; }

bool wr(uint8_t r, uint8_t v) { Wire.beginTransmission(imuAddr); Wire.write(r); Wire.write(v); return Wire.endTransmission() == 0; }
bool readRaw(float ac[3], float gr[3]) {
  Wire.beginTransmission(imuAddr); Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)imuAddr, 14) != 14) return false;
  uint8_t b[14]; for (int i = 0; i < 14; i++) b[i] = Wire.read();
  auto s = [&](int i) { return (int16_t)(b[i] << 8 | b[i + 1]); };
  for (int i = 0; i < 3; i++) { ac[i] = s(i * 2) / 8192.0f; gr[i] = s(8 + i * 2) / 65.5f; }
  return true;
}

void message(const char *a, const char *b) {
  oled.clearDisplay(); oled.setTextSize(1);
  oled.setCursor(0, 20); oled.print(a); oled.setCursor(0, 34); oled.print(b); oled.display();
}

// Average still data: gyro bias, accel scale, and the mount angles (= new zero).
void calibrate(int n) {
  message("CALIBRATING", "keep still + level...");
  double ga[3] = {0, 0, 0}, aa[3] = {0, 0, 0}, mag = 0;
  int got = 0;
  for (int i = 0; i < n * 3 && got < n; i++) {
    float ac[3], gr[3];
    delay(10);
    if (!readRaw(ac, gr)) continue;
    for (int k = 0; k < 3; k++) { ga[k] += gr[k]; aa[k] += ac[k]; }
    mag += sqrtf(ac[0] * ac[0] + ac[1] * ac[1] + ac[2] * ac[2]);
    got++;
  }
  if (!got) return;
  for (int k = 0; k < 3; k++) gBias[k] = ga[k] / got;
  accScale = 1.0f / (mag / got);
  float sF = S_FWD * aa[AX_FWD] / got, sL = S_LAT * aa[AX_LAT] / got, sU = S_UP * aa[AX_UP] / got;
  mountRoll  = atan2f(sL, sU) * RAD_TO_DEG;
  mountPitch = atan2f(-sF, sqrtf(sL * sL + sU * sU)) * RAD_TO_DEG;
  kLean.angle = 0; kLean.bias = 0; kPitch.angle = 0; kPitch.bias = 0;
}

void setup() {
  Serial.begin(115200);
  pinMode(BTN_ZERO, INPUT_PULLUP);
  Wire1.begin(SDA1, SCL1);
  oled.begin(SSD1306_SWITCHCAPVCC, 0x3C);
  oled.setTextColor(SSD1306_WHITE);

  Wire.begin(SDA0, SCL0);
  Wire.setClock(400000);
  for (uint8_t a : {0x68, 0x69}) { Wire.beginTransmission(a); if (Wire.endTransmission() == 0) { imuAddr = a; break; } }
  if (!imuAddr) { message("IMU NOT FOUND", "check SDA12 SCL13 3V3"); while (true) delay(1000); }

  wr(0x6B, 0x80); delay(100);
  wr(0x6B, 0x01);
  wr(0x1A, 0x04);           // gyro DLPF ~20 Hz
  wr(0x1D, 0x05);           // accel DLPF ~10 Hz (separate register on MPU6500 family)
  wr(0x19, 9);              // 1 kHz / (1+9) = 100 Hz
  wr(0x1B, 0x08);           // +-500 dps
  wr(0x1C, 0x08);           // +-4 g
  wr(0x37, 0x10);           // INT cleared by any read
  wr(0x38, 0x01);           // data-ready interrupt
  pinMode(IMU_INT, INPUT);
  attachInterrupt(digitalPinToInterrupt(IMU_INT), onInt, RISING);

  delay(300);
  calibrate(200);           // 2 s
}

void drawDial(float lean, float pitch, bool calm) {
  oled.clearDisplay();
  const int cx = 64, cy = 50, r = 44;
  // arc -60..+60 deg (dots) and ticks every 15 deg
  for (int d = -60; d <= 60; d += 3) {
    float a = (d - 90) * DEG_TO_RAD;
    oled.drawPixel(cx + r * cosf(a), cy + r * sinf(a), SSD1306_WHITE);
  }
  for (int d = -60; d <= 60; d += 15) {
    float a = (d - 90) * DEG_TO_RAD;
    int l = (d % 30 == 0) ? 6 : 3;
    oled.drawLine(cx + r * cosf(a), cy + r * sinf(a), cx + (r - l) * cosf(a), cy + (r - l) * sinf(a), SSD1306_WHITE);
  }
  // needle
  float L = constrain(lean, -65, 65);
  float a = (L - 90) * DEG_TO_RAD;
  oled.drawLine(cx, cy, cx + (r - 2) * cosf(a), cy + (r - 2) * sinf(a), SSD1306_WHITE);
  oled.drawLine(cx + 1, cy, cx + 1 + (r - 2) * cosf(a), cy + (r - 2) * sinf(a), SSD1306_WHITE);
  oled.fillCircle(cx, cy, 3, SSD1306_WHITE);
  // lean value
  oled.setTextSize(2);
  char buf[12];
  snprintf(buf, sizeof(buf), "%c%2.0f", lean >= 0 ? 'R' : 'L', fabsf(lean));
  oled.setCursor(cx - 18, cy - 26); oled.print(buf);
  // pitch: value + vertical bar on the right edge
  oled.setTextSize(1);
  oled.setCursor(0, 0);  oled.print("LEAN");
  oled.setCursor(98, 0); oled.printf("P%+3.0f", pitch);
  int pb = constrain((int)(pitch / 30.0f * 24), -24, 24);
  oled.drawLine(124, 34, 127, 34, SSD1306_WHITE);
  if (pb > 0) oled.fillRect(125, 34 - pb, 3, pb, SSD1306_WHITE);
  else        oled.fillRect(125, 34, 3, -pb, SSD1306_WHITE);
  oled.setCursor(0, 56); oled.print(calm ? "acc:ok" : "acc:--");
  oled.setCursor(86, 56); oled.print("BOOT=0");
  oled.display();
}

void loop() {
  static uint32_t lastUs = micros(), lastDraw = 0, lastRead = 0;
  // re-zero on BOOT button
  if (digitalRead(BTN_ZERO) == LOW) { delay(300); calibrate(100); lastUs = micros(); }

  // 100 Hz on INT (fallback: poll every 10 ms if INT is not wired)
  if (!dataReady && millis() - lastRead < 10) return;
  dataReady = false; lastRead = millis();

  float ac[3], gr[3];
  if (!readRaw(ac, gr)) return;
  uint32_t nowUs = micros();
  float dt = (nowUs - lastUs) / 1e6f; lastUs = nowUs;
  if (dt <= 0 || dt > 0.1f) dt = 0.01f;

  for (int k = 0; k < 3; k++) { ac[k] *= accScale; gr[k] -= gBias[k]; }
  float sF = S_FWD * ac[AX_FWD], sL = S_LAT * ac[AX_LAT], sU = S_UP * ac[AX_UP];
  float qF = S_FWD * gr[AX_FWD], qL = S_LAT * gr[AX_LAT], qU = S_UP * gr[AX_UP];

  // rotate into the "level" frame measured at calibration (undo roll, then pitch)
  float cr = cosf(mountRoll * DEG_TO_RAD), sr = sinf(mountRoll * DEG_TO_RAD);
  float cp = cosf(mountPitch * DEG_TO_RAD), sp = sinf(mountPitch * DEG_TO_RAD);
  float y1 = sL * cr - sU * sr, z1 = sL * sr + sU * cr;
  float aF = sF * cp + z1 * sp, aL = y1, aU = -sF * sp + z1 * cp;
  y1 = qL * cr - qU * sr; z1 = qL * sr + qU * cr;
  float rR = qF * cp + z1 * sp, rP = y1, rY = -qF * sp + z1 * cp;

  float mag = sqrtf(aF * aF + aL * aL + aU * aU);
  bool calm = fabsf(mag - 1.0f) < 0.05f && fabsf(rR) < 15 && fabsf(rY) < 15 && fabsf(rP) < 15;
  float leanMeas  = atan2f(aL, aU) * RAD_TO_DEG;
  float pitchMeas = atan2f(-aF, sqrtf(aL * aL + aU * aU)) * RAD_TO_DEG;
  float rawLean  = kLean.update(leanMeas, rR, dt, calm, 9.0f);
  float rawPitch = kPitch.update(pitchMeas, rP, dt, calm, 9.0f);
  float lean = LEAN_SIGN * rawLean, pitch = PITCH_SIGN * rawPitch;

  if (millis() - lastDraw > 50) {          // 20 fps display
    lastDraw = millis();
    drawDial(lean, pitch, calm);
    Serial.printf("lean %6.1f  pitch %6.1f  |a| %.3f  %s\n", lean, pitch, mag, calm ? "calm" : "moving");
  }
}
