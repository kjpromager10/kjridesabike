/*
  REBUILD STEP 1 - OLED + IMU test
  Wiring: OLED  VCC 3V3, GND, SDA 14, SCL 21
          IMU   VCC 3V3 (NOT 5 V), GND, SDA 12, SCL 13, INT 15
  Power from a phone charger / power bank (USB).
  After 10-15 s touch the IMU chip: it must stay cold.
  OLED shows: WHO_AM_I, accel (g), gyro (dps), INT activity, verdict.
*/
#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

#define SDA0 12
#define SCL0 13
#define SDA1 14
#define SCL1 21
#define IMU_INT 15

Adafruit_SSD1306 oled(128, 64, &Wire1, -1);
uint8_t imuAddr = 0;
volatile uint32_t intCount = 0;

void IRAM_ATTR onInt() { intCount++; }

bool wr(uint8_t r, uint8_t v) { Wire.beginTransmission(imuAddr); Wire.write(r); Wire.write(v); return Wire.endTransmission() == 0; }
bool rd(uint8_t r, uint8_t *b, int n) {
  Wire.beginTransmission(imuAddr); Wire.write(r);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)imuAddr, n) != n) return false;
  for (int i = 0; i < n; i++) b[i] = Wire.read();
  return true;
}

void setup() {
  Serial.begin(115200);
  Wire1.begin(SDA1, SCL1);
  bool oledOk = oled.begin(SSD1306_SWITCHCAPVCC, 0x3C);
  if (oledOk) { oled.setTextColor(SSD1306_WHITE); oled.clearDisplay(); oled.setCursor(0, 0); oled.print("STEP 1 test..."); oled.display(); }
  Serial.printf("OLED %s\n", oledOk ? "ok" : "NOT FOUND");

  Wire.begin(SDA0, SCL0);
  Wire.setClock(400000);
  for (uint8_t a : {0x68, 0x69}) { Wire.beginTransmission(a); if (Wire.endTransmission() == 0) { imuAddr = a; break; } }
  if (imuAddr) {
    wr(0x6B, 0x80); delay(100);          // reset
    wr(0x6B, 0x01);                      // wake, PLL clock
    wr(0x1A, 0x04);                      // gyro DLPF ~20 Hz
    wr(0x1D, 0x05);                      // accel DLPF ~10 Hz
    wr(0x19, 9);                         // 100 Hz
    wr(0x1B, 0x08);                      // +-500 dps
    wr(0x1C, 0x08);                      // +-4 g
    wr(0x37, 0x10);                      // INT clears on any read
    wr(0x38, 0x01);                      // data-ready interrupt
  }
  pinMode(IMU_INT, INPUT);
  attachInterrupt(digitalPinToInterrupt(IMU_INT), onInt, RISING);
}

void loop() {
  static uint32_t lastInt = 0, lastT = millis();
  uint8_t who = 0, b[14];
  float ax = 0, ay = 0, az = 0, gx = 0, gy = 0, gz = 0;
  bool ok = imuAddr && rd(0x75, &who, 1) && rd(0x3B, b, 14);
  if (ok) {
    auto s = [&](int i) { return (int16_t)(b[i] << 8 | b[i + 1]); };
    ax = s(0) / 8192.0f; ay = s(2) / 8192.0f; az = s(4) / 8192.0f;
    gx = s(8) / 65.5f;   gy = s(10) / 65.5f;  gz = s(12) / 65.5f;
  }
  uint32_t now = millis();
  float intHz = (intCount - lastInt) * 1000.0f / max<uint32_t>(1, now - lastT);
  lastInt = intCount; lastT = now;
  float mag = sqrtf(ax * ax + ay * ay + az * az);

  const char *verdict = !imuAddr ? "IMU NOT FOUND" : !ok ? "IMU READ ERROR" :
                        (mag < 0.8f || mag > 1.3f) ? "ACCEL ODD" : intHz < 50 ? "INT not seen" : "STEP 1 PASS";

  oled.clearDisplay();
  oled.setTextSize(1);
  oled.setCursor(0, 0);  oled.printf("IMU 0x%02X  WHO 0x%02X", imuAddr, who);
  oled.setCursor(0, 10); oled.printf("a %5.2f %5.2f %5.2f", ax, ay, az);
  oled.setCursor(0, 20); oled.printf("|a| %4.2f g", mag);
  oled.setCursor(0, 30); oled.printf("g %5.0f %5.0f %5.0f", gx, gy, gz);
  oled.setCursor(0, 40); oled.printf("INT %3.0f Hz", intHz);
  oled.setCursor(0, 54); oled.print(verdict);
  oled.display();
  Serial.printf("addr 0x%02X who 0x%02X |a| %.2f INT %.0f Hz -> %s\n", imuAddr, who, mag, intHz, verdict);
  delay(500);
}
