/*
  REBUILD STEP 1a - OLED only
  Wiring: OLED VCC -> 3V3, GND -> GND, SDA -> GPIO14, SCL -> GPIO21
  Power: USB (phone charger / power bank or laptop).
  Pass = OLED shows "OLED OK", the I2C address, and a counter that keeps rising.
  Serial Monitor (115200) also prints the I2C scan, in case the screen stays blank.
*/
#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

#define SDA1 14
#define SCL1 21

Adafruit_SSD1306 oled(128, 64, &Wire1, -1);
uint8_t found = 0;

void setup() {
  Serial.begin(115200);
  delay(500);
  Wire1.begin(SDA1, SCL1);

  Serial.println("I2C1 scan (SDA 14, SCL 21):");
  for (uint8_t a = 1; a < 127; a++) {
    Wire1.beginTransmission(a);
    if (Wire1.endTransmission() == 0) {
      Serial.printf("  device at 0x%02X\n", a);
      if (a == 0x3C || a == 0x3D) found = a;
    }
  }
  if (!found) { Serial.println("No OLED found at 0x3C / 0x3D: check VCC 3V3, GND, SDA 14, SCL 21"); return; }

  oled.begin(SSD1306_SWITCHCAPVCC, found);
  oled.setTextColor(SSD1306_WHITE);
  Serial.printf("OLED found at 0x%02X\n", found);
}

void loop() {
  static uint32_t n = 0;
  if (!found) { delay(1000); return; }
  oled.clearDisplay();
  oled.drawRect(0, 0, 128, 64, SSD1306_WHITE);
  oled.setTextSize(2); oled.setCursor(10, 8);  oled.print("OLED OK");
  oled.setTextSize(1); oled.setCursor(10, 32); oled.printf("addr 0x%02X", found);
  oled.setCursor(10, 44); oled.printf("count %lu", (unsigned long)n++);
  oled.display();
  delay(250);
}
