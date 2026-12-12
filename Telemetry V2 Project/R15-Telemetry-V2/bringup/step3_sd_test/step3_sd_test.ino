/*
  REBUILD STEP 3 - microSD card
  Wiring: SD VCC -> 5V (USB via IN-OUT bridge), GND, CS 39, MOSI 40, SCK 41, MISO 42
  OLED (step 1) shows: card type + size, write test, read-back test, file count.
  Pass: "SD PASS". Uses a FAT32 card (<= 32 GB recommended).
*/
#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <SD.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

#define SD_CS   39
#define SD_MOSI 40
#define SD_SCK  41
#define SD_MISO 42
#define SDA1 14
#define SCL1 21

Adafruit_SSD1306 oled(128, 64, &Wire1, -1);
SPIClass sdSPI(FSPI);

void show(const char *l1, const char *l2, const char *l3, const char *l4) {
  oled.clearDisplay(); oled.setTextSize(1);
  oled.setCursor(0, 0);  oled.print("STEP 3: SD CARD");
  oled.setCursor(0, 14); oled.print(l1);
  oled.setCursor(0, 26); oled.print(l2);
  oled.setCursor(0, 38); oled.print(l3);
  oled.setCursor(0, 54); oled.print(l4);
  oled.display();
  Serial.printf("%s | %s | %s | %s\n", l1, l2, l3, l4);
}

void setup() {
  Serial.begin(115200);
  Wire1.begin(SDA1, SCL1);
  oled.begin(SSD1306_SWITCHCAPVCC, 0x3C);
  oled.setTextColor(SSD1306_WHITE);
  show("starting...", "", "", "");
  delay(500);

  sdSPI.begin(SD_SCK, SD_MISO, SD_MOSI, SD_CS);
  if (!SD.begin(SD_CS, sdSPI, 10000000)) {
    show("SD INIT FAILED", "card inserted? FAT32?", "check CS39 MOSI40", "SCK41 MISO42 5V GND");
    return;
  }
  const char *types[] = {"none", "MMC", "SD", "SDHC", "?"};
  uint8_t t = SD.cardType();
  char l1[32], l2[32], l3[32];
  snprintf(l1, sizeof(l1), "%s %llu MB", types[t > 3 ? 4 : t], SD.cardSize() / (1024ULL * 1024ULL));

  // write test
  bool wOk = false, rOk = false;
  File f = SD.open("/step3_test.txt", FILE_WRITE);
  if (f) { wOk = f.println("telemetry v2 sd test 12345") > 0; f.close(); }
  snprintf(l2, sizeof(l2), "write: %s", wOk ? "ok" : "FAILED");

  // read-back test
  f = SD.open("/step3_test.txt");
  if (f) { String s = f.readStringUntil('\n'); rOk = s.startsWith("telemetry v2 sd test 12345"); f.close(); }

  int n = 0;
  File root = SD.open("/");
  for (File e = root.openNextFile(); e; e = root.openNextFile()) { n++; e.close(); }
  snprintf(l3, sizeof(l3), "read: %s  files: %d", rOk ? "ok" : "FAILED", n);

  show(l1, l2, l3, (wOk && rOk) ? "SD PASS" : "SD FAIL");
}

void loop() { delay(1000); }
