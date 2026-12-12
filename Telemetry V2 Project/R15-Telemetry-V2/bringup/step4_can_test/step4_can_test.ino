/*
  REBUILD STEP 4 - CAN receive test (listen-only)
  Wiring (damaged TJA1050, receive only):
    pin 1 TXD  -> nothing        pin 8 S    -> 5V (silent mode)
    pin 2 GND  -> GND            pin 7 CANH -> brown (bike)
    pin 3 VCC  -> 5V             pin 6 CANL -> orange (bike)
    pin 4 RXD  -> divider -> GPIO38      bike black -> GND
  TWAI runs LISTEN-ONLY at 500 kbit/s (it never transmits or acknowledges).
  OLED: frames/s, number of IDs seen, decoded rpm / speed / coolant.
  Key ON (engine running for rpm). Pass: frames/s in the hundreds, "CAN PASS".
*/
#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include "driver/twai.h"

#define CAN_TX GPIO_NUM_3     // not wired; driver still needs a pin number
#define CAN_RX GPIO_NUM_38
#define SDA1 14
#define SCL1 21

Adafruit_SSD1306 oled(128, 64, &Wire1, -1);
bool canOk = false;
uint8_t seenIds[256];        // bitmap of 11-bit IDs (2048 bits)

void setup() {
  Serial.begin(115200);
  Wire1.begin(SDA1, SCL1);
  oled.begin(SSD1306_SWITCHCAPVCC, 0x3C);
  oled.setTextColor(SSD1306_WHITE);
  memset(seenIds, 0, sizeof(seenIds));

  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX, CAN_RX, TWAI_MODE_LISTEN_ONLY);
  g.rx_queue_len = 64;
  twai_timing_config_t t = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  canOk = twai_driver_install(&g, &t, &f) == ESP_OK && twai_start() == ESP_OK;
}

void loop() {
  static uint32_t frames = 0, lastF = 0, lastDraw = 0, lastRx = 0;
  static float rpm = 0, kmh = 0; static int cool = -100;
  twai_message_t m;
  while (canOk && twai_receive(&m, 0) == ESP_OK) {
    frames++; lastRx = millis();
    if (!m.extd && m.identifier < 2048) seenIds[m.identifier >> 3] |= 1 << (m.identifier & 7);
    if (!m.extd && m.identifier == 0x209 && m.data_length_code >= 2) rpm = ((m.data[0] << 8) | m.data[1]) / 2.56f;
    if (!m.extd && m.identifier == 0x758 && m.data_length_code >= 2) kmh = (m.data[0] | (m.data[1] << 8)) / 8.0f;
    if (!m.extd && m.identifier == 0x23E && m.data_length_code >= 1) cool = (int)m.data[0] - 100;
  }

  uint32_t now = millis();
  if (now - lastDraw >= 500) {
    float fps = (frames - lastF) * 1000.0f / (now - lastDraw);
    lastF = frames; lastDraw = now;
    int ids = 0; for (int i = 0; i < 256; i++) ids += __builtin_popcount(seenIds[i]);
    twai_status_info_t s; uint32_t err = 0;
    if (canOk && twai_get_status_info(&s) == ESP_OK) err = s.bus_error_count + s.rx_missed_count;
    bool live = now - lastRx < 1000;

    oled.clearDisplay(); oled.setTextSize(1);
    oled.setCursor(0, 0);  oled.print("STEP 4: CAN (listen)");
    oled.setCursor(0, 12); oled.printf("%4.0f fr/s  %d IDs", fps, ids);
    oled.setCursor(0, 22); oled.printf("errors %lu", (unsigned long)err);
    oled.setCursor(0, 32); oled.printf("rpm %5.0f  %3.0f km/h", rpm, kmh);
    oled.setCursor(0, 42); if (cool > -100) oled.printf("coolant %d C", cool); else oled.print("coolant --");
    oled.setCursor(0, 54);
    oled.print(!canOk ? "CAN DRIVER FAILED" : !live ? "no frames: key on?" : fps > 100 ? "CAN PASS" : "few frames");
    oled.display();
    Serial.printf("%.0f fr/s, %d IDs, err %lu, rpm %.0f, %.0f km/h, cool %d\n", fps, ids, (unsigned long)err, rpm, kmh, cool);
  }
  delay(2);
}
