/*
  TELEMETRY V2 - CAN TX PATH TEST
  ===============================
  UNPLUG THE BIKE CONNECTOR FIRST (board powered from battery/USB only).

  The ESP toggles IO3 (to TJA1050 pin 1 TXD) by hand, 50 us low / 50 us high
  (a 10 kHz square wave). Every low pulse should make the TJA1050 drive its
  CAN pins "dominant", and its RXD (pin 4 -> divider -> IO38) should go LOW
  in the same moment. The OLED shows how many pulses came back on RXD.

    OLED "LOOPBACK OK"   -> the chip transmits fine; the fault is elsewhere
    OLED "NO LOOPBACK"   -> the chip is not driving: measure with the meter
                            while this runs (see the table on screen/below)

  Meter, DC volts to GND, while this sketch runs:
    pin 3 VCC  ~5.0 V
    pin 8 S    0 V          (high = silent mode, transmitter off)
    pin 1 TXD  ~1.6 V       (average of a 0 / 3.3 V square wave)
    pin 7 CANH ~3.0 V       (2.5 idle, ~3.5 when driving: average ~3.0)
    pin 6 CANL ~2.0 V       (2.5 idle, ~1.5 when driving: average ~2.0)
    pin 4 RXD  ~2.5 V       (average of a 0 / 5 V square wave)
  If CANH and CANL both sit at ~2.5 V, the driver is not switching.
*/
#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

#define PIN_TX 3
#define PIN_RX 38
Adafruit_SSD1306 oled(128, 64, &Wire1, -1);

void setup() {
  Serial.begin(115200);
  pinMode(PIN_TX, OUTPUT);
  digitalWrite(PIN_TX, HIGH);          // recessive
  pinMode(PIN_RX, INPUT);
  Wire1.begin(14, 21);
  oled.begin(SSD1306_SWITCHCAPVCC, 0x3C);
  oled.setTextColor(SSD1306_WHITE);
}

void loop() {
  // 1) idle check: TXD high -> RXD must be high
  digitalWrite(PIN_TX, HIGH);
  delay(5);
  int idleHigh = 0;
  for (int i = 0; i < 100; i++) { idleHigh += digitalRead(PIN_RX); delayMicroseconds(10); }

  // 2) 1 s of 10 kHz pulses, sampling RXD in the middle of each low pulse
  int pulses = 0, seenLow = 0;
  uint32_t t0 = millis();
  while (millis() - t0 < 1000) {
    digitalWrite(PIN_TX, LOW);
    delayMicroseconds(25);
    if (digitalRead(PIN_RX) == LOW) seenLow++;
    delayMicroseconds(25);
    digitalWrite(PIN_TX, HIGH);
    delayMicroseconds(50);
    pulses++;
  }

  bool idleOk = idleHigh > 95;
  bool loopOk = seenLow > pulses * 0.9;
  oled.clearDisplay();
  oled.setTextSize(1);
  oled.setCursor(0, 0);  oled.print("CAN TX PATH TEST");
  oled.setCursor(0, 12); oled.printf("RXD idle high: %d%%", idleHigh);
  oled.setCursor(0, 22); oled.printf("pulses %d back %d", pulses, seenLow);
  oled.setTextSize(2);
  oled.setCursor(0, 38);
  if (!idleOk)      oled.print("RXD STUCK");
  else if (loopOk)  oled.print("LOOPBACK OK");
  else              oled.print("NO LOOPBK");
  oled.display();
  Serial.printf("idleHigh %d%%  pulses %d  back %d\n", idleHigh, pulses, seenLow);
  // keep the square wave going between screen updates so the meter reads steady averages
}
