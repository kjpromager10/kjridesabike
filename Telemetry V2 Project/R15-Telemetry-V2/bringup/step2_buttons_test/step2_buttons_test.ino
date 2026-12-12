/*
  REBUILD STEP 2 - Buttons
  Ladder: 3V3 -10k-10k- A(GPIO10, UP) -10k- B(DOWN) -10k- C(LEFT) -10k- D(RIGHT) -10k- E(OK)
          each button from its node to GND
  SC:     GPIO16 -> button -> GND (internal pull-up)
  OLED (step 1) shows the ladder voltage, the detected button and a press counter per button.
  Pass: idle > 2750 mV, every button shows its own name, SC shows when pressed.
*/
#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

enum Btn { B_NONE, B_UP, B_DOWN, B_LEFT, B_RIGHT, B_OK, B_SC };

#define NAV_ADC 10
#define BTN_SC  16
#define SDA1 14
#define SCL1 21

Adafruit_SSD1306 oled(128, 64, &Wire1, -1);
int mv = 0;
uint32_t counts[7] = {0};

Btn readButtons() {
  if (digitalRead(BTN_SC) == LOW) return B_SC;
  long s = 0;
  for (int i = 0; i < 8; i++) s += analogReadMilliVolts(NAV_ADC);
  mv = s / 8;
  if (mv < 550)  return B_UP;
  if (mv < 1375) return B_DOWN;
  if (mv < 1815) return B_LEFT;
  if (mv < 2090) return B_RIGHT;
  if (mv < 2750) return B_OK;
  return B_NONE;
}

void setup() {
  Serial.begin(115200);
  pinMode(BTN_SC, INPUT_PULLUP);
  analogSetPinAttenuation(NAV_ADC, ADC_11db);
  Wire1.begin(SDA1, SCL1);
  oled.begin(SSD1306_SWITCHCAPVCC, 0x3C);
  oled.setTextColor(SSD1306_WHITE);
}

void loop() {
  static Btn last = B_NONE, stable = B_NONE;
  static int same = 0;
  Btn b = readButtons();
  if (b == last) { if (same < 3) same++; } else { same = 0; last = b; }
  if (same >= 2 && b != stable) { stable = b; if (b != B_NONE) counts[b]++; }

  const char *names[] = {"-", "UP", "DOWN", "LEFT", "RIGHT", "OK", "SC"};
  oled.clearDisplay();
  oled.setTextSize(1); oled.setCursor(0, 0); oled.printf("BUTTONS  ladder %4dmV", mv);
  oled.setTextSize(2); oled.setCursor(0, 14); oled.print(names[stable]);
  oled.setTextSize(1);
  oled.setCursor(0, 36); oled.printf("U%lu D%lu L%lu R%lu", (unsigned long)counts[1], (unsigned long)counts[2], (unsigned long)counts[3], (unsigned long)counts[4]);
  oled.setCursor(0, 46); oled.printf("OK%lu SC%lu", (unsigned long)counts[5], (unsigned long)counts[6]);
  oled.setCursor(0, 56); oled.print(mv > 2750 || stable != B_NONE ? "idle ok" : "IDLE TOO LOW");
  oled.display();
  Serial.printf("%4d mV  %s\n", mv, names[stable]);
  delay(20);
}
