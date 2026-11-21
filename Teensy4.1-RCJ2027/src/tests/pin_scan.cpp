// Pin scan for the act board: finds where the goal camera's TX wire lands.
// Build with program_name = tests/pin_scan in platformio.ini, upload, and open the
// serial monitor (115200). Each second it watches every free pin, plus the
// camera's pins 15 and 14, and prints how each one behaved; the OLED shows
// the verdict. Put program_name back to act afterwards.
//
// How to read it: a UART line idles HIGH (the sender drives it) and flickers
// low while bytes go out. The camera sends about 20 bytes a frame at 115200
// baud, so the pin its TX is on reads HIGH with thousands of changes a
// second. Every pin here is an input with a pull-down, so a pin with nothing
// on it reads LOW with no changes.
//  - Changes on 15 (RX3): the wire is where the act code listens. If the act
//    board still says "Cam: waiting", the bytes aren't in the camera's format.
//  - Changes on 14 (TX3): the camera's TX is on the Teensy's TX. Swap the two wires.
//  - Changes on another pin: that's where the wire is.
//  - HIGH but no changes: something holds that pin high, e.g. the camera's TX
//    idling (wired, but the camera isn't sending: its script isn't running).
//  - Nothing anywhere: the camera isn't sending and isn't connected, or the
//    two boards don't share a ground.
// The motors stay off the whole time: drivers asleep, every motor pin low.
#include <Arduino.h>
#include <core_act.h>

struct Pin {
  uint8_t pin;
  const char* what;
};
// Free on the act board, by core_act.h: the motors use 2-6 and 8-11, Serial2
// (gyro) 7, the line flag 0 and 1, the OLED 18 and 19, the buttons 26, 27 and
// 31, the sense link 34 and 35, ball possession 38, and 13 is the LED
const Pin pins[] = {
    {15, "RX3, camera (act listens here)"}, {14, "TX3, camera"},
    {12, ""}, {16, "RX4"}, {17, "TX4"}, {20, "TX5"}, {21, "RX5"}, {22, ""}, {23, ""},
    {24, "TX6"}, {25, "RX6"}, {28, "RX7"}, {29, "TX7"}, {30, ""}, {32, ""}, {33, ""},
    {36, ""}, {37, ""}, {39, ""}, {40, ""}, {41, ""},
};
constexpr int PIN_COUNT = sizeof(pins) / sizeof(pins[0]);
constexpr uint32_t ACTIVE = 50;  // changes a second that count as a signal (an empty pin has none)

void setup() {
  // Motors off first: drivers asleep, every motor pin driven low
  const uint8_t motorDir[] = MOTOR_DIR_PINS, motorPwm[] = MOTOR_PWM_PINS;
  for (int i = 0; i < MOTOR_COUNT; i++) {
    pinMode(motorDir[i], OUTPUT);
    digitalWrite(motorDir[i], LOW);
    pinMode(motorPwm[i], OUTPUT);
    digitalWrite(motorPwm[i], LOW);
  }
  pinMode(SLP, OUTPUT);
  digitalWrite(SLP, LOW);

  for (const Pin& p : pins) pinMode(p.pin, INPUT_PULLDOWN);

  Serial.begin(115200);
  Wire.begin();
  Wire.setClock(400000);
  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) display.begin(SSD1306_SWITCHCAPVCC, 0x3D);
  display.setTextColor(SSD1306_WHITE);
}

void loop() {
  // One second of watching: how often each pin read HIGH, and how often it changed
  uint32_t high[PIN_COUNT] = {}, changes[PIN_COUNT] = {}, sweeps = 0;
  bool last[PIN_COUNT];
  for (int i = 0; i < PIN_COUNT; i++) last[i] = digitalRead(pins[i].pin);
  const uint32_t start = millis();
  while (millis() - start < 1000) {
    for (int i = 0; i < PIN_COUNT; i++) {
      const bool level = digitalRead(pins[i].pin);
      high[i] += level;
      changes[i] += level != last[i];
      last[i] = level;
    }
    sweeps++;
  }

  // The most active pin, and failing that one held HIGH
  int best = 0, heldHigh = -1;
  for (int i = 0; i < PIN_COUNT; i++) {
    if (changes[i] > changes[best]) best = i;
    if (heldHigh < 0 && changes[i] < ACTIVE && high[i] * 100 >= sweeps * 95) heldHigh = i;
  }

  Serial.printf("PINS: %lu sweeps in 1 s (each pin read every %.1f us)\n", sweeps, 1e6f / sweeps);
  for (int i = 0; i < PIN_COUNT; i++) {
    const uint32_t percent = high[i] * 100 / sweeps;
    const char* level = percent >= 95 ? "HIGH " : percent <= 5 ? "LOW  " : "mixed";
    Serial.printf("  pin %2u  %s %3lu%% high  %6lu changes  %s%s\n", pins[i].pin, level, percent, changes[i],
                  pins[i].what, changes[i] >= ACTIVE ? "   <- signal" : "");
  }

  char verdict[2][22];
  if (changes[best] >= ACTIVE) {
    const uint8_t pin = pins[best].pin;
    snprintf(verdict[0], sizeof(verdict[0]), "Signal on pin %u", pin);
    snprintf(verdict[1], sizeof(verdict[1]), "%s", pin == 15 ? "RX3: wire is right" : pin == 14 ? "TX3: swap the wires" : "wire lands here");
  } else if (heldHigh >= 0) {
    snprintf(verdict[0], sizeof(verdict[0]), "Pin %u HIGH, quiet", pins[heldHigh].pin);
    snprintf(verdict[1], sizeof(verdict[1]), "camera not sending?");
  } else {
    snprintf(verdict[0], sizeof(verdict[0]), "No signal anywhere");
    snprintf(verdict[1], sizeof(verdict[1]), "not sending/no ground");
  }
  Serial.printf("VERDICT: %s, %s\n\n", verdict[0], verdict[1]);

  display.clearDisplay();
  display.setTextSize(1);
  display.setCursor(0, 0);
  display.print("Pin scan (camera TX)");
  display.setCursor(0, 16);
  display.print(verdict[0]);
  display.setCursor(0, 26);
  display.print(verdict[1]);
  display.setCursor(0, 42);
  display.printf("15: %lu chg %s", changes[0], high[0] * 100 >= sweeps * 95 ? "HIGH" : "LOW");
  display.setCursor(0, 52);
  display.printf("14: %lu chg %s", changes[1], high[1] * 100 >= sweeps * 95 ? "HIGH" : "LOW");
  display.display();
}
