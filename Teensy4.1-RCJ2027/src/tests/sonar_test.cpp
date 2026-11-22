// Ultrasonic sensor test, edge timing, on the sense board: the front sensor
// (trigger pin 25, echo pin 26; the others: 37/27, 40/28, 41/31). Build it
// with program_name = tests/sonar_test in platformio.ini. Touches no other pin.
// For each ping: how long until echo goes high (the sensor firing), and how
// long it stays high (the distance, or the sensor's own "nothing" timeout).
#include <Arduino.h>
constexpr int TRIG = 25, ECHO = 26;

void setup() {
  Serial.begin(115200);
  pinMode(TRIG, OUTPUT);
  digitalWriteFast(TRIG, LOW);
  pinMode(ECHO, INPUT);
}

void loop() {
  static uint32_t n = 0;
  const int idle = digitalReadFast(ECHO);
  digitalWriteFast(TRIG, HIGH);
  delayMicroseconds(10);
  digitalWriteFast(TRIG, LOW);
  const uint32_t t0 = micros();
  while (!digitalReadFast(ECHO) && micros() - t0 < 10000) {}
  const uint32_t rise = micros() - t0;
  if (rise >= 10000) {
    Serial.printf("PING %3lu: idle=%d  echo never went high\n", ++n, idle);
  } else {
    const uint32_t t1 = micros();
    while (digitalReadFast(ECHO) && micros() - t1 < 500000) {}
    const uint32_t width = micros() - t1;
    Serial.printf("PING %3lu: idle=%d  rise after %4lu us  high for %6lu us  = %6.1f cm\n", ++n, idle, rise, width, width / 58.3f);
  }
  delay(60);
}
