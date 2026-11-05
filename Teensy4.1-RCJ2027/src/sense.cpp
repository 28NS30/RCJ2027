#include <Arduino.h>
#include <ball_cal.h>
#include <core_sense.h>
#include <math.h>

namespace {
constexpr float kPi = 3.14159265358979323846f;
constexpr uint8_t FRAME_COUNT = 30;  // about 50 ms of sensor updates
constexpr float ACTIVE_SAMPLE_FRACTION = 0.03f;  // rejects single-sample glitches
constexpr float MIN_SIGNAL = 0.02f;

struct Frame {
  float x;
  float y;
  float weight;
  uint8_t active;
};

struct Ball {
  bool seen;
  float angleDegrees;
  float confidence;
  float distanceCm;  // negative until tools/calibrate_ball.py has been run
  float signal;
};

Frame frames[FRAME_COUNT];
uint8_t frameIndex = 0;

// Distance uses how many sensors see the ball, since the golf ball has a single
// brightness. Direction also weights each of those sensors by how long it saw
// the ball, because a sensor facing the ball tends to hold on for longer.
void updateFrame() {
  const float minCount = ACTIVE_SAMPLE_FRACTION * irSamples;
  Frame frame = {0.0f, 0.0f, 0.0f, 0};
  for (int i = 0; i < IR_COUNT; i++) {
    if (irValue[i] <= minCount) continue;
    const float angle = 2.0f * kPi * i / IR_COUNT;
    const float weight = static_cast<float>(irValue[i]) / irSamples;
    frame.x += weight * cosf(angle);
    frame.y += weight * sinf(angle);
    frame.weight += weight;
    frame.active++;
  }
  frames[frameIndex] = frame;
  frameIndex = (frameIndex + 1) % FRAME_COUNT;
}

// Straight lines between calibration marks, clamped to the first and last mark
float signalToDistance(float signal) {
  if (BALL_CAL_COUNT < 2) return -1.0f;
  if (signal <= BALL_CAL[0].signal) return BALL_CAL[0].distanceCm;

  for (int i = 1; i < BALL_CAL_COUNT; i++) {
    if (signal < BALL_CAL[i].signal) {
      const CalPoint& a = BALL_CAL[i - 1];
      const CalPoint& b = BALL_CAL[i];
      return a.distanceCm + (b.distanceCm - a.distanceCm) *
                                (signal - a.signal) / (b.signal - a.signal);
    }
  }
  return BALL_CAL[BALL_CAL_COUNT - 1].distanceCm;
}

Ball estimateBall() {
  float x = 0.0f;
  float y = 0.0f;
  float weight = 0.0f;
  int active = 0;
  for (const Frame& frame : frames) {
    x += frame.x;
    y += frame.y;
    weight += frame.weight;
    active += frame.active;
  }

  const float signal = static_cast<float>(active) / (IR_COUNT * FRAME_COUNT);
  if (signal < MIN_SIGNAL) return {false, 0.0f, 0.0f, 0.0f, signal};

  float angleDegrees = atan2f(y, x) * 180.0f / kPi;
  if (angleDegrees < 0.0f) angleDegrees += 360.0f;
  return {true, angleDegrees, sqrtf(x * x + y * y) / weight,
          signalToDistance(signal), signal};
}

void printBall(const Ball& ball) {
  if (!ball.seen) {
    Serial.printf("BALL: none signal=%.3f\n", ball.signal);
    return;
  }

  Serial.printf("BALL: direction=%.1f deg confidence=%.2f dist=%.0f cm signal=%.3f\n",
                ball.angleDegrees, ball.confidence, ball.distanceCm, ball.signal);
}
}  // namespace

void setup() {
  core_sense_init();
  analogWrite(LS_BRIGHTNESS, 15); // line sensor LED brightness (0-255)
}

void loop() {
  bool scanning = false;

  // ===== Line sensor (disabled) =====
  /*
  fast_update_line_sensor();
  scanning = calibrate_line_sensor(); // prints its own data while scanning
  */

  // ===== IR ball sensor =====
  update_ball_sensor();
  updateFrame();

  // Print every 100 ms, the sensors keep running at full speed
  static uint32_t lastPrint = 0;
  if (!scanning && millis() - lastPrint >= 100) {
    lastPrint = millis();
    printBall(estimateBall());

    /*
    Serial.print("LINE:");
    for (int ch = 0; ch < 16; ch++) {
      Serial.print((lineState >> ch) & 1);
    }
    Serial.println();
    */

    Serial.println();
  }
}
