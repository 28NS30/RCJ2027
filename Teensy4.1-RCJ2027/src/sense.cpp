#include <Arduino.h>
#include <ball_distance.h>
#include <core_sense.h>
#include <math.h>

namespace {
constexpr float kPi = 3.14159265358979323846f;
constexpr uint8_t FRAME_COUNT = 30;  // about 50 ms of sensor updates
constexpr float ACTIVE_SAMPLE_FRACTION = 0.03f;  // rejects single-sample glitches
constexpr float MIN_SIGNAL = 0.02f;
constexpr float FRONT_DEGREES = 90.0f;  // port 5, in the middle of the forward ports 4-6
constexpr float TIME_ON_RATE = 0.5f;  // a 40 kHz port must see the ball this often to count
constexpr uint8_t DISTANCE_HISTORY = 5;
constexpr float FAR_CM = 1000.0f;  // no 40 kHz port sees the ball: beyond about 160 cm

struct Frame {
  float x;
  float y;
  float weight;
  uint8_t active;
  float time[IR_COUNT];  // fraction of the window each port saw the ball
};

struct Ball {
  bool seen;
  float angleDegrees;
  float confidence;
  bool far;  // beyond the 40 kHz ports' range, distanceCm is not meaningful
  float distanceCm;
  float signal;
};

Frame frames[FRAME_COUNT];
uint8_t frameIndex = 0;
float distanceHistory[DISTANCE_HISTORY];
uint8_t distanceIndex = 0;

// Direction weights each port that sees the ball by how long it saw it,
// because a port facing the ball tends to hold on for longer.
void updateFrame() {
  const float minCount = ACTIVE_SAMPLE_FRACTION * irSamples;
  Frame frame = {0.0f, 0.0f, 0.0f, 0, {}};
  for (int i = 0; i < IR_COUNT; i++) {
    frame.time[i] = static_cast<float>(irValue[i]) / irSamples;
    if (irValue[i] <= minCount) continue;
    const float angle = 2.0f * kPi * i / IR_COUNT;
    const float weight = frame.time[i];
    frame.x += weight * cosf(angle);
    frame.y += weight * sinf(angle);
    frame.weight += weight;
    frame.active++;
  }
  frames[frameIndex] = frame;
  frameIndex = (frameIndex + 1) % FRAME_COUNT;
}

// Fraction of recent windows in which port i saw the ball
float onRate(int i) {
  int on = 0;
  for (const Frame& frame : frames) on += frame.time[i] > ACTIVE_SAMPLE_FRACTION;
  return static_cast<float>(on) / FRAME_COUNT;
}

// Mean fraction of the window port i saw the ball, over recent windows
float meanTime(int i) {
  float total = 0.0f;
  for (const Frame& frame : frames) total += frame.time[i];
  return total / FRAME_COUNT;
}

// Straight lines between table points, clamped to the first and last point
float lookupDistance(const TimePoint* table, uint8_t count, float time) {
  if (time <= table[0].time) return table[0].distanceCm;
  for (int i = 1; i < count; i++) {
    if (time < table[i].time) {
      const TimePoint& a = table[i - 1];
      const TimePoint& b = table[i];
      return a.distanceCm +
             (b.distanceCm - a.distanceCm) * (time - a.time) / (b.time - a.time);
    }
  }
  return table[count - 1].distanceCm;
}

// A port seeing the ball directly stays on longer the closer it is. The
// 40 kHz ports (2, 4, ..) ignore reflections, so their longest detection time
// gives distance until they max out. Closer than that, two cues each rise only
// when the ball really is close: the longest 38 kHz detection time, and more
// 40 kHz ports seeing the ball. The closer answer wins, since each one stays
// at its far value at some headings. Tables come from
// tools/analyze_ball.py --write-header.
float readDistance() {
  float time40 = -1.0f;
  float count40 = 0.0f;
  for (int i = 1; i < IR_COUNT; i += 2) {
    const float rate = onRate(i);
    count40 += rate;
    if (rate >= TIME_ON_RATE) time40 = fmaxf(time40, meanTime(i));
  }
  if (time40 < 0.0f) return FAR_CM;
  if (time40 < TIME40[TIME40_COUNT - 1].time) {
    return lookupDistance(TIME40, TIME40_COUNT, time40);
  }

  float time38 = 0.0f;
  for (int i = 0; i < IR_COUNT; i += 2) time38 = fmaxf(time38, meanTime(i));
  float distanceCm = TIME40[TIME40_COUNT - 1].distanceCm;
  if (TIME38_COUNT > 0) {
    distanceCm = fminf(distanceCm, lookupDistance(TIME38, TIME38_COUNT, time38));
  }
  if (COUNT40_COUNT > 0) {
    distanceCm = fminf(distanceCm, lookupDistance(COUNT40, COUNT40_COUNT, count40));
  }
  return distanceCm;
}

// Call once per sensor update. The median ignores single bad readings.
void updateDistance() {
  distanceHistory[distanceIndex] = readDistance();
  distanceIndex = (distanceIndex + 1) % DISTANCE_HISTORY;
}

float medianDistance() {
  float sorted[DISTANCE_HISTORY];
  for (int i = 0; i < DISTANCE_HISTORY; i++) {
    const float value = distanceHistory[i];
    int j = i - 1;
    while (j >= 0 && sorted[j] > value) {
      sorted[j + 1] = sorted[j];
      j--;
    }
    sorted[j + 1] = value;
  }
  return sorted[DISTANCE_HISTORY / 2];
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
  if (signal < MIN_SIGNAL) return {false, 0.0f, 0.0f, false, 0.0f, signal};

  // 0 = straight ahead
  float angleDegrees = atan2f(y, x) * 180.0f / kPi - FRONT_DEGREES;
  if (angleDegrees < 0.0f) angleDegrees += 360.0f;
  const float distanceCm = medianDistance();
  return {true, angleDegrees, sqrtf(x * x + y * y) / weight,
          distanceCm >= FAR_CM, distanceCm, signal};
}

void printBall(const Ball& ball) {
  if (!ball.seen) {
    Serial.printf("BALL: none signal=%.3f\n", ball.signal);
    return;
  }

  Serial.printf("BALL: direction=%.1f deg confidence=%.2f ", ball.angleDegrees,
                ball.confidence);
  if (ball.far) {
    Serial.printf("dist=far signal=%.3f\n", ball.signal);
  } else {
    Serial.printf("dist=%.0f cm signal=%.3f\n", ball.distanceCm, ball.signal);
  }
}

// For tools/record_ball.py. Per port 1-16: c = counts from the latest window
// (out of s samples), on = percent of recent windows that saw the ball,
// t = mean fraction of the window seeing the ball, in thousandths.
void printRaw() {
  Serial.printf("RAW: s=%u c=", irSamples);
  for (int i = 0; i < IR_COUNT; i++) {
    Serial.printf(i ? ",%u" : "%u", irValue[i]);
  }
  Serial.print(" on=");
  for (int i = 0; i < IR_COUNT; i++) {
    Serial.printf(i ? ",%d" : "%d", static_cast<int>(100.0f * onRate(i)));
  }
  Serial.print(" t=");
  for (int i = 0; i < IR_COUNT; i++) {
    Serial.printf(i ? ",%d" : "%d", static_cast<int>(1000.0f * meanTime(i)));
  }
  Serial.println();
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
  updateDistance();

  // Print every 100 ms, the sensors keep running at full speed
  static uint32_t lastPrint = 0;
  if (!scanning && millis() - lastPrint >= 100) {
    lastPrint = millis();
    printBall(estimateBall());
    printRaw();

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
