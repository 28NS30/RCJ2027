// A copy of sense.cpp with a simpler ball direction, to try before it
// replaces sense.cpp (2026-11-21). Build it with program_name = sense_simple.
// The port angles are fixed, from include/ball_ports.h (no fitted angles or
// weights), and the direction takes two passes: the 40 kHz ports that see the
// ball, weighted by how long each saw it, then again with only the ones within
// SECOND_PASS_DEG of that first answer. Everything else is as in sense.cpp. The
// intensity correction (ball_intensity_cal.h) is the one fitted for sense.cpp.
#include <Arduino.h>
#include <ball_intensity.h>
#include <ball_link.h>
#include <ball_ports.h>
#include <core_sense.h>
#include <math.h>

static_assert(sizeof(IR_PORT_KIND) == IR_COUNT, "ball_ports.h is for another number of ports");

namespace {
constexpr float kPi = 3.14159265358979323846f;
constexpr uint8_t FRAME_COUNT = 30;  // about 50 ms of sensor updates
constexpr float ACTIVE_SAMPLE_FRACTION = 0.03f;  // rejects single-sample glitches
constexpr float MIN_SIGNAL = 0.02f;
constexpr float FULL_TIME = 0.30f;  // detection time of a port that sees the whole burst
constexpr uint32_t LINK_PERIOD_MS = 5;  // ball messages to the act board, 200 a second
// The 40 kHz ports see the ball only within their narrow beams, so they give
// the direction and closeness. The 38 kHz ports see it all the way round,
// reflections included, and all read full from about 60 cm in: they give the
// direction only when no 40 kHz port sees the ball, and add to the intensity
// only as the 40 kHz ports lose it: fully when the 40 kHz ports' detection
// times add up to nothing, not at all from FAR_SUM40 up (about one 40 kHz
// port seeing the ball at 120 cm). Which port has which, and which way each
// points, is in include/ball_ports.h.
constexpr float FAR_SUM40 = 0.2f;
constexpr float FAR_INTENSITY_SCALE = 0.1f;  // keeps far intensity below near intensity
// Second pass: only the ports this close to the first answer. Close in, the
// front ports all read full, and a port off to the side seeing the ball
// faintly pulled the direction about (as the ball moved left it read 100, 87,
// 104 on the 11:04 spin). On the 2026-11-21 spins, with ports 6 and 8 off,
// a ball a hand's width away reads 73-107 (90 = ahead) from 40 deg right to
// 40 deg left, hardly ever going back (0-3% of steps near the front, one pass
// 2-16%). With 6 and 8 on it read 86-96 there: all six front ports read full.
constexpr float SECOND_PASS_DEG = 60.0f;

// Unit vector of the way each port points, from IR_PORT_DEGREES (0 = straight ahead)
float portX[IR_COUNT], portY[IR_COUNT];
int usedPorts = 0;  // ports that are on
int ports40 = 0;

void setupPorts() {
  for (int i = 0; i < IR_COUNT; i++) {
    const float angle = IR_PORT_DEGREES[i] * kPi / 180.0f;
    portX[i] = cosf(angle);
    portY[i] = sinf(angle);
    usedPorts += IR_PORT_KIND[i] != 0;
    ports40 += IR_PORT_KIND[i] == 40;
  }
}

struct Frame {
  uint8_t active;        // ports that are on and saw the ball
  float time[IR_COUNT];  // fraction of the window each port saw the ball
};

struct Ball {
  bool seen;
  float angleDegrees;
  float confidence;
  float intensity;  // higher = closer, the same in every direction once calibrated
  float rawIntensity;  // before the direction correction
  float signal;
};

Frame frames[FRAME_COUNT];
uint8_t frameIndex = 0;

void updateFrame() {
  Frame frame = {0, {}};
  for (int i = 0; i < IR_COUNT; i++) {
    frame.time[i] = static_cast<float>(irValue[i]) / irSamples;  // printed for every port
    if (IR_PORT_KIND[i] == 0 || frame.time[i] <= ACTIVE_SAMPLE_FRACTION) continue;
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

// Which way the ports of one kind point, each weighted by w: the angle
// (0 = straight ahead, counter-clockwise, as in IR_PORT_DEGREES) and how
// concentrated it is (0-1). Only the ports within window degrees of centre.
// False if they add up to nothing.
bool weightedDirection(const float* w, int kind, float centre, float window, float* degrees, float* confidence) {
  float x = 0.0f, y = 0.0f, total = 0.0f;
  for (int i = 0; i < IR_COUNT; i++) {
    if (IR_PORT_KIND[i] != kind || w[i] <= 0.0f) continue;
    if (fabsf(remainderf(IR_PORT_DEGREES[i] - centre, 360.0f)) > window) continue;
    x += w[i] * portX[i];
    y += w[i] * portY[i];
    total += w[i];
  }
  if (total <= 0.0f || (x == 0.0f && y == 0.0f)) return false;
  *degrees = atan2f(y, x) * 180.0f / kPi;
  if (*degrees < 0.0f) *degrees += 360.0f;
  *confidence = sqrtf(x * x + y * y) / total;
  return true;
}

// Direction: the 40 kHz ports that saw the ball, each weighted by how long it
// saw it (a port facing the ball tends to hold on for longer), or the 38 kHz
// ports the same way when no 40 kHz port saw it. Then the same again with only
// the ports within SECOND_PASS_DEG of that.
// Raw intensity is the mean detection time over the 40 kHz ports, with the
// 38 kHz ports fading in as the 40 kHz ones lose the ball (see FAR_SUM40), as a
// percentage of every one seeing the whole burst: from about 12-25 at 60 cm
// to 43-53 at 15 cm on the 2026-11-06 recording, where all 16 ports read
// 53-62 and 72-76. It varies with direction (one 40 kHz port or two seeing
// the ball), which tools/calibrate.py measures in a few spins and
// ball_intensity.h takes back out.
Ball estimateBall() {
  float w[IR_COUNT] = {};  // per port: how long it saw the ball, in the windows it saw it at all
  float time40 = 0.0f, time38 = 0.0f;
  int active = 0;
  for (const Frame& frame : frames) {
    active += frame.active;
    for (int i = 0; i < IR_COUNT; i++) {
      if (IR_PORT_KIND[i] == 40) time40 += frame.time[i];
      if (IR_PORT_KIND[i] == 38) time38 += frame.time[i];
      if (IR_PORT_KIND[i] != 0 && frame.time[i] > ACTIVE_SAMPLE_FRACTION) w[i] += frame.time[i];
    }
  }

  const float signal = usedPorts ? static_cast<float>(active) / (usedPorts * FRAME_COUNT) : 0.0f;
  if (signal < MIN_SIGNAL) return {false, 0.0f, 0.0f, 0.0f, 0.0f, signal};

  int kind = 38;  // the 40 kHz ports if any of them saw the ball
  for (int i = 0; i < IR_COUNT; i++) {
    if (IR_PORT_KIND[i] == 40 && w[i] > 0.0f) kind = 40;
  }
  float first, angleDegrees, confidence;
  if (!weightedDirection(w, kind, 0.0f, 360.0f, &first, &confidence)) {
    return {false, 0.0f, 0.0f, 0.0f, 0.0f, signal};
  }
  if (!weightedDirection(w, kind, first, SECOND_PASS_DEG, &angleDegrees, &confidence)) angleDegrees = first;

  // For the intensity: how far the ball is past the 40 kHz ports' range, 0 = they see it well, 1 = not at all
  const float far = constrain(1.0f - time40 / FRAME_COUNT / FAR_SUM40, 0.0f, 1.0f);
  const float raw = 100.0f * (time40 + far * FAR_INTENSITY_SCALE * time38) /
                    (FRAME_COUNT * (ports40 ? ports40 : 1) * FULL_TIME);
  return {true, angleDegrees, confidence, ball_intensity::correct(raw, angleDegrees), raw, signal};
}

// tools/calibrate.py reads direction and raw from these lines
void printBall(const Ball& ball) {
  if (!ball.seen) {
    Serial.printf("BALL: none signal=%.3f\n", ball.signal);
    return;
  }
  Serial.printf("BALL: direction=%.1f deg confidence=%.2f intensity=%.1f raw=%.1f signal=%.3f\n",
                ball.angleDegrees, ball.confidence, ball.intensity, ball.rawIntensity,
                ball.signal);
}

// To the act board over ACT_LINK, every LINK_PERIOD_MS. With the line message
// that's 20 bytes, about 0.22 ms at 921600 baud, and they fit in the transmit
// buffer, so this never waits.
void sendBall(const Ball& ball) {
  static uint8_t sequence = 0;
  const ball_link::Ball message = {ball.seen, ball.angleDegrees, ball.intensity, ball.confidence};
  uint8_t bytes[ball_link::BALL_MESSAGE];
  ACT_LINK.write(bytes, ball_link::encodeBall(message, sequence++, bytes));
}

// Which line sensor channels see a line, to the act board the moment they
// change and with each ball message. It works out which way to go from these
// (the PIN_0/PIN_1 flag only says that there is a line).
void sendLine(uint32_t channels) {
  static uint8_t sequence = 0;
  uint8_t bytes[ball_link::LINE_MESSAGE];
  ACT_LINK.write(bytes, ball_link::encodeLine(channels, sequence++, bytes));
}

// For tools/calibrate.py and tools/analyze_ball.py. Per port 1-16: c = counts from the latest window
// (out of s samples), on = percent of recent windows that saw the ball,
// t = mean fraction of the window seeing the ball, in thousandths.
// hdg = the act board's gyro heading, when one has arrived lately.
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
  if (actHeading.fresh) Serial.printf(" hdg=%.2f", actHeading.heading);
  Serial.println();
}
}  // namespace

void setup() {
  core_sense_init();
  setupPorts();
  analogWrite(LS_BRIGHTNESS, 155); // line sensor LED brightness (0-255), as in src/line_sensing.cpp
}

void loop() {
  bool scanning = false;

  // ===== Line sensor =====
  fast_update_line_sensor();
  scanning = calibrate_line_sensor(); // prints its own data while scanning
  // Not while calibrating: the thresholds mean nothing until it's done
  const uint32_t lineChannels = scanning ? 0 : line_channels();
  set_line_flag(lineChannels != 0);  // the act board stops at once
  // Straight away when they change, so the act board knows which sensors saw
  // the line first (the act board works out where the line is from those)
  static uint32_t lastChannels = 0;
  if (lineChannels != lastChannels) {
    lastChannels = lineChannels;
    sendLine(lineChannels);
  }

  // ===== IR ball sensor =====
  update_ball_sensor();
  updateFrame();
  update_act_link();

  // The act board gets the ball even while the line sensor is calibrating
  static uint32_t lastSend = 0;
  if (millis() - lastSend >= LINK_PERIOD_MS) {
    lastSend = millis();
    sendBall(estimateBall());
    sendLine(lineChannels);
  }

  // Print every 50 ms, the sensors keep running at full speed. Calibration
  // spins need the readings this close together.
  static uint32_t lastPrint = 0;
  if (!scanning && millis() - lastPrint >= 50) {
    lastPrint = millis();
    printBall(estimateBall());
    printRaw();

    Serial.print("LINE:");
    for (int ch = 0; ch < 16; ch++) {
      Serial.print((lineState >> ch) & 1);
    }
    Serial.println();
    

    Serial.println();
  }
}
