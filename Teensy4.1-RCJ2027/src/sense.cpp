#include <Arduino.h>
#include <ball_intensity.h>
#include <ball_link.h>
#include <ball_ports_cal.h>
#include <core_sense.h>
#include <math.h>

static_assert(sizeof(IR_PORT_KIND) == IR_COUNT, "ball_ports_cal.h is for another number of ports");

namespace {
constexpr float kPi = 3.14159265358979323846f;
constexpr uint8_t FRAME_COUNT = 30;  // about 50 ms of sensor updates
constexpr float ACTIVE_SAMPLE_FRACTION = 0.03f;  // rejects single-sample glitches
constexpr float MIN_SIGNAL = 0.02f;
constexpr float FULL_TIME = 0.30f;  // detection time of a port that sees the whole burst
constexpr uint32_t LINK_PERIOD_MS = 5;  // ball messages to the act board, 200 a second
// The 40 kHz ports see the ball only within their narrow beams, so they give
// direction and closeness. The 38 kHz ports see it all the way round,
// reflections included, and all read full from about 60 cm in, so they only
// fade in once the 40 kHz ports lose the ball: fully when the 40 kHz ports'
// detection times add up to nothing, not at all from FAR_SUM40 up (about one
// 40 kHz port seeing the ball at 120 cm). Which port has which, and which way
// each points, is in include/ball_ports_cal.h from tools/calibrate.py.
constexpr float FAR_SUM40 = 0.2f;
constexpr float FAR_INTENSITY_SCALE = 0.1f;  // keeps far intensity below near intensity

// Unit vector of the way each port points, from IR_PORT_DEGREES (0 = straight ahead)
float portX[IR_COUNT], portY[IR_COUNT];
static_assert(sizeof(IR_PORT_GAIN) == IR_COUNT * sizeof(float), "ball_ports_cal.h has no gain for every port");
int usedPorts = 0;  // ports with a receiver that works, not stuck low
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
  float x40, y40, weight40;  // detection-time weighted directions of the ports that saw the ball
  float x38, y38, weight38;
  uint8_t active;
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

// Direction weights each port that sees the ball by how long it saw it,
// because a port facing the ball tends to hold on for longer, times its gain
// from ball_ports_cal.h: bunched ports count for less, or with a near ball,
// when they all read full, they would pull it their way.
void updateFrame() {
  const float minCount = ACTIVE_SAMPLE_FRACTION * irSamples;
  Frame frame = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0, {}};
  for (int i = 0; i < IR_COUNT; i++) {
    frame.time[i] = static_cast<float>(irValue[i]) / irSamples;  // printed for every port
    if (IR_PORT_KIND[i] == 0 || irValue[i] <= minCount) continue;
    const float weight = frame.time[i] * IR_PORT_GAIN[i];
    if (IR_PORT_KIND[i] == 40) {
      frame.x40 += weight * portX[i];
      frame.y40 += weight * portY[i];
      frame.weight40 += weight;
    } else {
      frame.x38 += weight * portX[i];
      frame.y38 += weight * portY[i];
      frame.weight38 += weight;
    }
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

// Direction and raw intensity come from the 40 kHz ports, with the 38 kHz
// ports fading in only as the 40 kHz ones lose the ball (see FAR_SUM40).
// Raw intensity is the mean detection time over the 40 kHz ports, as a
// percentage of every one seeing the whole burst: from about 12-25 at 60 cm
// to 43-53 at 15 cm on the 2026-11-06 recording, where all 16 ports read
// 53-62 and 72-76. It varies with direction (one 40 kHz port or two seeing
// the ball), which tools/calibrate.py measures in a few spins and
// ball_intensity.h takes back out.
Ball estimateBall() {
  float x40 = 0.0f, y40 = 0.0f, weight40 = 0.0f, time40 = 0.0f;
  float x38 = 0.0f, y38 = 0.0f, weight38 = 0.0f, time38 = 0.0f;
  int active = 0;
  for (const Frame& frame : frames) {
    x40 += frame.x40;
    y40 += frame.y40;
    weight40 += frame.weight40;
    x38 += frame.x38;
    y38 += frame.y38;
    weight38 += frame.weight38;
    active += frame.active;
    for (int i = 0; i < IR_COUNT; i++) {
      if (IR_PORT_KIND[i] == 40) time40 += frame.time[i];
      if (IR_PORT_KIND[i] == 38) time38 += frame.time[i];
    }
  }

  const float signal = usedPorts ? static_cast<float>(active) / (usedPorts * FRAME_COUNT) : 0.0f;
  if (signal < MIN_SIGNAL) return {false, 0.0f, 0.0f, 0.0f, 0.0f, signal};

  // How far the ball is past the 40 kHz ports' range: 0 = they see it well, 1 = not at all
  float far = constrain(1.0f - time40 / FRAME_COUNT / FAR_SUM40, 0.0f, 1.0f);
  if (weight40 + far * weight38 <= 0.0f) far = 1.0f;  // only 38 kHz ports have anything
  const float x = x40 + far * x38;
  const float y = y40 + far * y38;
  const float weight = weight40 + far * weight38;
  if (weight <= 0.0f) return {false, 0.0f, 0.0f, 0.0f, 0.0f, signal};

  // 0 = straight ahead, counter-clockwise, as in IR_PORT_DEGREES
  float angleDegrees = atan2f(y, x) * 180.0f / kPi;
  if (angleDegrees < 0.0f) angleDegrees += 360.0f;
  const float raw = 100.0f * (time40 + far * FAR_INTENSITY_SCALE * time38) /
                    (FRAME_COUNT * (ports40 ? ports40 : 1) * FULL_TIME);
  return {true, angleDegrees, sqrtf(x * x + y * y) / weight,
          ball_intensity::correct(raw, angleDegrees), raw, signal};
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
  analogWrite(LS_BRIGHTNESS, 255); // line sensor LED brightness (0-255), as in src/line_sensing.cpp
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
