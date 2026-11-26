#include <Arduino.h>
#include <EEPROM.h>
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
constexpr uint32_t PRINT_MS = 200;      // serial prints, 5 a second
constexpr uint32_t FAST_PRINT_MS = 50;  // while tools/calibrate.py asks for them ('c')
// The 40 kHz ports see the ball only within their narrow beams, so they give
// direction and closeness. The 38 kHz ports see it all the way round,
// reflections included, and all read full from about 60 cm in, so they only
// fade in once the 40 kHz ports lose the ball: fully when the 40 kHz ports'
// detection times add up to nothing, not at all from FAR_SUM40 up (about one
// 40 kHz port seeing the ball at 120 cm). Which port has which, and which way
// each points, is in include/ball_ports_cal.h from tools/calibrate.py.
constexpr float FAR_SUM40 = 0.2f;
constexpr float FAR_INTENSITY_SCALE = 0.1f;  // keeps far intensity below near intensity
// "Far" (the act board goes straight at the ball): no 40 kHz receiver and at
// most this many 38 kHz ones saw the ball in the recent windows. Behind the
// black cover the 40 kHz ones alone often miss a ball 60 cm away, while most
// of the 38 kHz ones still see it.
constexpr int FAR_MAX_SEEN38 = 1;

// Unit vector of the way each port points, from IR_PORT_DEGREES (0 = straight ahead)
float portX[IR_COUNT], portY[IR_COUNT];
static_assert(sizeof(IR_PORT_GAIN) == IR_COUNT * sizeof(float), "ball_ports_cal.h has no gain for every port");
static_assert(sizeof(IR_PORT_RECEIVER) == IR_COUNT, "ball_ports_cal.h has no receiver for every port");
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
  bool seen40;           // a 40 kHz receiver saw the ball, used for the direction or not
  float time[IR_COUNT];  // fraction of the window each port saw the ball
};

struct Ball {
  bool seen;
  float angleDegrees;
  float confidence;
  float intensity;  // higher = closer, the same in every direction once calibrated
  float rawIntensity;  // before the direction correction
  float signal;
  uint8_t seen38 = 0;  // 38 kHz receivers that saw it in the last FRAME_COUNT windows
  bool far = false;    // no 40 kHz receiver saw it in those windows (ports left out of the direction
                       // too), and at most FAR_MAX_SEEN38 38 kHz ones
};

Frame frames[FRAME_COUNT];
uint8_t frameIndex = 0;
ball_intensity::Table intensityTable;  // built in, or from the onboard calibration (loadIntensityTable)

// Direction weights each port that sees the ball by how long it saw it,
// because a port facing the ball tends to hold on for longer, times its gain
// from ball_ports_cal.h: bunched ports count for less, or with a near ball,
// when they all read full, they would pull it their way.
void updateFrame() {
  const float minCount = ACTIVE_SAMPLE_FRACTION * irSamples;
  Frame frame = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0, false, {}};
  for (int i = 0; i < IR_COUNT; i++) {
    frame.time[i] = static_cast<float>(irValue[i]) / irSamples;  // printed for every port
    if (irValue[i] <= minCount) continue;
    frame.seen40 = frame.seen40 || IR_PORT_RECEIVER[i] == 40;
    if (IR_PORT_KIND[i] == 0) continue;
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
// percentage of every one seeing the whole burst: with a charged ball about
// 34 at a hand's width, 11.5 at 60 cm and 7 at 1.2 m. It varies with direction
// (one 40 kHz port or two seeing the ball), which tools/calibrate.py measures
// in a few spins and ball_intensity.h takes back out.
Ball estimateBall() {
  float x40 = 0.0f, y40 = 0.0f, weight40 = 0.0f, time40 = 0.0f;
  bool seen40 = false;  // any 40 kHz receiver, in any of the recent windows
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
    seen40 = seen40 || frame.seen40;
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
  uint8_t seen38 = 0;
  for (int i = 0; i < IR_COUNT; i++) {
    if (IR_PORT_RECEIVER[i] == 38) seen38 += onRate(i) > 0.0f;  // the same test as seen40, for one receiver
  }
  return {true, angleDegrees, sqrtf(x * x + y * y) / weight,
          ball_intensity::correct(intensityTable, raw, angleDegrees), raw, signal, seen38,
          !seen40 && seen38 <= FAR_MAX_SEEN38};
}

// tools/calibrate.py reads direction and raw from these lines
void printBall(const Ball& ball) {
  if (!ball.seen) {
    Serial.printf("BALL: none signal=%.3f\n", ball.signal);
    return;
  }
  Serial.printf("BALL: direction=%.1f deg confidence=%.2f intensity=%.1f raw=%.1f signal=%.3f seen38=%u far=%d\n",
                ball.angleDegrees, ball.confidence, ball.intensity, ball.rawIntensity,
                ball.signal, ball.seen38, ball.far);
}

// To the act board over ACT_LINK, every LINK_PERIOD_MS. With the line message
// that's 20 bytes, about 0.22 ms at 921600 baud, and they fit in the transmit
// buffer, so this never waits.
void sendBall(const Ball& ball) {
  static uint8_t sequence = 0;
  const ball_link::Ball message = {ball.seen, ball.angleDegrees, ball.intensity, ball.confidence, ball.far};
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

// The ultrasonic distances, to the act board each time a pair has read
void sendSonar() {
  static uint8_t sequence = 0;
  uint8_t bytes[ball_link::SONAR_MESSAGE];
  ACT_LINK.write(bytes, ball_link::encodeSonar(sonarCm, sequence++, bytes));
}

// SONAR: front right back left, in cm, "-" for no echo
void printSonar() {
  Serial.print("SONAR:");
  for (int i = 0; i < US_COUNT; i++) {
    if (sonarCm[i] == ball_link::SONAR_NONE) Serial.print(" -");
    else Serial.printf(" %u", sonarCm[i]);
  }
  Serial.println();
}

// For tools/calibrate.py. Per port 1-20: c = counts from the latest window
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
// ===== Onboard calibration =====
// The act board runs it (calibrateBall in src/act.cpp) and sends the
// commands: this records each spin's readings while the robot is turned,
// evens them out by direction like tools/calibrate.py, and on CAL_SAVE keeps
// the table in EEPROM and uses it from then on, after restarts too. Flashing
// a different built-in table (a laptop calibration) makes the saved one stop
// counting, so the newer calibration always wins.
constexpr uint32_t CAL_READING_MS = 50;  // as often as tools/calibrate.py gets RAW lines
constexpr int CAL_MAX_READINGS = 800;    // 40 s of them, the act board's longest spin
constexpr int CAL_MIN_READINGS = 40;     // fewer saw the ball: it barely did
constexpr int SAVED_ADDRESS = 256;       // in EEPROM, clear of the line thresholds at 0
constexpr uint32_t SAVED_MAGIC = 0x4C414342;  // "BCAL"

static_assert(ball_link::SPIN_COUNT == ball_intensity::MAX_LEVELS, "a level in the table for every spin");
struct SavedTable {
  uint32_t magic;
  uint32_t builtIn;  // checksum of the built-in table it was saved over
  ball_intensity::Table table;
  uint32_t sum;      // checksum of everything above
};

bool intensityOnboard = false;  // the table in use was made on the robot (saved in EEPROM)
// true: the left half of the table (ball to the left) is used for the right
// half too, mirrored. The board is the same both sides, and the right half of
// the 2026-11-25 spins came out worse (far and middle the same over more
// directions). Only the table in use: the saved one keeps both halves.
constexpr bool MIRROR_LEFT = true;

void useIntensityTable(const ball_intensity::Table& table, bool onboard) {
  intensityTable = table;
  intensityOnboard = onboard;
  if (!MIRROR_LEFT) return;
  for (int b = 1; b < ball_intensity::BINS / 2; b++) {  // b: left of straight ahead, BINS - b: as far right
    for (int k = 0; k < ball_intensity::MAX_LEVELS; k++) intensityTable.raw[ball_intensity::BINS - b][k] = table.raw[b][k];
  }
}
bool calRecording = false;
uint8_t calSpin = 0;
int calCount = 0;
float calDirections[CAL_MAX_READINGS], calRaws[CAL_MAX_READINGS], calScratch[CAL_MAX_READINGS];
float calBinned[ball_link::SPIN_COUNT][ball_intensity::BINS];
bool calGood[ball_link::SPIN_COUNT] = {};

uint32_t builtInSum() {
  const ball_intensity::Table table = ball_intensity::builtIn();
  return ball_intensity::checksum(&table, sizeof(table));
}

uint32_t savedSum(const SavedTable& saved) {
  return ball_intensity::checksum(&saved, offsetof(SavedTable, sum));
}

// The saved table if there's a good one for this firmware's built-in table, else the built-in one
void loadIntensityTable() {
  SavedTable saved;
  EEPROM.get(SAVED_ADDRESS, saved);
  const bool good = saved.magic == SAVED_MAGIC && saved.sum == savedSum(saved) &&
                    saved.builtIn == builtInSum() && saved.table.levels >= 1 &&
                    saved.table.levels <= ball_intensity::MAX_LEVELS;
  useIntensityTable(good ? saved.table : ball_intensity::builtIn(), good);
  Serial.printf("CAL: using the %s intensity table\n", good ? "onboard" : "built-in");
}

// The table in use, for a laptop to read ('t' over USB): one line per spin,
// farthest first, its raw intensity in each direction from straight ahead
void printIntensityTable() {
  Serial.printf("TABLE: %s%s levels=%ld\n", intensityOnboard ? "onboard" : "built-in",
                MIRROR_LEFT ? " left-mirrored" : "", (long)intensityTable.levels);
  for (int k = 0; k < intensityTable.levels; k++) {
    Serial.printf("TABLE: level=%d target=%.1f raw=", k, intensityTable.target[k]);
    for (int b = 0; b < ball_intensity::BINS; b++) Serial.printf("%s%.2f", b ? "," : "", intensityTable.raw[b][k]);
    Serial.println();
  }
}

void sendCalStatus(uint8_t state) {
  static uint8_t sequence = 0;
  ball_link::CalStatus status;
  status.state = state;
  status.spin = calSpin;
  status.readings = calCount;
  float total = 0.0f;
  for (int i = 0; i < calCount; i++) total += calRaws[i];
  status.raw = calCount ? total / calCount : 0.0f;
  uint8_t bytes[ball_link::CAL_STATUS_MESSAGE];
  ACT_LINK.write(bytes, ball_link::encodeCalStatus(status, sequence++, bytes));
}

// A spin is over: is it any good? Keeps it if so
uint8_t finishSpin() {
  calRecording = false;
  if (calCount < CAL_MIN_READINGS) return ball_link::CAL_SPIN_BLIND;
  if (!ball_intensity::binSpin(calDirections, calRaws, calCount, calScratch, calBinned[calSpin])) {
    return ball_link::CAL_SPIN_MISSED;
  }
  calGood[calSpin] = true;
  return ball_link::CAL_SPIN_OK;
}

// The good spins -> the table, saved and in use from now on
uint8_t saveTable() {
  float binned[ball_link::SPIN_COUNT][ball_intensity::BINS];
  uint8_t spins[ball_link::SPIN_COUNT];
  int count = 0;
  for (uint8_t spin = 0; spin < ball_link::SPIN_COUNT; spin++) {  // farthest first
    if (!calGood[spin]) continue;
    memcpy(binned[count], calBinned[spin], sizeof(binned[count]));
    spins[count++] = spin;
  }
  if (count == 0) return ball_link::CAL_NOTHING_TO_SAVE;
  SavedTable saved;
  saved.magic = SAVED_MAGIC;
  saved.builtIn = builtInSum();
  saved.table = ball_intensity::buildTable(binned, spins, count);
  saved.sum = savedSum(saved);
  EEPROM.put(SAVED_ADDRESS, saved);
  useIntensityTable(saved.table, true);
  for (bool& good : calGood) good = false;
  return ball_link::CAL_SAVED;
}

// Call every loop: carries out the act board's commands and records the spin
void updateCalibration() {
  static const char* const names[ball_link::SPIN_COUNT] = {"far", "middle", "near", "touch"};
  if (calCommand.pending) {
    calCommand.pending = false;
    uint8_t state = ball_link::CAL_IDLE;
    switch (calCommand.command) {
      case ball_link::CAL_START:
        calSpin = calCommand.spin;
        calCount = 0;
        calGood[calSpin] = false;
        calRecording = true;
        state = ball_link::CAL_RECORDING;
        break;
      case ball_link::CAL_STOP:
        state = calRecording ? finishSpin() : ball_link::CAL_SPIN_BLIND;
        Serial.printf("CAL: %s spin, %d readings, %s\n", names[calSpin], calCount,
                      state == ball_link::CAL_SPIN_OK ? "ok" :
                      state == ball_link::CAL_SPIN_MISSED ? "missed directions" : "barely saw the ball");
        break;
      case ball_link::CAL_SAVE:
        state = saveTable();
        Serial.println(state == ball_link::CAL_SAVED ? "CAL: saved, in use now" : "CAL: nothing to save");
        break;
      default:  // CAL_CANCEL
        calRecording = false;
        for (bool& good : calGood) good = false;
        break;
    }
    sendCalStatus(state);
  }
  if (!calRecording) return;
  static uint32_t lastReading = 0, lastStatus = 0;
  if (millis() - lastReading >= CAL_READING_MS) {
    lastReading = millis();
    const Ball ball = estimateBall();
    if (ball.seen && calCount < CAL_MAX_READINGS) {
      calDirections[calCount] = ball.angleDegrees;
      calRaws[calCount++] = ball.rawIntensity;
    }
  }
  if (millis() - lastStatus >= 200) {
    lastStatus = millis();
    sendCalStatus(ball_link::CAL_RECORDING);
  }
}
}  // namespace

void setup() {
  core_sense_init();
  setupPorts();
  loadIntensityTable();
  analogWrite(LS_BRIGHTNESS, 255); // line sensor LED brightness (0-255)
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
  updateCalibration();
  if (update_sonar()) sendSonar();

  // The act board gets the ball even while the line sensor is calibrating
  static uint32_t lastSend = 0;
  if (millis() - lastSend >= LINK_PERIOD_MS) {
    lastSend = millis();
    sendBall(estimateBall());
    sendLine(lineChannels);
  }

  // Everything printed together, every PRINT_MS, so a serial monitor can keep
  // up; the sensors keep running at full speed. Not while the line sensor is
  // calibrating, which prints its own. tools/calibrate.py sends 'c' for prints
  // every FAST_PRINT_MS until the next restart: its spins need the readings
  // that close together. 't' prints the intensity table in use.
  static bool fastPrints = false;
  while (Serial.available()) {
    const int key = Serial.read();
    fastPrints = fastPrints || key == 'c';
    if (key == 't') printIntensityTable();
  }
  static uint32_t lastPrint = 0;
  if (!scanning && millis() - lastPrint >= (fastPrints ? FAST_PRINT_MS : PRINT_MS)) {
    lastPrint = millis();
    printBall(estimateBall());
    printRaw();
    printSonar();

    Serial.print("LINE:");
    for (int ch = 0; ch < 16; ch++) {
      Serial.print((lineState >> ch) & 1);
    }
    Serial.println();

    // Every line sensor's reading, channel 0 first, * = below its threshold
    // (avg_ls) this scan
    Serial.print("LINEVAL:");
    for (int ch = 0; ch < LS_COUNT; ch++) {
      Serial.printf(" %u%s", lsRaw[ch], lsRaw[ch] < avg_ls[ch] ? "*" : "");
    }
    Serial.println();

    Serial.println();
  }
}
