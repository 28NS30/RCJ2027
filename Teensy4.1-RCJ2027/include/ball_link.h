#ifndef BALL_LINK_H
#define BALL_LINK_H
#include <stdint.h>

// Messages between the boards over UART: sense <-> act, and the goal camera
// (Camtest/main.py, in the folder above this project) -> act. Shared by all of
// them, plain C++ so it can be tested on a laptop.
//
// UART only moves bytes, so each message is framed:
//
//   byte  0      0xAA      start marker
//   byte  1      0x55      start marker
//   byte  2      type      what the payload is: MSG_BALL = 1, MSG_HEADING = 2
//   byte  3      length    payload bytes
//   byte  4      sequence  +1 per message, so the receiver can count drops
//   bytes 5..    payload   multi-byte numbers little-endian
//   last byte    CRC-8     of bytes 2 up to the end of the payload
//
// Ball payload, sense -> act, 6 bytes:
//   flags       uint8   bit 0 = ball seen, bit 1 = far: no 40 kHz port sees it, only 38 kHz
//   direction   uint16  hundredths of a degree, counter-clockwise from the front
//   intensity   uint16  hundredths, higher = closer
//   confidence  uint8   0-255 for 0-1
//
// Heading payload, act -> sense, 3 bytes:
//   heading     int16   hundredths of a degree, the gyro's yaw, -180..180
//   flags       uint8   bit 0 = gyro reading valid
//
// Line payload, sense -> act, 2 bytes:
//   channels    uint16  bit i = line sensor channel i sees a line
//
// Sonar payload, sense -> act, after each pair of ultrasonic readings, 8 bytes:
//   distance    uint16 x 4  centimetres to whatever is in front, right, back and
//                           left (SONAR_FRONT...), SONAR_NONE = no echo: nothing near
//
// Calibration command, act -> sense, 2 bytes (onboard ball calibration, see
// calibrateBall in src/act.cpp):
//   command     uint8   CAL_START, CAL_STOP, CAL_SAVE or CAL_CANCEL
//   spin        uint8   SPIN_FAR, SPIN_MIDDLE, SPIN_NEAR or SPIN_TOUCH (CAL_START and CAL_STOP)
//
// Calibration status, sense -> act, in reply to each command and every 200 ms
// while a spin records, 6 bytes:
//   state       uint8   CAL_IDLE ... CAL_NOTHING_TO_SAVE
//   spin        uint8   the spin it's about
//   readings    uint16  readings recorded in that spin
//   raw         uint16  hundredths, that spin's average raw intensity
//
// Goals payload, camera -> act, after every camera frame, 14 bytes. Yellow
// goal, then blue, each:
//   flags       uint8   bit 0 = goal seen
//   direction   uint16  hundredths of a degree around the camera image, as the
//                       camera sees it (the act board turns it into the robot's)
//   radius      uint16  hundredths of a pixel from the mirror centre to the goal's
//                       inner edge (its bottom, nearest the robot), higher = farther
//   pixels      uint16  how many pixels matched the goal's colour
//
// Goal spans payload, camera -> act, after every GOALS message, 8 bytes.
// Yellow goal, then blue, each (both 0 while that goal isn't seen):
//   start       uint16  hundredths of a degree around the camera image: one end
//   end         uint16  of the goal, and the other, going round the way the
//                       angle grows. How wide the goal looks is end - start
// Its own message so GOALS stays as it was: a camera without it, or a reader
// that doesn't know it, still works.
//
// Camera status payload, camera -> act, twice a second, 3 bytes:
//   version     uint8   CAMERA_PROTOCOL of the camera script
//   fps         uint8   frames the camera processed per second, lately
//   flags       uint8   bit 0 = exposure and gain locked, bit 1 = white balance locked
//
// The sense board and the camera send on their own; nobody asks. A new type
// only needs a new type number and payload, and a reader skips types it
// doesn't know.

#include <math.h>

namespace ball_link {

constexpr uint32_t BAUD = 921600;
constexpr uint8_t START_1 = 0xAA;
constexpr uint8_t START_2 = 0x55;
constexpr uint8_t MSG_BALL = 1;
constexpr uint8_t BALL_PAYLOAD = 6;
constexpr uint8_t HEADER = 5;  // start markers, type, length, sequence
constexpr uint8_t MAX_PAYLOAD = 32;
constexpr uint8_t BALL_MESSAGE = HEADER + BALL_PAYLOAD + 1;
constexpr uint8_t MSG_HEADING = 2;
constexpr uint8_t HEADING_PAYLOAD = 3;
constexpr uint8_t HEADING_MESSAGE = HEADER + HEADING_PAYLOAD + 1;
constexpr uint8_t MSG_LINE = 3;
constexpr uint8_t LINE_PAYLOAD = 2;
constexpr uint8_t LINE_MESSAGE = HEADER + LINE_PAYLOAD + 1;

// The camera's link runs slower than the sense board's: 20 bytes a frame is
// about 14% of it at 80 fps
constexpr uint32_t CAMERA_BAUD = 115200;
constexpr uint8_t CAMERA_PROTOCOL = 1;
constexpr uint8_t MSG_GOALS = 4;
constexpr uint8_t GOAL_YELLOW = 0;  // order of the goals in the payload
constexpr uint8_t GOAL_BLUE = 1;
constexpr uint8_t GOAL_COUNT = 2;
constexpr uint8_t GOAL_BYTES = 7;
constexpr uint8_t GOALS_PAYLOAD = GOAL_COUNT * GOAL_BYTES;
constexpr uint8_t GOALS_MESSAGE = HEADER + GOALS_PAYLOAD + 1;
constexpr uint8_t MSG_CAMERA_STATUS = 5;
constexpr uint8_t MSG_GOAL_SPANS = 9;
constexpr uint8_t GOAL_SPANS_PAYLOAD = GOAL_COUNT * 4;
constexpr uint8_t CAMERA_STATUS_PAYLOAD = 3;
constexpr uint8_t MSG_SONAR = 6;
constexpr uint8_t SONAR_COUNT = 4;
constexpr uint8_t SONAR_FRONT = 0, SONAR_RIGHT = 1, SONAR_BACK = 2, SONAR_LEFT = 3;  // order in the payload
constexpr uint16_t SONAR_NONE = 0xFFFF;  // no echo: nothing near that side
constexpr uint8_t SONAR_PAYLOAD = 2 * SONAR_COUNT;
constexpr uint8_t SONAR_MESSAGE = HEADER + SONAR_PAYLOAD + 1;
constexpr uint8_t MSG_CAL = 7;
constexpr uint8_t CAL_PAYLOAD = 2;
constexpr uint8_t CAL_MESSAGE = HEADER + CAL_PAYLOAD + 1;
constexpr uint8_t CAL_START = 1, CAL_STOP = 2, CAL_SAVE = 3, CAL_CANCEL = 4;
// The spins, farthest first: the order of the levels in the intensity table
constexpr uint8_t SPIN_FAR = 0, SPIN_MIDDLE = 1, SPIN_NEAR = 2, SPIN_TOUCH = 3, SPIN_COUNT = 4;
constexpr uint8_t MSG_CAL_STATUS = 8;
constexpr uint8_t CAL_STATUS_PAYLOAD = 6;
constexpr uint8_t CAL_STATUS_MESSAGE = HEADER + CAL_STATUS_PAYLOAD + 1;
constexpr uint8_t CAL_IDLE = 0;
constexpr uint8_t CAL_RECORDING = 1;
constexpr uint8_t CAL_SPIN_OK = 2;
constexpr uint8_t CAL_SPIN_MISSED = 3;      // too much of the turn missing: turn steadily, all the way
constexpr uint8_t CAL_SPIN_BLIND = 4;       // it barely saw the ball
constexpr uint8_t CAL_SAVED = 5;            // saved, and in use from now on
constexpr uint8_t CAL_NOTHING_TO_SAVE = 6;  // no good spin to save

// Payload length a known type must have, or 0 for a type this build doesn't know
inline uint8_t payloadLength(uint8_t type) {
  switch (type) {
    case MSG_BALL: return BALL_PAYLOAD;
    case MSG_HEADING: return HEADING_PAYLOAD;
    case MSG_LINE: return LINE_PAYLOAD;
    case MSG_GOALS: return GOALS_PAYLOAD;
    case MSG_CAMERA_STATUS: return CAMERA_STATUS_PAYLOAD;
    case MSG_GOAL_SPANS: return GOAL_SPANS_PAYLOAD;
    case MSG_SONAR: return SONAR_PAYLOAD;
    case MSG_CAL: return CAL_PAYLOAD;
    case MSG_CAL_STATUS: return CAL_STATUS_PAYLOAD;
    default: return 0;
  }
}

struct Ball {
  bool seen;
  float directionDeg;  // counter-clockwise from the front, 0-360
  float intensity;
  float confidence;  // 0-1
  bool far = false;  // no 40 kHz port sees it, only 38 kHz: beyond about 1.2 m
};

// CRC-8, polynomial 0x07. Catches any single wrong byte and most worse damage.
inline uint8_t crc8(const uint8_t* data, uint8_t length) {
  uint8_t crc = 0;
  for (uint8_t i = 0; i < length; i++) {
    crc ^= data[i];
    for (int bit = 0; bit < 8; bit++) {
      crc = (crc & 0x80) ? static_cast<uint8_t>((crc << 1) ^ 0x07) : static_cast<uint8_t>(crc << 1);
    }
  }
  return crc;
}

inline uint16_t toHundredths(float value, float max) {
  if (!(value > 0.0f)) return 0;  // also catches NaN
  if (value > max) value = max;
  return static_cast<uint16_t>(value * 100.0f + 0.5f);
}

// Fills out[BALL_MESSAGE] and returns its size
inline uint8_t encodeBall(const Ball& ball, uint8_t sequence, uint8_t* out) {
  float confidence = ball.confidence < 0.0f ? 0.0f : (ball.confidence > 1.0f ? 1.0f : ball.confidence);
  const uint16_t direction = toHundredths(ball.directionDeg, 359.99f);
  const uint16_t intensity = toHundredths(ball.intensity, 655.0f);
  out[0] = START_1;
  out[1] = START_2;
  out[2] = MSG_BALL;
  out[3] = BALL_PAYLOAD;
  out[4] = sequence;
  out[5] = (ball.seen ? 1 : 0) | (ball.far ? 2 : 0);
  out[6] = direction & 0xFF;
  out[7] = direction >> 8;
  out[8] = intensity & 0xFF;
  out[9] = intensity >> 8;
  out[10] = static_cast<uint8_t>(confidence * 255.0f + 0.5f);
  out[11] = crc8(out + 2, HEADER - 2 + BALL_PAYLOAD);
  return BALL_MESSAGE;
}

inline bool decodeBall(const uint8_t* payload, uint8_t length, Ball* ball) {
  if (length != BALL_PAYLOAD) return false;
  ball->seen = payload[0] & 1;
  ball->far = payload[0] & 2;
  ball->directionDeg = (payload[1] | (payload[2] << 8)) / 100.0f;
  ball->intensity = (payload[3] | (payload[4] << 8)) / 100.0f;
  ball->confidence = payload[5] / 255.0f;
  return true;
}

// Fills out[HEADING_MESSAGE] and returns its size
inline uint8_t encodeHeading(float headingDeg, bool valid, uint8_t sequence, uint8_t* out) {
  if (!(headingDeg > -180.0f)) headingDeg = -180.0f;  // also catches NaN
  if (headingDeg > 180.0f) headingDeg = 180.0f;
  const int16_t h = static_cast<int16_t>(headingDeg * 100.0f + (headingDeg >= 0.0f ? 0.5f : -0.5f));
  const uint16_t u = static_cast<uint16_t>(h);
  out[0] = START_1;
  out[1] = START_2;
  out[2] = MSG_HEADING;
  out[3] = HEADING_PAYLOAD;
  out[4] = sequence;
  out[5] = u & 0xFF;
  out[6] = u >> 8;
  out[7] = valid ? 1 : 0;
  out[8] = crc8(out + 2, HEADER - 2 + HEADING_PAYLOAD);
  return HEADING_MESSAGE;
}

// False if the payload is the wrong size or the gyro reading wasn't valid
inline bool decodeHeading(const uint8_t* payload, uint8_t length, float* headingDeg) {
  if (length != HEADING_PAYLOAD || !(payload[2] & 1)) return false;
  *headingDeg = static_cast<int16_t>(payload[0] | (payload[1] << 8)) / 100.0f;
  return true;
}

// Fills out[LINE_MESSAGE] and returns its size
inline uint8_t encodeLine(uint16_t channels, uint8_t sequence, uint8_t* out) {
  out[0] = START_1;
  out[1] = START_2;
  out[2] = MSG_LINE;
  out[3] = LINE_PAYLOAD;
  out[4] = sequence;
  out[5] = channels & 0xFF;
  out[6] = channels >> 8;
  out[7] = crc8(out + 2, HEADER - 2 + LINE_PAYLOAD);
  return LINE_MESSAGE;
}

inline bool decodeLine(const uint8_t* payload, uint8_t length, uint16_t* channels) {
  if (length != LINE_PAYLOAD) return false;
  *channels = payload[0] | (payload[1] << 8);
  return true;
}

// Fills out[SONAR_MESSAGE] and returns its size. cm: front, right, back, left
inline uint8_t encodeSonar(const uint16_t cm[SONAR_COUNT], uint8_t sequence, uint8_t* out) {
  out[0] = START_1;
  out[1] = START_2;
  out[2] = MSG_SONAR;
  out[3] = SONAR_PAYLOAD;
  out[4] = sequence;
  for (int i = 0; i < SONAR_COUNT; i++) {
    out[5 + 2 * i] = cm[i] & 0xFF;
    out[6 + 2 * i] = cm[i] >> 8;
  }
  out[5 + SONAR_PAYLOAD] = crc8(out + 2, HEADER - 2 + SONAR_PAYLOAD);
  return SONAR_MESSAGE;
}

inline bool decodeSonar(const uint8_t* payload, uint8_t length, uint16_t cm[SONAR_COUNT]) {
  if (length != SONAR_PAYLOAD) return false;
  for (int i = 0; i < SONAR_COUNT; i++) cm[i] = payload[2 * i] | (payload[2 * i + 1] << 8);
  return true;
}

// Fills out[CAL_MESSAGE] and returns its size
inline uint8_t encodeCal(uint8_t command, uint8_t spin, uint8_t sequence, uint8_t* out) {
  out[0] = START_1;
  out[1] = START_2;
  out[2] = MSG_CAL;
  out[3] = CAL_PAYLOAD;
  out[4] = sequence;
  out[5] = command;
  out[6] = spin;
  out[7] = crc8(out + 2, HEADER - 2 + CAL_PAYLOAD);
  return CAL_MESSAGE;
}

inline bool decodeCal(const uint8_t* payload, uint8_t length, uint8_t* command, uint8_t* spin) {
  if (length != CAL_PAYLOAD || payload[1] >= SPIN_COUNT) return false;
  *command = payload[0];
  *spin = payload[1];
  return true;
}

struct CalStatus {
  uint8_t state = CAL_IDLE;
  uint8_t spin = 0;
  uint16_t readings = 0;
  float raw = 0.0f;  // that spin's average raw intensity
};

// Fills out[CAL_STATUS_MESSAGE] and returns its size
inline uint8_t encodeCalStatus(const CalStatus& status, uint8_t sequence, uint8_t* out) {
  const uint16_t raw = toHundredths(status.raw, 655.0f);
  out[0] = START_1;
  out[1] = START_2;
  out[2] = MSG_CAL_STATUS;
  out[3] = CAL_STATUS_PAYLOAD;
  out[4] = sequence;
  out[5] = status.state;
  out[6] = status.spin;
  out[7] = status.readings & 0xFF;
  out[8] = status.readings >> 8;
  out[9] = raw & 0xFF;
  out[10] = raw >> 8;
  out[11] = crc8(out + 2, HEADER - 2 + CAL_STATUS_PAYLOAD);
  return CAL_STATUS_MESSAGE;
}

inline bool decodeCalStatus(const uint8_t* payload, uint8_t length, CalStatus* status) {
  if (length != CAL_STATUS_PAYLOAD) return false;
  status->state = payload[0];
  status->spin = payload[1];
  status->readings = payload[2] | (payload[3] << 8);
  status->raw = (payload[4] | (payload[5] << 8)) / 100.0f;
  return true;
}

// One goal as the camera saw it. The camera builds these messages itself
// (in Python), so there is no encoder here.
struct Goal {
  bool seen;
  float directionDeg;  // around the camera image, 0-360
  float radius;        // pixels from the mirror centre to its inner edge, higher = farther
  uint16_t pixels;
};

// Fills goals[GOAL_COUNT], yellow then blue. False for a payload no camera
// sends: a damaged message gets past the CRC about 1 time in 256 (a buffer
// overflow cutting one short is enough), and this catches nearly all of those.
inline bool decodeGoals(const uint8_t* payload, uint8_t length, Goal* goals) {
  if (length != GOALS_PAYLOAD) return false;
  for (int i = 0; i < GOAL_COUNT; i++) {
    const uint8_t* p = payload + i * GOAL_BYTES;
    const uint16_t direction = p[1] | (p[2] << 8);
    if ((p[0] & ~1) || direction >= 36000) return false;  // only bit 0 is used; 0-359.99 deg
    goals[i].seen = p[0] & 1;
    goals[i].directionDeg = direction / 100.0f;
    goals[i].radius = (p[3] | (p[4] << 8)) / 100.0f;
    goals[i].pixels = p[5] | (p[6] << 8);
  }
  return true;
}

// A goal's two ends as the camera saw them, around the camera image, 0-360.
// Only means something while that goal is seen (the GOALS message says)
struct GoalSpan {
  float startDeg, endDeg;  // going round the way the angle grows
};

// Fills spans[GOAL_COUNT], yellow then blue
inline bool decodeGoalSpans(const uint8_t* payload, uint8_t length, GoalSpan* spans) {
  if (length != GOAL_SPANS_PAYLOAD) return false;
  for (int i = 0; i < GOAL_COUNT; i++) {
    const uint8_t* p = payload + i * 4;
    const uint16_t start = p[0] | (p[1] << 8), end = p[2] | (p[3] << 8);
    if (start >= 36000 || end >= 36000) return false;
    spans[i].startDeg = start / 100.0f;
    spans[i].endDeg = end / 100.0f;
  }
  return true;
}

struct CameraStatus {
  uint8_t version;  // CAMERA_PROTOCOL of the script that sent it
  uint8_t fps;
  bool exposureLocked;      // exposure and gain frozen
  bool whiteBalanceLocked;  // white balance frozen (else automatic)
};

inline bool decodeCameraStatus(const uint8_t* payload, uint8_t length, CameraStatus* status) {
  if (length != CAMERA_STATUS_PAYLOAD || (payload[2] & ~3)) return false;  // only bits 0 and 1 are used
  status->version = payload[0];
  status->fps = payload[1];
  status->exposureLocked = payload[2] & 1;
  status->whiteBalanceLocked = payload[2] & 2;
  return true;
}

// The 16 line sensors are an even ring: channel i sits at i * 22.5 deg, 0 on
// the robot's right, going counter-clockwise seen from above. That is the act
// board's angle convention (90 = ahead), so channel 4 is straight ahead.
// Checked on the robot 2026-11-14: a line in front reads 90, on the left 180.
constexpr int LINE_CHANNELS = 16;

// Which way the line is from the middle of the robot: the average direction
// of the channels that see it. False if none do, or they're spread round so
// evenly that there's no clear direction (the robot's middle is on the line).
// reach: how far the line is from the robot's middle, in sensor ring radii
// (1 = under the ring, 0 = under the middle). A straight line crosses the
// ring at two places either side of the way to it, and the average of their
// directions is as long as the line is far from the middle.
inline bool lineDirection(uint16_t channels, float* angleDeg, float* reach = nullptr) {
  float x = 0.0f, y = 0.0f;
  int count = 0;
  for (int i = 0; i < LINE_CHANNELS; i++) {
    if (!((channels >> i) & 1)) continue;
    const float a = i * 6.2831853f / LINE_CHANNELS;
    x += cosf(a);
    y += sinf(a);
    count++;
  }
  const float length = count ? sqrtf(x * x + y * y) / count : 0.0f;
  if (reach) *reach = length;
  if (count == 0 || length < 0.25f) return false;
  float deg = atan2f(y, x) * 57.29578f;
  if (deg < 0.0f) deg += 360.0f;
  if (deg >= 359.95f) deg = 0.0f;  // -0.0001 would show as 360
  *angleDeg = deg;
  return true;
}

// Remembers where a line was first seen: the direction of the first channels
// to see it since the line sensors were last all clear, and of the latest.
// Feed it every line message in order, so a late reader still gets the first.
class LineTracker {
 public:
  void feed(uint16_t channels) {
    if (!channels) {
      waiting_ = true;  // off the line: the next sighting is a new line
      return;
    }
    float deg;
    const bool clear = lineDirection(channels, &deg, &reach_);
    if (!clear) return;  // no clear direction (its middle is on the line)
    if (waiting_) {
      first_ = deg;
      lines_++;
      waiting_ = false;
    }
    last_ = deg;
  }

  uint32_t lines() const { return lines_; }    // +1 each time a line is first seen
  float firstDeg() const { return first_; }    // where it was first seen
  float lastDeg() const { return last_; }      // where it was seen most recently
  float reach() const { return reach_; }       // how far from the middle, latest (see lineDirection)

 private:
  bool waiting_ = true;
  uint32_t lines_ = 0;
  float first_ = 90.0f, last_ = 90.0f, reach_ = 1.0f;
};

// Rebuilds messages from received bytes, one byte at a time. It finds the
// start markers, so it picks up mid-stream and recovers after a bad byte
// by waiting for the next message.
class Parser {
 public:
  // True when this byte completes a message with a good CRC
  bool feed(uint8_t byte) {
    switch (pos_) {
      case 0:
        if (byte == START_1) pos_ = 1;
        return false;
      case 1:
        if (byte == START_2) pos_ = 2;
        else if (byte != START_1) pos_ = 0;  // AA AA 55 still starts a message
        return false;
      case 2:
        buf_[0] = byte;  // type
        pos_ = 3;
        return false;
      case 3:
        // A damaged length would make it wait for too many bytes and
        // swallow the next message, so known types must have their length
        if (byte > MAX_PAYLOAD || (payloadLength(buf_[0]) && byte != payloadLength(buf_[0]))) {
          pos_ = 0;
          bad_++;
          return false;
        }
        buf_[1] = byte;  // length
        pos_ = 4;
        return false;
      default:
        break;
    }
    // From here buf_ holds type, length, sequence, payload, then the CRC
    buf_[pos_ - 2] = byte;
    pos_++;
    const uint8_t total = 2 + 3 + buf_[1] + 1;  // markers, header, payload, CRC
    if (pos_ < total) return false;
    pos_ = 0;
    if (crc8(buf_, 3 + buf_[1]) != byte) {
      bad_++;
      return false;
    }
    return true;
  }

  uint8_t type() const { return buf_[0]; }
  uint8_t length() const { return buf_[1]; }
  uint8_t sequence() const { return buf_[2]; }
  const uint8_t* payload() const { return buf_ + 3; }
  uint32_t badMessages() const { return bad_; }

 private:
  uint8_t buf_[3 + MAX_PAYLOAD + 1] = {};
  uint8_t pos_ = 0;
  uint32_t bad_ = 0;
};

}  // namespace ball_link

#endif
