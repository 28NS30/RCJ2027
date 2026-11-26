#include <core_act.h>
#include <ball_link.h>
GyroData gyroData;
RobotState robot;
BallData ballData;
LineData lineData;
SonarData sonarData;
CalData calData;
GoalData goalData;
MotionCommand motionCommand;
// --- OLED OBJECT ---
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

static const uint8_t motorDirPins[MOTOR_COUNT] = MOTOR_DIR_PINS;
static const uint8_t motorPwmPins[MOTOR_COUNT] = MOTOR_PWM_PINS;

// The sense board just saw a line: stop now, the loop catches up after.
// Not while the act board is already holding at a line (line_stop_arm)
static volatile bool lineFlagged = false, lineStopArmed = true;
static void onLineSignal() {
    if (lineStopArmed) MotorStop();
    lineFlagged = true;
}

void line_stop_arm(bool armed) {
    lineStopArmed = armed;
}

// ===== Camera timing: what DMA would save =====
// The core copies each byte from the camera's UART into CAMERA_LINK's buffer
// in an interrupt. DMA would do that copy in hardware, so the interrupt's
// time is exactly what it would save. update_camera() still has to run with
// DMA (it parses the bytes), so its time is shown apart. print_camera_timing()
// reports both, and the gaps between GOALS messages, once a second.
// Cycle counts come from the CPU's cycle counter (the core turns it on).
static volatile uint32_t irqCount = 0, irqCycles = 0, irqMaxCycles = 0;
static void timedCameraInterrupt() {
    const uint32_t start = ARM_DWT_CYCCNT;
    CAMERA_LINK_HANDLER();
    const uint32_t cycles = ARM_DWT_CYCCNT - start;
    irqCount = irqCount + 1;
    irqCycles = irqCycles + cycles;
    if (cycles > irqMaxCycles) irqMaxCycles = cycles;
}

// update_camera()'s own cost, and the gaps between GOALS messages as the loop
// read them (so they include the loop's own delays). Reset every report.
struct CameraTiming {
    uint32_t calls = 0, cycles = 0, maxCycles = 0;
    uint32_t gaps = 0, gapSumUs = 0, gapMinUs = UINT32_MAX, gapMaxUs = 0;
};
static CameraTiming cameraTiming;

void print_camera_timing() {
    static bool started = false;
    static uint32_t lastMs = 0, lastIrqCount = 0, lastIrqCycles = 0, lastBytes = 0;
    const uint32_t now = millis();
    if (started && now - lastMs < 1000) return;

    // Monotonic interrupt totals: take the difference, no need to stop it
    const uint32_t count = irqCount, cycles = irqCycles, maxCycles = irqMaxCycles;
    irqMaxCycles = 0;  // may miss one interrupt's maximum, harmless
    const CameraTiming t = cameraTiming;
    cameraTiming = CameraTiming();
    if (started) {
        const float seconds = (now - lastMs) / 1000.0f;
        const float cyclesPerUs = F_CPU_ACTUAL / 1e6f;
        const float irqUs = (cycles - lastIrqCycles) / cyclesPerUs;
        Serial.printf("CAMTIME: seconds=%.2f bytes=%lu messages=%lu gap_min_us=%lu gap_avg_us=%lu gap_max_us=%lu"
                      "  irq=%lu irq_us=%.1f irq_max_us=%.2f irq_cpu=%.4f%%"
                      "  read_calls=%lu read_us=%.1f read_max_us=%.2f\n",
                      seconds, goalData.bytes - lastBytes, t.gaps, t.gaps ? t.gapMinUs : 0,
                      t.gaps ? t.gapSumUs / t.gaps : 0, t.gapMaxUs,
                      count - lastIrqCount, irqUs, maxCycles / cyclesPerUs, irqUs / (seconds * 1e4f),
                      t.calls, t.cycles / cyclesPerUs, t.maxCycles / cyclesPerUs);
    }
    started = true;
    lastMs = now;
    lastIrqCount = count;
    lastIrqCycles = cycles;
    lastBytes = goalData.bytes;
}

// True if a line was flagged since the last call or is still seen. A line
// shorter than one loop still stops the robot for that loop.
bool line_flag() {
    return digitalReadFast(PIN_0) || digitalReadFast(PIN_1);
}

bool line_stop() {
    const bool flagged = lineFlagged;
    lineFlagged = false;
    return flagged || line_flag();
}

// ===== Kicker =====
// 12 V -> boost -> P-MOS (KICKER_CHARGE_PIN) -> 20000 uF capacitor -> solenoid,
// let go by KICKER_FIRE_PIN. The sequence and the times are the team's
// (upstream src/act_kicker.cpp, 2026-11-22):
//  - Charging: for the first KICKER_RAMP_MS the P-MOS is switched at 1 kHz, on
//    for a share of each millisecond that grows from none to all, so the empty
//    capacitor doesn't pull a surge. Then fully on until KICKER_CHARGE_MS
//    after the start, then off: ready.
//  - Kicking: charging off, KICKER_DEAD_US, then the fire pin on for
//    KICKER_FIRE_US.
//  - The two are never on together.
// The 1 kHz switching is a timer interrupt, not analogWrite: pin 33 shares its
// PWM timer (FlexPWM2.0) with pin 4, motor 3, so setting pin 33 to 1 kHz would
// set motor 3's too. The kick's two waits use the same timer, so the fire pin
// goes off on time whatever the loop is doing (an OLED redraw holds it 25 ms).
constexpr uint32_t KICKER_RAMP_MS = 1000;     // the gentle start
constexpr uint32_t KICKER_CHARGE_MS = 10000;  // charging in all, the ramp included
constexpr uint32_t KICKER_PERIOD_US = 1000;   // 1 kHz, slow enough for the P-MOS to switch fully
constexpr uint32_t KICKER_EDGE_US = 20;       // shorter than this on (or off) isn't switched for
constexpr uint32_t KICKER_DEAD_US = 2000;     // charging off -> fire pin on
constexpr uint32_t KICKER_FIRE_US = 10000;    // how long the fire pin stays on

static IntervalTimer kickerTimer;
static volatile KickerState kickerState = KICKER_IDLE;
static volatile uint32_t kickerChargeStartMs = 0;
static volatile bool kickerChargeOn = false;  // the P-MOS, during the ramp
static bool kickerArmed = false;
static uint32_t kickerKicks = 0;

// The timer: the next edge of the ramp's switching, or the next step of a kick
static void kickerInterrupt() {
    switch (kickerState) {
    case KICKER_RAMP: {
        const uint32_t ms = millis() - kickerChargeStartMs;
        if (ms >= KICKER_RAMP_MS) {  // the ramp is over: fully on, kicker_update() ends the charge
            digitalWriteFast(KICKER_CHARGE_PIN, HIGH);
            kickerState = KICKER_HOLD;
            kickerTimer.end();
            break;
        }
        const uint32_t onUs = ms * KICKER_PERIOD_US / KICKER_RAMP_MS;  // of each period
        if (onUs < KICKER_EDGE_US || onUs > KICKER_PERIOD_US - KICKER_EDGE_US) {
            kickerChargeOn = onUs >= KICKER_EDGE_US;  // too short to switch: off (or on) all period
            digitalWriteFast(KICKER_CHARGE_PIN, kickerChargeOn ? HIGH : LOW);
            kickerTimer.begin(kickerInterrupt, KICKER_PERIOD_US);
        } else {
            kickerChargeOn = !kickerChargeOn;
            digitalWriteFast(KICKER_CHARGE_PIN, kickerChargeOn ? HIGH : LOW);
            kickerTimer.begin(kickerInterrupt, kickerChargeOn ? onUs : KICKER_PERIOD_US - onUs);
        }
        break;
    }
    case KICKER_DEAD:
        digitalWriteFast(KICKER_FIRE_PIN, HIGH);
        kickerState = KICKER_FIRING;
        kickerTimer.begin(kickerInterrupt, KICKER_FIRE_US);
        break;
    case KICKER_FIRING:
        digitalWriteFast(KICKER_FIRE_PIN, LOW);
        kickerState = KICKER_IDLE;  // kicker_update() starts the next charge
        kickerTimer.end();
        break;
    default:
        kickerTimer.end();
        break;
    }
}

// Both off. First thing in core_act_init
static void kickerOff() {
    pinMode(KICKER_FIRE_PIN, OUTPUT);
    digitalWriteFast(KICKER_FIRE_PIN, LOW);
    pinMode(KICKER_CHARGE_PIN, OUTPUT);
    digitalWriteFast(KICKER_CHARGE_PIN, LOW);
}

void kicker_arm(bool armed) {
    kickerArmed = armed;
    if (armed) return;
    // Stop charging. A kick under way finishes by itself
    noInterrupts();
    if (kickerState == KICKER_RAMP || kickerState == KICKER_HOLD || kickerState == KICKER_READY) {
        kickerTimer.end();
        digitalWriteFast(KICKER_CHARGE_PIN, LOW);
        kickerState = KICKER_IDLE;
    }
    interrupts();
}

void kicker_update() {
    if (kickerState == KICKER_IDLE && kickerArmed) {
        // Start charging
        digitalWriteFast(KICKER_FIRE_PIN, LOW);  // never both on
        kickerChargeOn = false;
        kickerChargeStartMs = millis();
        kickerState = KICKER_RAMP;
        kickerTimer.begin(kickerInterrupt, KICKER_PERIOD_US);
    } else if (kickerState == KICKER_HOLD && millis() - kickerChargeStartMs >= KICKER_CHARGE_MS) {
        digitalWriteFast(KICKER_CHARGE_PIN, LOW);
        kickerState = KICKER_READY;
    }
}

KickerState kicker_state() {
    return kickerState;
}

uint32_t kicker_kicks() {
    return kickerKicks;
}

uint32_t kicker_ms_to_ready() {
    if (kickerState != KICKER_RAMP && kickerState != KICKER_HOLD) return 0;
    const uint32_t charged = millis() - kickerChargeStartMs;
    return charged < KICKER_CHARGE_MS ? KICKER_CHARGE_MS - charged : 0;
}

bool kicker_kick() {
    noInterrupts();
    const bool ready = kickerState == KICKER_READY;
    if (ready) {
        digitalWriteFast(KICKER_CHARGE_PIN, LOW);  // it already is: charging ends before ready
        kickerState = KICKER_DEAD;
    }
    interrupts();
    if (!ready) return false;
    kickerTimer.begin(kickerInterrupt, KICKER_DEAD_US);
    kickerKicks++;
    return true;
}

void core_act_init() {
    kickerOff();  // before anything else
    Serial.begin(115200);
    Serial2.begin(115200);
    SENSE_LINK.begin(ball_link::BAUD);
    // The OLED redraw blocks for about 25 ms, which is 60 bytes of ball
    // messages: too close to the 64-byte default receive buffer
    static uint8_t senseLinkBuffer[256];
    SENSE_LINK.addMemoryForRead(senseLinkBuffer, sizeof(senseLinkBuffer));
    CAMERA_LINK.begin(ball_link::CAMERA_BAUD);
    // The camera sends 20 bytes a frame without being asked, so a stalled
    // loop lets them pile up: 64 + 256 bytes holds about 0.2 s at 80 fps
    static uint8_t cameraLinkBuffer[256];
    CAMERA_LINK.addMemoryForRead(cameraLinkBuffer, sizeof(cameraLinkBuffer));
    // After begin(), which installs the core's own handler: wrap it to time it
    attachInterruptVector(CAMERA_LINK_IRQ, timedCameraInterrupt);
    pinMode(LED_BUILTIN, OUTPUT);

    // Motor Initialization
    for (uint8_t i = 0; i < MOTOR_COUNT; i++) {
        pinMode(motorDirPins[i], OUTPUT);
        pinMode(motorPwmPins[i], OUTPUT);
        analogWrite(motorPwmPins[i], 0);
    }
    pinMode(SLP, OUTPUT);
    digitalWrite(SLP, HIGH);   // wake motor drivers

    pinMode(START_BUTTON, INPUT_PULLUP);
    pinMode(SW2, INPUT_PULLUP);
    pinMode(SW3, INPUT_PULLUP);

    // Line flag: read LOW (no line) while the sense board is off
    pinMode(PIN_0, INPUT_PULLDOWN);
    pinMode(PIN_1, INPUT_PULLDOWN);
    attachInterrupt(digitalPinToInterrupt(PIN_0), onLineSignal, RISING);
    attachInterrupt(digitalPinToInterrupt(PIN_1), onLineSignal, RISING);

    // Pulled up: with nothing driving it, it reads HIGH = no ball (a plain
    // input floats and can read LOW, have the ball, all the time)
    pinMode(BALL_POSESSION, INPUT_PULLUP);

    Wire.begin();
    Wire.setClock(400000); // Fast I2C for OLED

    if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C) &&
        !display.begin(SSD1306_SWITCHCAPVCC, 0x3D)) {
        Serial.println("OLED init failed at I2C addresses 0x3C and 0x3D");
        for (;;) {
            digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));
            delay(250);
        }
    }
    Serial.println("OLED initialized");

    display.clearDisplay();
    display.setTextColor(SSD1306_WHITE);
    drawMessage("Starting");
}

void update_gyro_sensor(){
  const int PACKET_SIZE = 19;
  uint8_t buffer[PACKET_SIZE];
  gyroData.exist = false; // Reset flag before read attempt

  while (Serial2.available() >= PACKET_SIZE){
    buffer[0] = Serial2.read();
    if(buffer[0] != 0xAA) continue;
    buffer[1] = Serial2.read();
    if(buffer[1] != 0xAA) continue;

    // Read remaining 17 bytes
    for (int i = 2; i < PACKET_SIZE; i++){
      buffer[i] = Serial2.read();
    }

    // --- Checksum: sum of bytes [2..16], mod 256 (uint8_t wraps) ---
    uint8_t esti_checksum = 0;
    for (int i = 2; i <= 16; i++){
      esti_checksum += buffer[i];
    }
    if(esti_checksum != buffer[18]) continue;

    // --- Extract angles (Little Endian, 0.01 deg) ---
    int16_t yaw_raw   = (int16_t)((buffer[4] << 8) | buffer[3]);
    int16_t pitch_raw = (int16_t)((buffer[6] << 8) | buffer[5]);
    int16_t roll_raw  = (int16_t)((buffer[8] << 8) | buffer[7]);

    if(abs(yaw_raw) <= 18000){
      gyroData.heading = yaw_raw * 0.01f;
      gyroData.exist = true;
      gyroData.ms = millis();
    }
    if(abs(pitch_raw) <= 18000) gyroData.pitch = pitch_raw * 0.01f;
    if(abs(roll_raw)  <= 18000) gyroData.roll  = roll_raw  * 0.01f;
    // Keep reading: drain all queued packets so the newest one wins
  }

  // How fast it's turning: the heading's change since the last call that had
  // a new packet, over the time between (so packets read together count right)
  static float rateHeading = 0.0f;
  static uint32_t rateUs = 0;
  static bool rateStarted = false;
  const uint32_t nowUs = micros();
  if (gyroData.exist && nowUs != rateUs) {
    if (rateStarted) gyroData.rate = remainderf(gyroData.heading - rateHeading, 360.0f) / ((nowUs - rateUs) * 1e-6f);
    rateHeading = gyroData.heading;
    rateUs = nowUs;
    rateStarted = true;
  } else if (rateStarted && nowUs - rateUs > 100000) {
    gyroData.rate = 0.0f;
  }

  // Pass each new heading on to the sense board (see include/ball_link.h),
  // which labels its readings with it for calibration
  if (gyroData.exist) {
    static uint8_t sequence = 0;
    uint8_t bytes[ball_link::HEADING_MESSAGE];
    SENSE_LINK.write(bytes, ball_link::encodeHeading(gyroData.heading, true, sequence++, bytes));
  }
}

void send_cal(uint8_t command, uint8_t spin) {
  static uint8_t sequence = 0;
  uint8_t bytes[ball_link::CAL_MESSAGE];
  SENSE_LINK.write(bytes, ball_link::encodeCal(command, spin, sequence++, bytes));
}

// Reads everything the sense board has sent and keeps the newest ball and
// line sensor channels
void update_ball_data() {
  static ball_link::Parser parser;
  static ball_link::LineTracker lineTracker;
  static bool received = false, lineReceived = false;
  static uint8_t lastSequence = 0;
  static bool lastSeen = false;
  static uint32_t lastMs = 0, lineMs = 0, sonarMs = 0;
  static uint32_t badSoFar = 0;

  while (SENSE_LINK.available()) {
    if (!parser.feed(SENSE_LINK.read())) continue;
    if (parser.type() == ball_link::MSG_CAL_STATUS) {
      ball_link::CalStatus status;
      if (!ball_link::decodeCalStatus(parser.payload(), parser.length(), &status)) continue;
      calData.state = status.state;
      calData.spin = status.spin;
      calData.readings = status.readings;
      calData.raw = status.raw;
      calData.updates++;
      continue;
    }
    if (parser.type() == ball_link::MSG_SONAR) {
      if (ball_link::decodeSonar(parser.payload(), parser.length(), sonarData.cm)) sonarMs = millis();
      continue;
    }
    if (parser.type() == ball_link::MSG_LINE) {
      uint16_t channels;
      if (!ball_link::decodeLine(parser.payload(), parser.length(), &channels)) continue;
      // Every message in order, so where the line was first seen survives a
      // late read (the loop busy with the OLED while the robot crosses it)
      lineTracker.feed(channels);
      lineData.channels = channels;
      lineData.lines = lineTracker.lines();
      lineData.firstAngle = lineTracker.firstDeg();
      lineData.angle = lineTracker.lastDeg();
      lineData.distance = lineTracker.reach();
      lineReceived = true;
      lineMs = millis();
      continue;
    }
    if (parser.type() != ball_link::MSG_BALL) continue;
    ball_link::Ball ball;
    if (!ball_link::decodeBall(parser.payload(), parser.length(), &ball)) continue;

    // A sense board reset restarts the count, which shows up as one big jump
    if (received) ballData.dropped += static_cast<uint8_t>(parser.sequence() - lastSequence - 1);
    lastSequence = parser.sequence();
    received = true;
    lastMs = millis();

    lastSeen = ball.seen;
    // Sense sends degrees from the front, counter-clockwise (the way its ports
    // are numbered); here 90 = ahead, CCW positive, 0 = right, as Vector_Motion.
    const float angle = fmodf(90.0f + ball.directionDeg, 360.0f);
    ballData.angle = angle;
    ballData.intensity = ball.intensity;
    ballData.confidence = ball.confidence;
    ballData.far = ball.far;
    ballData.received++;
  }
  ballData.dropped += parser.badMessages() - badSoFar;
  badSoFar = parser.badMessages();

  ballData.linked = received && millis() - lastMs < 50;
  ballData.seen = ballData.linked && lastSeen;
  lineData.linked = lineReceived && millis() - lineMs < 50;
  sonarData.linked = sonarMs != 0 && millis() - sonarMs < 200;
  lineData.seen = lineData.linked && lineData.channels != 0;
}

// Reads what the camera sent since the last loop. It sends a GOALS message
// after every frame and a status twice a second on its own, so this never
// asks and never waits: with nothing waiting it returns at once.
//
// The camera takes a while to boot, and its UART is dead (or noisy) until
// then; it can also restart. Nothing here waits for it: linked stays false
// until its first good message (goalData.received == 0 until then), and
// while the link is down nothing counts as dropped, since boot noise and a
// restart's fresh count are not lost messages.
void update_camera() {
  const uint32_t startCycles = ARM_DWT_CYCCNT;  // for print_camera_timing()
  static uint32_t lastMessageUs = 0;
  static ball_link::Parser parser;
  static bool received = false;
  static bool lastSeen[ball_link::GOAL_COUNT] = {};
  static uint8_t lastSequence = 0;
  static uint32_t lastMs = 0, badSoFar = 0;
  static uint32_t refused = 0;  // passed the CRC but held values no camera sends
  static bool spansArrived = false;  // a GOAL_SPANS message since the last GOALS one
  GoalView* views[ball_link::GOAL_COUNT];
  views[ball_link::GOAL_YELLOW] = &goalData.yellow;
  views[ball_link::GOAL_BLUE] = &goalData.blue;
  const bool wasLinked = goalData.linked;  // as of the last call

  // Every message waiting, oldest first, so the newest one wins
  while (CAMERA_LINK.available()) {
    goalData.bytes++;
    if (!parser.feed(CAMERA_LINK.read())) continue;
    if (parser.type() == ball_link::MSG_CAMERA_STATUS) {
      ball_link::CameraStatus status;
      if (!ball_link::decodeCameraStatus(parser.payload(), parser.length(), &status)) {
        refused++;
        continue;
      }
      goalData.fps = status.fps;
      goalData.exposureLocked = status.exposureLocked;
      goalData.whiteBalanceLocked = status.whiteBalanceLocked;
      continue;
    }
    if (parser.type() == ball_link::MSG_GOAL_SPANS) {
      ball_link::GoalSpan spans[ball_link::GOAL_COUNT];
      if (!ball_link::decodeGoalSpans(parser.payload(), parser.length(), spans)) {
        refused++;
        continue;
      }
      spansArrived = true;
      for (int i = 0; i < ball_link::GOAL_COUNT; i++) {
        // How wide, and its middle turned into the robot's angle like the goal's direction
        const float width = fmodf(spans[i].endDeg - spans[i].startDeg + 360.0f, 360.0f);
        float middle = fmodf(90.0f + CAMERA_CCW * (spans[i].startDeg + width / 2.0f - CAMERA_FRONT_DEG), 360.0f);
        if (middle < 0.0f) middle += 360.0f;
        views[i]->width = lastSeen[i] && width < 180.0f ? width : 0.0f;
        views[i]->middle = middle;
      }
      continue;
    }
    if (parser.type() != ball_link::MSG_GOALS) continue;
    ball_link::Goal goals[ball_link::GOAL_COUNT];
    if (!ball_link::decodeGoals(parser.payload(), parser.length(), goals)) {
      refused++;
      continue;
    }

    // Gaps count only while the link was up: the first message after the
    // camera boots or restarts (its count starts again at 0) isn't a loss
    if (wasLinked) goalData.dropped += static_cast<uint8_t>(parser.sequence() - lastSequence - 1);
    lastSequence = parser.sequence();
    received = true;
    lastMs = millis();
    goalData.received++;
    const uint32_t nowUs = micros();
    if (wasLinked) {
      const uint32_t gap = nowUs - lastMessageUs;
      cameraTiming.gaps++;
      cameraTiming.gapSumUs += gap;
      if (gap < cameraTiming.gapMinUs) cameraTiming.gapMinUs = gap;
      if (gap > cameraTiming.gapMaxUs) cameraTiming.gapMaxUs = gap;
    }
    lastMessageUs = nowUs;

    // No spans since the last GOALS message: this camera doesn't send them
    if (!spansArrived) goalData.yellow.width = goalData.blue.width = 0.0f;
    spansArrived = false;
    for (int i = 0; i < ball_link::GOAL_COUNT; i++) {
      lastSeen[i] = goals[i].seen;
      if (!lastSeen[i]) views[i]->width = 0.0f;
      if (!lastSeen[i]) continue;
      GoalView& view = *views[i];
      view.rawAngle = goals[i].directionDeg;
      float angle = fmodf(90.0f + CAMERA_CCW * (goals[i].directionDeg - CAMERA_FRONT_DEG), 360.0f);
      if (angle < 0.0f) angle += 360.0f;
      view.angle = angle;
      view.radius = goals[i].radius;
      view.pixels = goals[i].pixels;
    }
  }
  // Damaged messages likewise: noise while the camera boots isn't a loss
  if (wasLinked) goalData.dropped += parser.badMessages() - badSoFar;
  badSoFar = parser.badMessages();
  goalData.rejected = parser.badMessages() + refused;

  // Old data counts as missing. 4 frames' worth, so one lost message never
  // trips it: 50 ms at 80 fps, never less than that, and 150 ms until the
  // camera has said its fps
  uint32_t staleMs = 150;
  if (goalData.fps) {
    staleMs = 4000u / goalData.fps;
    if (staleMs < 50) staleMs = 50;
  }
  goalData.linked = received && millis() - lastMs < staleMs;
  for (int i = 0; i < ball_link::GOAL_COUNT; i++) views[i]->seen = goalData.linked && lastSeen[i];

  const uint32_t cycles = ARM_DWT_CYCCNT - startCycles;
  cameraTiming.calls++;
  cameraTiming.cycles += cycles;
  if (cycles > cameraTiming.maxCycles) cameraTiming.maxCycles = cycles;
}

void drawMessage(const char* msg) {
    display.clearDisplay();
    display.setTextSize(2);
    display.setCursor(0, 20);
    display.println(msg);
    display.display();
}

// ===== Motors =====
// What each motor was last sent, for print_motion's MOTORS line: the speed
// asked for (motor %, before the limit), the PWM written (0-255) and the
// direction pin's level
static float motorAsked[MOTOR_COUNT];
static int motorPwm[MOTOR_COUNT];
static bool motorDirHigh[MOTOR_COUNT];

void SetMotorSpeed(uint8_t port, float speed){
  if (port < 1 || port > MOTOR_COUNT) return;
  uint8_t i = port - 1;

  motorAsked[i] = speed;
  speed = constrain(speed, -MOTOR_SPEED_LIMIT, MOTOR_SPEED_LIMIT);
  if (speed == 0) {
    analogWrite(motorPwmPins[i], 0);
    motorPwm[i] = 0;
    return;
  }
  motorDirHigh[i] = speed < 0;
  motorPwm[i] = (int)(fabsf(speed) * 255.0f / 100.0f);
  digitalWrite(motorDirPins[i], motorDirHigh[i] ? HIGH : LOW);
  analogWrite(motorPwmPins[i], motorPwm[i]);
}

void MotorStop(){
  for (uint8_t i = 0; i < MOTOR_COUNT; i++) {
    analogWrite(motorPwmPins[i], 0);
    motorAsked[i] = 0.0f;
    motorPwm[i] = 0;
  }
  motionCommand = {0.0f, 0.0f, 0.0f, true};  // no printing here: the line interrupt calls this
}

// ===== Motion =====
// Wrap angle to (-180, 180]
static float wrap180(float a) {
  while (a > 180.0f)   a -= 360.0f;
  while (a <= -180.0f) a += 360.0f;
  return a;
}

bool gyro_fresh() {
  return gyroData.ms != 0 && millis() - gyroData.ms <= GYRO_STALE_MS;
}

// Current heading in the 90-forward convention
static float currentHeading() {
  return 90.0f - gyroData.heading;
}

// PD controller with a kick: rotation command to reach the target heading.
//  - While correcting: a kick (from standing the wheels need about min_omega to
//    turn the robot at all) plus P_factor per degree of error. The kick fades
//    as it turns, gone by kick_fade_dps: it gets it going and never pushes a
//    turn that's already under way. Standing, omega grows steadily with the
//    error: 19 at 6 deg, 21 at 10, 38.5 at 45.
//  - Within heading_threshold it settles: no correction until the error is
//    over heading_resume again (if that's the larger), so a small overshoot is
//    left alone instead of being kicked back.
//  - Always, settled or not: D_factor against how fast it's turning. It brakes
//    the turn as it comes in, and stops it coasting on once settled, which is
//    what swung it past and back (the wobble). The gyro's rate is how fast the
//    error is changing: the heading here is 90 - the gyro's. With the kick gone
//    once it's turning, the turn settles where P x error = D x rate: 2 deg a
//    second per degree off (180 at 90 deg off, 90 at 45; near the band, where
//    the kick still helps, about 25 at 6-10), so it comes in slower the nearer
//    it gets.
//  - No gyro packet for GYRO_STALE_MS: no correction at all. The heading would
//    be stuck at its last value, so it would keep turning, round and round.
static float headingCorrection(float target_heading) {
  static bool settled = false;
  if (!gyro_fresh()) return 0.0f;
  const float e = wrap180(target_heading - currentHeading());
  if (fabsf(e) <= robot.heading_threshold) settled = true;
  else if (fabsf(e) > robot.heading_resume) settled = false;
  const float kick = robot.min_omega * fmaxf(0.0f, 1.0f - fabsf(gyroData.rate) / robot.kick_fade_dps);
  const float drive = settled ? 0.0f : copysignf(kick + robot.P_factor * fabsf(e), e);
  return drive + robot.D_factor * gyroData.rate;
}

void RobotIKControl(float vx, float vy, float omega) {
  motionCommand = {vx, vy, omega, false};
  // Inverse kinematics: wheel speed = projection of (vx, vy) on wheel axis + omega
  float wheel[MOTOR_COUNT] = {-0.643f * vx + 0.766f * vy + omega,
                              -0.643f * vx - 0.766f * vy + omega,
                               0.707f * vx - 0.707f * vy + omega,
                               0.707f * vx + 0.707f * vy + omega};
  // A wheel past MOTOR_SPEED_LIMIT: all four down together, so it keeps its
  // direction and turn. Cut off one at a time it would go off at an angle (90
  // deg off heading, driving at 45 deg, wheel 4 asks for 106).
  float most = 0.0f;
  for (float w : wheel) most = fmaxf(most, fabsf(w));
  const float scale = most > MOTOR_SPEED_LIMIT ? MOTOR_SPEED_LIMIT / most : 1.0f;
  for (uint8_t i = 0; i < MOTOR_COUNT; i++) SetMotorSpeed(i + 1, wheel[i] * scale);
}

// Robot-frame motion; rot_V nudges the target heading. No limit here (it was
// 45..135): whatever sets robot_heading limits it (act.cpp's goal facing does)
void Vector_Motion(float Vx, float Vy, float rot_V) {
  robot.robot_heading = 90.0f + remainderf(robot.robot_heading + rot_V - 90.0f, 360.0f);
  RobotIKControl(Vx, Vy, headingCorrection(robot.robot_heading));
}

void print_motion() {
  static uint32_t lastPrint = 0;
  if (millis() - lastPrint < 50) return;
  lastPrint = millis();
  if (motionCommand.stopped) {
    Serial.println("MOVE: stopped");
  } else {
    Serial.printf("MOVE: vx=%.1f vy=%.1f omega=%.1f target=%.1f heading=%.1f rate=%.0f%s\n", motionCommand.vx,
                  motionCommand.vy, motionCommand.omega, robot.robot_heading, currentHeading(), gyroData.rate,
                  gyro_fresh() ? "" : " NO GYRO: not holding heading");
  }
  // What each motor was actually sent: the speed asked for (motor %), then the
  // direction pin's level and the PWM (0-255) written to it
  Serial.print("MOTORS:");
  for (uint8_t i = 0; i < MOTOR_COUNT; i++) {
    Serial.printf("  %d: %+6.1f -> dir=%s pwm=%3d", i + 1, motorAsked[i], motorDirHigh[i] ? "HIGH" : "LOW ",
                  motorPwm[i]);
  }
  Serial.println();
}
