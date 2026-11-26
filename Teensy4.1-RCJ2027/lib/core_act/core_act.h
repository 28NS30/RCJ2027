#ifndef CORE_ACT_H
#define CORE_ACT_H
#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

// --- OLED Configuration ---
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_RESET -1

// --- Motor Pins (index = SetMotorSpeed port) ---
// Pin 8 (motor 4's direction) is also Serial2's TX. It works because
// core_act_init makes it an output after Serial2.begin, and nothing sends on
// Serial2 (the gyro only talks). Send to the gyro and motor 4 breaks.
//               port:  1   2   3   4
#define MOTOR_DIR_PINS { 6, 10,  9,  8}   // 方向控制腳
#define MOTOR_PWM_PINS { 2,  5,  4,  3}   // PWM 控制腳
#define MOTOR_COUNT 4
#define MOTOR_SPEED_LIMIT 100.0f          // |speed| cap in percent

#define SLP 11
#define BALL_POSESSION 38
// Kicker, as the team wired it (upstream src/act_kicker.cpp, 2026-11-22)
#define KICKER_CHARGE_PIN 33  // HIGH = the P-MOS that charges the capacitor is on
#define KICKER_FIRE_PIN 32    // HIGH = the capacitor empties through the solenoid
#define START_BUTTON 27 // button 1 (SW1), pressed = LOW (INPUT_PULLUP)
#define SW2 26          // button 2: turns the OLED on and off during a run
#define SW3 31          // button 3, not used yet

// Line flag from the sense board's pins 0 and 1: both HIGH while a line
// sensor sees a line. An interrupt on either stops the motors the moment it
// goes high, even while the loop is busy (an OLED redraw takes about 25 ms).
#define PIN_0 0
#define PIN_1 1

// UART from the sense board, see include/ball_link.h. RX8 (pin 34) comes
// from the sense board's TX8 (pin 35), plus ground.
#define SENSE_LINK Serial8

// UART from the goal camera, see the camera messages in include/ball_link.h.
// RX3 (pin 15) comes from the camera's TX (A19), plus ground. TX3 (pin 14)
// to its RX (A18) is unused: the camera sends without being asked. The same
// port and pins as the team's code.
#define CAMERA_LINK Serial3
// Serial3's interrupt and the core's handler for it, which
// print_camera_timing() times. Change them along with CAMERA_LINK.
#define CAMERA_LINK_IRQ IRQ_LPUART2
#define CAMERA_LINK_HANDLER IRQHandler_Serial3

// Turns the camera's angle into the robot's (90 = ahead, CCW positive).
// CAMERA_FRONT_DEG: the camera's raw angle ("raw" in the GOAL serial line)
// with a goal straight ahead: the top of its picture. Checked on the robot
// 2026-11-14 (the yellow goal straight behind then read 86, about 270 - 180).
// CAMERA_CCW: +1 if the raw angle goes up as the goal moves round to the
// robot's left, -1 if it goes down. Checked on the robot 2026-11-15: turning
// it by hand, the blue goal's heading on the start screen stayed put. +1 because
// the camera looks up into the 360 mirror: seen from below the world is
// mirrored, and the image's y-down angle mirrors it back (main.py's two flips
// only turn it 180 deg). The goalie in the RRCJ2027 fork (same camera, same
// 180 deg turn) agrees: its own goal behind reads 275 and behind-left 235.
// To check: on the start screen, turn the robot by hand with the goal in view.
// The goal's heading there should stay put; if it moves twice as far as the
// robot turns, this is the wrong way round.
constexpr float CAMERA_FRONT_DEG = 270.0f;
constexpr float CAMERA_CCW = 1.0f;

struct GyroData {
    float heading = 0.0f;
    float pitch = 0.0f;
    float roll = 0.0f;
    bool exist = false;   // true only if a valid packet arrived this update
    float rate = 0.0f;    // deg a second the heading is changing, from one new packet
                          // to the next (same sign as heading); 0 after 100 ms with none
    uint32_t ms = 0;      // millis() of the last valid packet, 0 = none yet
};
constexpr uint32_t GYRO_STALE_MS = 100;  // no packet for longer: the heading isn't held (gyro_fresh)
bool gyro_fresh();        // a gyro packet in the last GYRO_STALE_MS

// Heading convention: 90 = facing forward (field frame), CCW positive
struct RobotState {
    float robot_heading = 90.0f;     // target heading used by Vector_Motion
    float heading_threshold = 3.0f;  // deg: inside this it settles, no correction...
    float heading_resume = 6.0f;     // deg: ...until the error is over this again. Keep it above
                                     // heading_threshold, or it hunts at the edge
    float P_factor = 0.5f;           // omega per degree of heading error, on top of the kick
    float min_omega = 16.0f;         // motor %, the kick added to it while correcting. The
                                     // wheels need about this to turn it from standing:
                                     // driving at 22 puts 14-17 on them
    float kick_fade_dps = 30.0f;     // deg a second: the kick fades out as it turns this fast,
                                     // so it only gets it going, never speeds up a turn
    float D_factor = 0.05f;          // omega per deg a second it's turning, against the turn:
                                     // brakes it so it doesn't swing past and back (the wobble).
                                     // Still wobbles: raise it. Creeps up on the heading: lower it
};

// Ball from the sense board, kept up to date by update_ball_data()
struct BallData {
    bool linked = false;      // messages arrived in the last 50 ms
    bool seen = false;        // linked, and the sense board sees the ball
    float angle = 90.0f;      // same convention as heading: 90 = ahead, CCW positive
    float intensity = 0.0f;   // higher = closer
    float confidence = 0.0f;  // 0-1, how concentrated the ball is in one direction
    bool far = false;         // no 40 kHz port sees it, only 38 kHz: beyond about 1.2 m
    uint32_t dropped = 0;     // messages lost or damaged on the way
    uint32_t received = 0;    // goes up by one for each new reading
};

// Ultrasonic distances from the sense board, kept up to date by update_ball_data()
struct SonarData {
    bool linked = false;  // a reading arrived in the last 200 ms
    uint16_t cm[4] = {0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF};  // front, right, back, left;
                          // 0xFFFF (ball_link::SONAR_NONE) = no echo, nothing near
};

// The sense board's answers during the onboard ball calibration (see MSG_CAL
// in include/ball_link.h), kept up to date by update_ball_data()
struct CalData {
    uint32_t updates = 0;   // +1 for each answer, so a change means a new one
    uint8_t state = 0;      // ball_link::CAL_IDLE ...
    uint8_t spin = 0;       // ball_link::SPIN_FAR ...
    uint16_t readings = 0;  // readings recorded in that spin
    float raw = 0.0f;       // that spin's average raw intensity
};

// Line sensors on the sense board, kept up to date by update_ball_data()
struct LineData {
    bool linked = false;      // messages arrived in the last 50 ms
    bool seen = false;        // linked, and some channel sees a line
    uint16_t channels = 0;    // bit i = channel i sees a line, see ball_link::lineDirection
    uint32_t lines = 0;       // +1 each time a line is first seen (after all sensors were clear)
    float firstAngle = 90.0f; // which way the line was when first seen, same convention as ballData
    float angle = 90.0f;      // which way it was most recently seen. Both are kept
                              // while the channels give no clear direction
    float distance = 1.0f;    // how far it is from the robot's middle, in line sensor ring
                              // radii: 1 = under the ring, 0 = under the middle (latest)
};

// One goal as the camera sees it
struct GoalView {
    bool seen = false;        // linked, and the camera sees this goal
    float angle = 90.0f;      // same convention as ballData: 90 = ahead, CCW positive
    float rawAngle = 0.0f;    // as the camera sent it, for setting CAMERA_FRONT_DEG
    float radius = 0.0f;      // pixels from the mirror centre to the goal's inner edge, higher = farther
    uint16_t pixels = 0;      // goal pixels the camera matched
    float width = 0.0f;       // degrees from one end of the goal to the other as the camera
                              // sees it. 0 = not known: the camera doesn't send it (an older
                              // main.py), or the goal isn't seen
    float middle = 90.0f;     // halfway between its two ends, same convention as angle
};

// Both goals from the camera, kept up to date by update_camera(). angle,
// rawAngle, radius and pixels keep their last values while a goal is out of
// view. Before acting on a goal, check seen: it goes false when the goal is
// out of view AND when the camera's messages stop (linked).
struct GoalData {
    bool linked = false;      // GOALS messages are arriving: the last one is under
                              // 4 frames old (at least 50 ms; 150 ms until the fps is known)
    GoalView yellow;
    GoalView blue;
    uint32_t received = 0;    // goes up by one for each camera frame, so a change
                              // means new goal data. 0 = not heard from yet: the
                              // camera takes a while to boot, its UART dead till then
    uint32_t dropped = 0;     // messages lost or damaged while the link was up
    uint32_t bytes = 0;       // diagnostics: every byte that came in on CAMERA_LINK,
    uint32_t rejected = 0;    // and messages refused (damaged or not the camera's), boot
                              // noise included. No bytes = nothing on the wire; bytes but
                              // no frames = the wrong format or baud rate
    uint8_t fps = 0;          // the camera's own frame rate, from its status message
    bool exposureLocked = false;     // the camera froze its exposure and gain
    bool whiteBalanceLocked = false; // and its white balance (usually left automatic)
};

extern GyroData gyroData;
extern RobotState robot;
extern BallData ballData;
extern LineData lineData;
extern SonarData sonarData;
extern CalData calData;
extern GoalData goalData;
extern Adafruit_SSD1306 display;

void core_act_init();
void update_gyro_sensor();
void update_ball_data();   // call every loop: ball and line sensors from the sense board
void update_camera();      // call every loop
void print_camera_timing(); // call every loop: prints CAMTIME: once a second
void send_cal(uint8_t command, uint8_t spin);  // a ball_link::CAL_... command to the sense board
bool line_flag();          // PIN_0 or PIN_1 is HIGH: the sense board sees a line now
bool line_stop();          // call every loop: true if the flag went up since the last call or is up now
void line_stop_arm(bool armed); // false: the flag no longer stops the motors (it already knows the line)
void drawMessage(const char* msg);

// --- Kicker ---
// See the kicker section in core_act.cpp. Both pins are off from
// core_act_init on; nothing charges until kicker_arm(true).
enum KickerState : uint8_t {
    KICKER_IDLE,    // not charging (not armed, or about to start)
    KICKER_RAMP,    // charging, the first second: switched on and off so it starts gently
    KICKER_HOLD,    // charging, fully on
    KICKER_READY,   // charged, charging off: kicker_kick() fires
    KICKER_DEAD,    // kicking: charging off, the short wait before the fire pin
    KICKER_FIRING,  // kicking: the fire pin is on
};
void kicker_arm(bool armed);  // true: charge now, and again after every kick. false: stop
                              // charging (what the capacitor holds stays in it)
void kicker_update();         // call every loop
KickerState kicker_state();
bool kicker_kick();           // fires if it's ready and returns true; otherwise does nothing
uint32_t kicker_kicks();      // kicks so far
uint32_t kicker_ms_to_ready(); // while it charges: ms until it's ready. Otherwise 0

// --- Motors ---
void SetMotorSpeed(uint8_t port, float speed);   // port 1-4, speed -100..100
void MotorStop();

// --- Motion ---
void RobotIKControl(float vx, float vy, float omega);
void Vector_Motion(float Vx, float Vy, float rot_V);

// What the wheels were last asked for, for debugging: RobotIKControl's vx, vy
// and omega (omega includes the gyro's heading correction). stopped after
// MotorStop(), until the next RobotIKControl.
struct MotionCommand {
    float vx = 0.0f, vy = 0.0f, omega = 0.0f;
    bool stopped = true;
};
extern MotionCommand motionCommand;
void print_motion();       // call every loop: prints MOVE: vx vy omega target heading, then MOTORS: what each motor was sent, every 50 ms
#endif
