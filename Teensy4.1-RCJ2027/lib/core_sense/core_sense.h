#ifndef CORE_SENSE_H
#define CORE_SENSE_H
#include <Arduino.h>

#define LINE_SCAN_BUTTON 36

// UART to the act board, see include/ball_link.h. TX8 (pin 35) goes to the
// act board's RX8 (pin 34), RX8 (pin 34) to its TX8 (pin 35), plus ground.
#define ACT_LINK Serial8

// Line flag, wired to the act board's pins 0 and 1. Both HIGH while a line
// sensor sees a line, so the act board can stop at once (both, so it works
// whichever way the two wires go). Where the line is goes over ACT_LINK.
#define PIN_0 0
#define PIN_1 1

// 20 IR ports on the 2026-11 board, port N is out N on the board and index
// N-1. Which way each points and which receiver it has (TSSP4038 38 kHz ->
// far, TSOP4840 40 kHz -> near) are in include/ball_ports_cal.h, fitted by
// tools/calibrate.py from the board's table in include/ball_ports.h
#define IR_COUNT 20
#define LS_BRIGHTNESS 24

// Line sensor: 16-channel mux, select pins S0-S3, analog outputs M1 / M2
#define LS_S0 16
#define LS_S1 17
#define LS_S2 18
#define LS_S3 19
#define LS_M1 14 // channel 0-15
#define LS_M2 15 // reserved, channel 16-31
#define LS_COUNT 16 // channels in use (M1 only), 32 when M2 is used

// Ultrasonic sensors (HC-SR04 style): front, right, back, left, the order of
// ball_link's sonar message. A 10 us pulse on the trigger, then the echo pin
// is high for as long as the sound took there and back.
#define US_COUNT 4
extern const uint8_t US_TRIG[US_COUNT];  // 25, 37, 40, 41
extern const uint8_t US_ECHO[US_COUNT];  // 26, 27, 28, 31

extern const uint8_t IR_PINS[IR_COUNT];
extern uint16_t irValue[IR_COUNT]; // higher = ball closer
extern uint16_t irSamples;         // samples per sensor behind the current irValue

// Gyro heading from the act board over ACT_LINK, kept up to date by update_act_link()
struct ActHeading {
    bool fresh = false;      // a heading arrived in the last 50 ms
    float heading = 0.0f;    // the gyro's yaw, degrees, -180..180
    uint32_t ms = 0;         // when it arrived
};
extern ActHeading actHeading;

// The latest onboard calibration command from the act board (see MSG_CAL in
// include/ball_link.h), kept by update_act_link() until the program takes it
struct CalCommand {
    bool pending = false;  // a command arrived that hasn't been handled yet
    uint8_t command = 0;   // ball_link::CAL_START ...
    uint8_t spin = 0;      // ball_link::SPIN_FAR ...
};
extern CalCommand calCommand;

extern uint16_t lsRaw[32];    // last analog reading per line sensor channel
extern uint16_t avg_ls[32];   // threshold per line sensor channel
extern uint32_t lineState;    // bit = 0 when reading below threshold for 2 scans in a row
extern uint16_t sonarCm[US_COUNT];  // front, right, back, left: median of the last 3 readings,
                                    // ball_link::SONAR_NONE = no echo (nothing near)

void core_sense_init();
void update_ball_sensor();
void update_act_link();       // call every loop
void fast_update_line_sensor();
bool calibrate_line_sensor(); // true while scanning
uint32_t line_channels();     // bit i set = channel i sees a line (lineState inverted)
void set_line_flag(bool line); // PIN_0 and PIN_1 to the act board
bool update_sonar();           // call every loop: fires the ultrasonics in turn, true when new readings are in
#endif
