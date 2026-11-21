// Act board tests, on their own: no ball chasing, no camera. Pick one with
// TEST, build with program_name = tests/act_tests, and press button 1 to
// start. The MOVE and MOTORS lines (core_act's print_motion) every 50 ms say
// what it asks of the wheels and what each motor was sent.
//  - HOLD_HEADING: sits still holding the heading it had at power-up (90, as
//    act.cpp does now). For tuning the heading control: turn it by hand and
//    watch heading, omega and rate come back.
//  - STRAIGHT: straight ahead at TEST_SPEED, holding its heading: the wheels
//    and the heading hold alone.
//  - BALL_AHEAD: the same, but only while the ball is within 5 deg of ahead.
//  - TO_LINE: forward at TEST_SPEED until the sense board flags a line, then
//    stopped (press reset to go again).
#include <Arduino.h>
#include <core_act.h>

enum Test { HOLD_HEADING, STRAIGHT, BALL_AHEAD, TO_LINE };
constexpr Test TEST = HOLD_HEADING;
constexpr float TEST_SPEED = 30.0f;  // motor percent

void setup() {
  core_act_init();
  MotorStop();
  drawMessage("Press BTN");
  while (digitalRead(START_BUTTON) == HIGH) update_gyro_sensor();
  delay(200);  // debounce
  drawMessage("Testing");
}

void loop() {
  update_gyro_sensor();
  update_ball_data();
  robot.robot_heading = 90.0f;  // the way it faced at power-up
  static bool atLine = false;
  switch (TEST) {
    case HOLD_HEADING:
      Vector_Motion(0.0f, 0.0f, 0.0f);
      break;
    case STRAIGHT:
      Vector_Motion(0.0f, TEST_SPEED, 0.0f);
      break;
    case BALL_AHEAD:
      if (ballData.seen && fabsf(ballData.angle - 90.0f) < 5.0f) Vector_Motion(0.0f, TEST_SPEED, 0.0f);
      else MotorStop();
      break;
    case TO_LINE:
      atLine = atLine || line_stop();
      if (atLine) MotorStop();
      else Vector_Motion(0.0f, TEST_SPEED, 0.0f);
      break;
  }
  print_motion();
}
