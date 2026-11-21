#include <Arduino.h>
#include <core_act.h>
#include <ball_link.h>

// ===== OLED =====
// 128x64: top bar (y 0-10) with the gyro heading and page number, page body below.
#define UI_BODY_Y 12
int uiPage = 0;
bool lineHolding = false;  // a line is limiting the motion (limitByLine)
float planVx = 0.0f, planVy = 0.0f;  // what the plan wants, before the acceleration limit and lines, motor %

void drawTopBar() {
  display.setTextSize(1);
  display.setCursor(0, 0);
  display.print("H ");
  display.print(gyroData.heading, 1);
  if (line_flag()) {
    display.setCursor(70, 0);
    display.print("LINE");
  }
  display.setCursor(110, 0);
  display.print(uiPage + 1);
  display.drawFastHLine(0, 10, SCREEN_WIDTH, SSD1306_WHITE);
}

// "Y 90 d106" (d = the camera's radius, higher = farther), or "Y -" when the
// camera can't see that goal
void drawGoal(char name, const GoalView& goal) {
  if (goal.seen) display.printf("%c %.0f d%.0f", name, goal.angle, goal.radius);
  else display.printf("%c -", name);
}

void drawFacing();

void drawPage() {
  display.clearDisplay();
  drawTopBar();
  switch (uiPage) {
    case 0:  // motion, plan, ball, goal, line
      // what the wheels were last asked for (RobotIKControl), 0 when stopped
      display.setCursor(0, UI_BODY_Y);
      display.printf("vx %.0f vy %.0f w %.1f", motionCommand.vx, motionCommand.vy, motionCommand.omega);
      // what the plan wants: its target, before the acceleration limit and any line
      display.setCursor(0, UI_BODY_Y + 10);
      display.printf("plan vx %.0f vy %.0f", planVx, planVy);
      // ball from the sense board
      display.setCursor(0, UI_BODY_Y + 20);
      if (!ballData.linked) {
        display.print("Ball: no link");
      } else if (!ballData.seen) {
        display.print("Ball: none");
      } else {
        display.print("Ball ");
        display.print(ballData.angle, 0);
        display.print(" I ");
        display.print(ballData.intensity, 0);
      }
      // goals from the camera: Y(ellow) and B(lue), each its angle and the
      // camera's distance (d), or "-" out of view. Raw angles: GOAL serial line
      display.setCursor(0, UI_BODY_Y + 30);
      if (!goalData.linked) {
        // never heard from = still booting (or not plugged in); heard, then stopped = lost
        display.print(goalData.received == 0 ? "Goal: waiting for cam" : "Goal: camera lost");
      } else {
        drawGoal('Y', goalData.yellow);
        display.print(' ');
        drawGoal('B', goalData.blue);
      }
      // line sensors over the link: which way (a) and how far from the middle
      // (d, 1 = under the sensor ring); "hold" while it limits the motion
      display.setCursor(0, UI_BODY_Y + 40);
      if (!lineData.linked) {
        display.print("Line: no link");
      } else if (!lineData.seen) {
        display.print(lineHolding ? "Line: none hold" : "Line: none");
      } else {
        display.printf("Line a%.0f d%.2f%s", lineData.angle, lineData.distance, lineHolding ? " hold" : "");
      }
      break;
    case 1:  // faceGoalTest, see there: the FACE serial line on the screen
      drawFacing();
      break;
  }
  display.display();
}

// ===== Get behind the ball =====
// No real units: distances are in "radii" of a circle round the ball (where
// the ball reads ORBIT_INTENSITY), speeds are motor percent.

// How far away the ball is: exp((ORBIT_INTENSITY - intensity) / INTENSITY_FALLOFF) radii.
// On the 2026-11-08 calibration (old board) the ball read about 15 at a hand's
// width, 11.5 at about 60 cm and 7.7 at about 1.2 m. The 2026-11-21 board reads
// 34.4, 13.0 and 6.1, so the three numbers below were rescaled to keep a hand's
// width at 1.41 radii and 60 cm at 1.76, as before (1.2 m: 1.88, was 2.23).
// With the old numbers a hand's width was 0.42 radii, deep inside the circle,
// so it backed out, lined up, went in, backed out... Old numbers: 20.5, 16.5, 16.
// Refitted without ports 6 and 8 (2026-11-21 11:04 spins) it reads 34.1, 11.5
// and 7.3: still 1.41, 1.78 and 1.86 radii, so the numbers stay.
// Then the circles made 1.3 times bigger (both ORBIT numbers lowered by
// 97.8 x ln 1.3 = 25.7): from about 4-13 cm out from the robot to about
// 13-44 cm, going by the calibration distances. A hand's width is now 1.09
// radii. Much more and the biggest balloons (1.5 times: about 2 m), as the
// intensity falls off slowly far away.
// Then (2026-11-21, it came too close, a ball close behind it most of all) the
// smallest set to about 25 cm out and the biggest to about 55 cm, by the 11:04
// calibration's distances: 34.1 at 20 cm, 11.5 at 60, 7.3 at 120. A hand's
// width is now 0.95 radii, just inside the smallest. These need a calibration
// that reads like that one: the 16:19 run's ball read 8.4 at a hand's width,
// which these put outside even the biggest circle.
//
// The circle it goes round on grows the further round in front of the ball
// the robot is, so it gives the ball more room the more it has to go round:
// the smallest from behind the ball to beside it, then BEHIND_GROW bigger
// for each 90 deg further round, until it reaches the biggest and stays
// there. Each size is where the ball reads that intensity: lower = bigger
// circle. A radius is the smallest circle's.
constexpr float ORBIT_INTENSITY = 29.5f;         // the smallest circle, about 25 cm out (42.3, about
                                                 // 13 cm, until 2026-11-21; 68.0 before that; 20.5 on
                                                 // the old board: about 1.13 times the 22.5 it was
                                                 // until 2026-11-15)
constexpr float BEHIND_GROW = 0.5f;              // radii it grows for each 90 deg round past beside the ball
constexpr float ORBIT_WIDEST_INTENSITY = 13.3f;  // the biggest, about 55 cm out: about 1.18 times the
                                                 // smallest, which it reaches about 120 deg round
                                                 // (180 = in front). 17.9 (about 44 cm) until
                                                 // 2026-11-21; 43.6 before that, 16.5 on the old board
constexpr float INTENSITY_FALLOFF = 97.8f;  // intensity lost each time the distance grows e (2.7) times.
                                            // 16 on the old board

// Path
constexpr float BEHIND_CONE_DEG = 12.0f;  // this close to straight behind the ball: line up and go in
constexpr float LINEUP_GAIN = 20.0f;      // motor % per radius off the ball's line, near the line.
                                          // Higher closes in faster but overshoots, as readings arrive late.
                                          // 15, then 17 for the 1.13 times wider circle, 20 to close in faster
constexpr float ORBIT_PULL = 3.0f;        // how hard it steers back out when inside the circle

// Speeds, motor percent
// The top speeds stay under MOTOR_SPEED_LIMIT (100), the wheels' cap: a wheel
// at the cap has nothing left for turning, so the heading correction would
// lose its hold (driving at 45 deg, say, two wheels take all of the speed).
// 85 leaves it 15. They were 75, with the cap at 75 too, until 2026-11-15.
// 2026-11-21: everything slowed down, about half, for testing the new board.
// The numbers before are in brackets.
constexpr float CRUISE_SPEED = 45.0f;  // top speed, out in the open (85)
constexpr float ARC_SPEED = 45.0f;     // round the circle (85)
constexpr float NEAR_SPEED = 45.0f;    // round the circle when the ball is close beside or behind (85)
constexpr float NEAR_RADII = 1.5f;
constexpr float PUSH_SPEED = 35.0f;    // top speed going in once behind the ball. Lower = gentler (45, then 60, 55)
constexpr float MIN_SPEED = 22.0f;     // slowest it drives, e.g. reaching the ball. Lower and the
                                       // motors stop moving the robot, so it stops short
constexpr float CARRY_SPEED = 30.0f;   // with the ball (30, then 45, 40)
constexpr float CARRY_LOOKAHEAD = 0.3f;  // radii ahead to steer at while carrying
constexpr float RAMP = 0.75f;          // radii it takes to slow from cruise speed. 0.6 at a cruise of 75:
                                       // stopping takes speed squared, so 85 needs (85/75)^2 times as far.
                                       // Left at 0.75 at 45: it just starts slowing earlier than it needs to
constexpr float ACCEL = 500.0f;        // motor percent per second (750 until 2026-11-15, then 1000)

// Robot frame, in radii: +y = the way the robot faces, +x = its right (0 deg of
// ballData.angle), the same as Vector_Motion
struct Vec {
  float x, y;
};
Vec operator+(Vec a, Vec b) { return {a.x + b.x, a.y + b.y}; }
Vec operator-(Vec a, Vec b) { return {a.x - b.x, a.y - b.y}; }
Vec operator*(Vec a, float k) { return {a.x * k, a.y * k}; }
float norm(Vec a) { return hypotf(a.x, a.y); }
Vec unit(Vec a) {
  const float n = norm(a);
  return n > 1e-6f ? a * (1.0f / n) : Vec{0.0f, 0.0f};
}

// For the PATH printout. PHASE_LINE is the straight run in to the circle.
enum Phase { PHASE_LINE, PHASE_ARC, PHASE_PUSH, PHASE_CARRY };

struct Move {
  Vec direction;  // unit vector
  float speed;    // motor percent
  Phase phase;
};

// The fastest it can go with `distance` radii left to slow down to `speed`
float slowTo(float speed, float distance) {
  return sqrtf(speed * speed + (CRUISE_SPEED * CRUISE_SPEED - speed * speed) * constrain(distance / RAMP, 0.0f, 1.0f));
}

float behindSide = 1.0f;  // which way round the ball: +1 or -1

// The way to drive to get behind the ball. ball: where it is from the robot.
// 2 and 3 of planBehindBall: going round to the back of the ball. ball: as
// shrunk there, r: its distance, around: radians left to go round
Move planRound(Vec ball, float r, float around) {
  const float arcSpeed = r < NEAR_RADII && around > 60.0f * DEG_TO_RAD ? NEAR_SPEED : ARC_SPEED;
  if (r > 1.0f) {
    // 2. Outside the circle: along the line that just touches it, or straight
    //    for the point behind the ball if that's in view
    const float arc = max(0.0f, around - acosf(1.0f / r));  // left to go round once on the circle
    const Vec lineEnd = ball + Vec{behindSide * sinf(arc), -cosf(arc)};
    const float line = norm(lineEnd);
    // Slows in proportion to the way left to the point behind the ball, so
    // it arrives there slowly instead of sailing past
    float speed = constrain(LINEUP_GAIN * (line + arc), MIN_SPEED, CRUISE_SPEED);
    if (arc > 0.0f) speed = min(speed, slowTo(arcSpeed, line));
    return {unit(lineEnd), speed, PHASE_LINE};
  }
  // 3. On or inside the circle: round it towards the back of the ball,
  //    steering back out onto the circle, slowing in proportion to the way
  //    left (which matches the sideways speed when lining up starts)
  const Vec round{-behindSide * cosf(around), -sinf(around)};
  const Vec out = ball * (-1.0f / max(r, 1e-6f));
  return {unit(round + out * (ORBIT_PULL * (1.0f - r))), min(arcSpeed, max(MIN_SPEED, LINEUP_GAIN * r * around)), PHASE_ARC};
}

Move planBehindBall(Vec ball) {
  // Where the robot is round the ball, in degrees: 0 = straight behind it
  const float g = atan2f(-ball.x, ball.y) * RAD_TO_DEG;

  // The circle: 1 radius up to beside the ball (90), then growing by
  // BEHIND_GROW each 90 deg round until it's the biggest. Shrinking the ball's
  // position is the same as growing the circle
  const float widest = expf((ORBIT_INTENSITY - ORBIT_WIDEST_INTENSITY) / INTENSITY_FALLOFF);  // radii
  const float circle = min(widest, 1.0f + BEHIND_GROW * max(0.0f, (fabsf(g) - 90.0f) / 90.0f));
  ball = ball * (1.0f / circle);
  const float r = norm(ball);

  // Go round on the side the robot is already on. Nearly in front of the
  // ball keep the last side, so noise can't flip it.
  if (fabsf(g) < 150.0f) behindSide = g >= 0.0f ? 1.0f : -1.0f;
  const float around = (g * behindSide >= 0.0f ? fabsf(g) : 360.0f - fabsf(g)) * DEG_TO_RAD;  // left to go round

  const Move round = planRound(ball, r, around);
  const float cone = BEHIND_CONE_DEG * DEG_TO_RAD;
  if (around > cone || ball.y <= 0.0f) return round;

  // 1. Behind it: line up and go in. Sideways speed is in proportion to how
  //    far off the ball's line it is; forward speed builds up as it lines up.
  //    With the ball further than NEAR_RADII, towards the cone's edge this
  //    blends into heading for the point behind the ball (2), so the ball
  //    drifting across the edge doesn't flip it between nearly stopping to
  //    line up and heading on. Nearer, lining up works as it is (and going
  //    round would pull it back out onto the circle).
  const float speed = min(PUSH_SPEED, slowTo(MIN_SPEED, r - 1.0f));  // no lunging at it
  const Vec v{constrain(LINEUP_GAIN * ball.x, -speed, speed), speed * (1.0f - around / cone)};
  const Vec push = unit(v) * max(MIN_SPEED, min(norm(v), speed));
  const float far = constrain(r - NEAR_RADII, 0.0f, 1.0f);  // 0 near, 1 a radius further out
  const float edge = far * around / cone;  // and 0 dead behind the ball, 1 at the cone's edge
  const Vec blend = push * (1.0f - edge) + round.direction * (round.speed * edge);
  return {unit(blend), max(MIN_SPEED, norm(blend)), PHASE_PUSH};
}

// ===== Lines =====
// A field line is a limit, not something to bounce off. The first time a line
// is seen the sense board's flag stops the motors at once (interrupt). Over
// the link it then says which sensors see it:
//  - Which way the line is comes from where it was first seen (the first
//    sensors to reach a line are the ones nearest it), refined only by
//    readings close to that (within LINE_TURN_DEG): a narrow line is often
//    seen by one sensor on one side only, and that one can be far round.
//  - How far the line is from the robot's middle comes from where the sensors
//    that see it are, along that way: each of them is on the line, so its
//    position along it is the line's distance. That works with one sensor or
//    several, and goes negative by itself once the line is behind the middle
//    (the robot's middle has gone over it).
// The planner's motion towards the line is capped at
// LINE_GAIN x (distance - LINE_KEEP): slower the nearer it gets to LINE_KEEP,
// backing off if nearer than that. Motion along the line and away from it is
// left alone, so it keeps going for the ball along the line, but everything
// slows to LINE_SPEED while a line is near. The line is remembered fixed to
// the field (gyro), so turning doesn't lose it, and while the robot is still
// pushing towards it: a line can slip between two sensors while it's right
// there, and forgetting it then would let the robot charge straight over it.
constexpr float LINE_KEEP = 0.85f;        // holds its middle this far inside the line (ring radii):
                                          // just inside the sensor ring. 1 or more and it keeps losing
                                          // sight of the line; lower lets it further onto the line
constexpr float LINE_GAIN = 60.0f;        // motor % per ring radius
constexpr float LINE_TURN_DEG = 30.0f;    // readings this close to the line's way refine it
constexpr uint32_t LINE_MEMORY_MS = 300;  // keeps the limit this long after losing sight of the line
constexpr uint32_t LINE_BACK_MS = 800;    // ... or this long if its middle was over the line
constexpr uint32_t LINE_PRESS_MS = 1500;  // ... or up to this long while still pushing towards it
constexpr float LINE_SPEED = 30.0f;       // top speed along a line while one is near (motor %)
constexpr float LINE_BACK_SPEED = 50.0f;  // fastest it backs off a line (motor %)

// Caps velocity (motor %, robot frame) towards a line. True while a line is
// known, or the flag is up and the link hasn't said where yet (velocity 0)
bool limitByLine(uint32_t now, Vec* velocity) {
  static bool active = false;
  static uint32_t linesSeen = 0, seenMs = 0;
  static float lineField = 90.0f;  // which way the line is, round the field
  static float distance = 1.0f;    // from the robot's middle (ring radii); negative = its middle is over it

  // A direction R round the robot is R - heading round the field (the gyro's
  // heading goes down as the robot turns counter-clockwise)
  const float heading = gyroData.heading;
  const bool flag = line_stop();
  if (lineData.lines != linesSeen) {  // first seen, after all sensors were clear
    linesSeen = lineData.lines;
    if (!active) {
      active = true;
      lineField = lineData.firstAngle - heading;
      distance = lineData.distance;
    }
  }
  if (active && lineData.seen) {
    seenMs = now;
    const float lineDeg = lineField + heading;
    float along = 0.0f, x = 0.0f, y = 0.0f;
    int count = 0;
    for (int i = 0; i < ball_link::LINE_CHANNELS; i++) {
      if (!((lineData.channels >> i) & 1)) continue;
      const float a = i * 360.0f / ball_link::LINE_CHANNELS;
      along += cosf((a - lineDeg) * DEG_TO_RAD);
      x += cosf(a * DEG_TO_RAD);
      y += sinf(a * DEG_TO_RAD);
      count++;
    }
    distance = along / count;
    // Two or more sensors pointing close to the line's way: refine it, which
    // also follows the line round, e.g. into a corner
    const float turn = remainderf(atan2f(y, x) * RAD_TO_DEG - lineDeg, 360.0f);
    if (count >= 2 && hypotf(x, y) >= 0.25f * count && fabsf(turn) < LINE_TURN_DEG) lineField += 0.3f * turn;
  } else if (active && distance >= 0.0f) {
    distance = max(distance, 1.0f);  // out of sight: at least out at the sensor ring, as far as it knows
  }
  if (active && flag) seenMs = now;
  const float lineDeg = lineField + heading;  // round the robot, now
  const Vec toLine{cosf(lineDeg * DEG_TO_RAD), sinf(lineDeg * DEG_TO_RAD)};
  const float toward = velocity->x * toLine.x + velocity->y * toLine.y;
  // Forget it once out of sight for a while, but not while still pushing
  // towards it (it's still right there, between two sensors), up to a limit
  const uint32_t unseen = now - seenMs;
  const bool pressing = toward > 0.0f && unseen < LINE_PRESS_MS;
  if (active && !pressing && unseen > (distance < 0.0f ? LINE_BACK_MS : LINE_MEMORY_MS)) active = false;
  line_stop_arm(!active);  // no more emergency stops while it holds at a line
  lineHolding = active;

  if (!active) {
    if (!flag) return false;
    *velocity = {0.0f, 0.0f};  // flag up, but where isn't known yet: stay stopped
    return true;
  }
  // Backing off no faster than LINE_BACK_SPEED: any faster and the wheels are
  // at their limit with nothing left for holding the heading, so it spins
  const float most = max(-LINE_BACK_SPEED, LINE_GAIN * (distance - LINE_KEEP));
  if (toward > most) *velocity = *velocity + toLine * (most - toward);
  // Near a line everything else slows down too: motion along it (and the
  // little still allowed towards it) is held to LINE_SPEED, so it doesn't run
  // into a second line, e.g. in a corner, before it can react.
  const float towardNow = velocity->x * toLine.x + velocity->y * toLine.y;
  Vec along = *velocity - toLine * towardNow;
  if (norm(along) > LINE_SPEED) along = unit(along) * LINE_SPEED;
  *velocity = along + toLine * min(towardNow, LINE_SPEED);
  if (norm(*velocity) > CRUISE_SPEED) *velocity = unit(*velocity) * CRUISE_SPEED;
  return true;
}

// When a line is in the way of lining up behind the ball (it's holding at a
// line, and the ball is ahead and on the line's side), getting right behind
// the ball would mean going over the line: it would keep trying to go round,
// get pushed back by the line, and start again. Instead it goes in from where
// it is: forward, sliding towards the ball's line as far as the line lets it.
// False if no line is in the way.
bool planAlongLine(Vec ball, Move* move) {
  if (!lineHolding || ball.y <= 0.0f) return false;
  const float lineX = cosf(lineData.angle * DEG_TO_RAD);  // + = the line is on the right
  if (ball.x * lineX <= 0.0f) return false;              // the ball isn't on the line's side
  const float speed = min(PUSH_SPEED, slowTo(MIN_SPEED, norm(ball) - 1.0f));
  *move = {unit({LINEUP_GAIN * ball.x, speed}), speed, PHASE_PUSH};
  return true;
}

// ===== Run recording =====
// The last 3 minutes of what goBehindBall saw and did, kept in memory so a run
// can be looked at without the laptop on the robot. After a run, plug the
// laptop into this board first, then switch the robot off (USB keeps the
// Teensy running, so the recording survives) and run tools/read_runs.py.
struct Sample {
  uint32_t ms;
  int16_t angle, intensity, heading;  // tenths
  uint16_t radii;                     // hundredths
  int8_t vx, vy;                      // motor percent
  uint8_t flags;                      // bit 0 seen, 1 have, 2 side is +1, 3 line, 4-6 phase
};
constexpr int SAMPLES = 9000;  // 3 minutes at SAMPLE_MS
constexpr uint32_t SAMPLE_MS = 20;
DMAMEM Sample samples[SAMPLES];  // in the Teensy's second RAM bank
int sampleCount = 0, sampleNext = 0;

void printSample(const Sample& s) {
  Serial.printf("PATH: t=%.2f seen=%d have=%d line=%d angle=%.1f intensity=%.1f radii=%.2f phase=%d side=%+d v=%d,%d hdg=%.1f\n",
                s.ms / 1000.0f, s.flags & 1, (s.flags >> 1) & 1, (s.flags >> 3) & 1, s.angle / 10.0f, s.intensity / 10.0f,
                s.radii / 100.0f, (s.flags >> 4) & 7, (s.flags & 4) ? 1 : -1, s.vx, s.vy, s.heading / 10.0f);
}

// Called every loop: records every SAMPLE_MS, and prints live every 3rd sample
void logPath(uint32_t now, bool have, bool line, float radii, Phase phase, Vec velocity) {
  static uint32_t lastSample = 0;
  static int sinceLive = 0;
  if (now - lastSample < SAMPLE_MS) return;
  lastSample = now;
  Sample s;
  s.ms = now;
  s.angle = lroundf(ballData.angle * 10.0f);
  s.intensity = lroundf(constrain(ballData.intensity, -3000.0f, 3000.0f) * 10.0f);
  s.heading = lroundf(gyroData.heading * 10.0f);
  s.radii = lroundf(min(radii, 600.0f) * 100.0f);
  s.vx = lroundf(velocity.x);
  s.vy = lroundf(velocity.y);
  s.flags = (ballData.seen ? 1 : 0) | (have ? 2 : 0) | (behindSide > 0.0f ? 4 : 0) | (line ? 8 : 0) | (phase << 4);
  samples[sampleNext] = s;
  sampleNext = (sampleNext + 1) % SAMPLES;
  if (sampleCount < SAMPLES) sampleCount++;
  if (++sinceLive >= 3) {
    sinceLive = 0;
    printSample(s);
  }
}

// Sends the whole recording, oldest first. The laptop asks for it with 'd'.
void sendRecording() {
  MotorStop();
  Serial.printf("RECORDING: begin samples=%d\n", sampleCount);
  for (int i = 0; i < sampleCount; i++) printSample(samples[(sampleNext - sampleCount + i + SAMPLES) % SAMPLES]);
  Serial.println("RECORDING: end");
}

// ===== Facing the goal =====
// The robot turns to face the goal it attacks. The planner works in the
// robot's frame, so "behind the ball" (the ball between the robot and the way
// it faces) then means lined up with that goal, and carrying the ball goes
// towards it. The camera's angle for the goal becomes a heading round the
// field (gyro), held between camera frames and for GOAL_HOLD_MS after the goal
// drops out of view (a robot in front of it, say). After that it faces the
// field's forward (90), as before.
//
// It never faces more than GOAL_FACE_LIMIT_DEG either side of the field's
// forward (the way it faced when the gyro zeroed), so a goal behind it or a
// false goal can't turn it round. Beyond that it stops at the limit. The
// limit leans on the gyro staying close to right, which it does over a game;
// facing the goal within the limit doesn't, as any gyro error is in both the
// goal's heading and the robot's and cancels out.
//
// Filtered so it never spins sharply:
//  - A median of the last 3 readings, so one bad frame (a blue patch somewhere
//    else, the goal split in two by a robot) is thrown away, not followed.
//    Coming back into view, it waits for 3 readings before turning.
//  - Then smoothed (GOAL_SMOOTH) against the camera's frame-to-frame jitter.
//  - The heading the robot is told to face moves at most GOAL_TURN_DPS, so
//    nothing makes it jump: the goal coming into view, the hold running out
//    (back to 90), or setting off again after a stop (it starts from where
//    the robot points). Before this, each of those was a step of up to 45
//    degrees, which the heading correction turned into a sharp spin. It also
//    keeps a bad reading that gets past the median from spinning it round.
constexpr bool ATTACK_BLUE = true;            // false: attack the yellow goal
constexpr float GOAL_FACE_LIMIT_DEG = 45.0f;  // furthest it turns from the field's forward, either way
constexpr uint32_t GOAL_HOLD_MS = 1000;
constexpr float GOAL_SMOOTH = 0.3f;           // share of each new camera reading taken, 0-1
constexpr float GOAL_TURN_DPS = 90.0f;        // fastest the heading to face moves, deg a second

const GoalView& attackGoal() { return ATTACK_BLUE ? goalData.blue : goalData.yellow; }

// Which way the attack goal is round the field (90 = forward, CCW positive,
// -90..270), from the camera and the gyro. False while it isn't in view.
// It stays put as the robot turns: the gyro's change cancels the camera's.
bool goalFieldHeading(float* heading) {
  const GoalView& goal = attackGoal();
  if (!goal.seen) return false;
  // The way round the robot minus the gyro's heading (it goes down as the
  // robot turns counter-clockwise), the same as limitByLine does for lines
  *heading = 90.0f + remainderf(goal.angle - gyroData.heading - 90.0f, 360.0f);
  return true;
}

// The median of three headings, as offsets from the first so the wrap at
// -90/270 can't split them
float medianHeading(const float h[3]) {
  const float b = remainderf(h[1] - h[0], 360.0f), c = remainderf(h[2] - h[0], 360.0f);
  const float median = max(min(0.0f, b), min(max(0.0f, b), c));
  return 90.0f + remainderf(h[0] + median - 90.0f, 360.0f);
}

// The heading to face, round the field (90 = forward, CCW positive). Call it
// every loop while driving: a gap of over 100 ms counts as a stop.
float goalFacingHeading() {
  static float heading = 90.0f;  // the goal's heading, filtered
  static float target = 90.0f;   // the heading the robot is told to face
  static float recent[3];
  static int readings = 0, next = 0;  // readings since the goal came back into view
  static uint32_t lastFrame = 0, seenMs = 0, lastCallMs = 0;
  static bool held = false;
  const uint32_t now = millis();

  float field;
  if (goalData.received != lastFrame && goalFieldHeading(&field)) {  // a new camera frame with the goal in it
    lastFrame = goalData.received;
    seenMs = now;
    recent[next] = field;
    next = (next + 1) % 3;
    if (readings < 3) readings++;
    if (readings == 3) {
      const float median = medianHeading(recent);
      heading = held ? heading + GOAL_SMOOTH * remainderf(median - heading, 360.0f) : median;
      heading = 90.0f + remainderf(heading - 90.0f, 360.0f);  // kept in -90..270
      held = true;
    }
  }
  if (now - seenMs > GOAL_HOLD_MS) {  // out of view too long: face forward, start afresh
    held = false;
    readings = 0;
  }
  float wanted = held ? heading : 90.0f;

  // Within the limit. Past it, it stops at the nearer edge; nearly straight
  // behind, the nearer edge is a coin toss that noise could flip each frame,
  // so there it keeps to the edge it's already on
  const float limit = GOAL_FACE_LIMIT_DEG;
  float offset = remainderf(wanted - 90.0f, 360.0f);
  if (fabsf(offset) > limit) {
    float side = offset > 0.0f ? 1.0f : -1.0f;
    if (fabsf(offset) > 180.0f - limit) side = remainderf(target - 90.0f, 360.0f) >= 0.0f ? 1.0f : -1.0f;
    offset = side * limit;
  }
  wanted = 90.0f + offset;

  // Move the target towards it at GOAL_TURN_DPS, the short way round. After
  // a stop, start from where the robot points, so setting off doesn't snap
  // it round either
  uint32_t gap = now - lastCallMs;
  lastCallMs = now;
  if (gap > 100) {
    target = 90.0f - gyroData.heading;
    gap = 0;
  }
  const float step = GOAL_TURN_DPS * gap / 1000.0f;
  target += constrain(remainderf(wanted - target, 360.0f), -step, step);
  target = 90.0f + remainderf(target - 90.0f, 360.0f);  // kept in -90..270
  // return target;
  return 90;
}

void goBehindBall() {
  static Vec velocity{0.0f, 0.0f};  // motor percent, last asked of the wheels
  static uint32_t lastMs = 0;
  const uint32_t now = millis();
  const float dt = min((now - lastMs) / 1000.0f, 0.05f);
  lastMs = now;

  // POSSESSION OFF: reads "have ball" all the time on the new board. To undo,
  // uncomment the line below and delete the "= false" one.
  // POSSESSION OFF: const bool have = digitalRead(BALL_POSESSION) == LOW;
  const bool have = false;
  const float radii = expf((ORBIT_INTENSITY - ballData.intensity) / INTENSITY_FALLOFF);
  Move move{{0.0f, 0.0f}, 0.0f, PHASE_LINE};
  if (ballData.seen) {
    const float a = ballData.angle * DEG_TO_RAD;
    const Vec ball = Vec{cosf(a), sinf(a)} * radii;
    if (have) {
      // Carry it: forward, sliding sideways to keep it centred
      move = {unit({ball.x, max(CARRY_LOOKAHEAD, ball.y)}), CARRY_SPEED, PHASE_CARRY};
    } else if (!planAlongLine(ball, &move)) {
      move = planBehindBall(ball);
    }
  }

  // What the plan wants, before the acceleration limit and any line (OLED)
  planVx = move.direction.x * move.speed;
  planVy = move.direction.y * move.speed;

  // Limit acceleration
  Vec change = move.direction * move.speed - velocity;
  if (norm(change) > ACCEL * dt) change = unit(change) * (ACCEL * dt);
  velocity = velocity + change;

  // A line limits how far it can go towards it (straight away, no ramp)
  const bool onLine = limitByLine(now, &velocity);

  logPath(now, have, onLine, radii, move.phase, velocity);

  if (norm(velocity) < 1.0f && (onLine || !ballData.seen)) {
    velocity = {0.0f, 0.0f};
    MotorStop();
    return;
  }
  robot.robot_heading = goalFacingHeading();  // Vector_Motion turns towards it
  Vector_Motion(velocity.x, velocity.y, 0.0f);
}

// ===== Line test =====
// Drives forward at FORWARD_SPEED with a line as its limit (limitByLine): at
// a line it should stop with its middle inside the line and stay there.
constexpr float FORWARD_SPEED = 50.0f;  // motor percent

void lineAvoidTest() {
  Vec v{0.0f, FORWARD_SPEED};
  planVx = v.x;
  planVy = v.y;
  limitByLine(millis(), &v);
  if (norm(v) < 1.0f) MotorStop();
  else Vector_Motion(v.x, v.y, 0.0f);
}

// ===== Face the goal test =====
// Sits still and turns to face the attack goal, exactly as goBehindBall does
// (goalFacingHeading, then Vector_Motion's heading correction) but with no
// driving, to see whether the turning itself gets there. Instead of
// goBehindBall() in loop(). The FACE serial line (every 50 ms, in every mode)
// has the numbers; SW2 shows them on the OLED.
//
// FACE's off is the camera's own word, without the gyro: how far the goal is
// from straight ahead (+ = it's to the left). 0 means it faces the goal. Once
// it has settled:
//  - off about 0: the turning works. If it faces off the goal while driving
//    but not here, the driving pushes it round (and the heading correction
//    is too weak to hold it): look at off and error in a goBehindBall run.
//  - error stays over 2 with omega not 0 but the robot not turning: omega
//    is too small to turn the wheels from standing.
//  - error about 0 but off not: the heading it's told to face is wrong; goal
//    (the camera and gyro's heading for it) should match target. Unless it
//    says "limit": the goal is past GOAL_FACE_LIMIT_DEG from the field's
//    forward, so it stops at the limit. Turn the robot so the start screen's
//    "Blue goal at" is within it (45-135) before pressing the button.
void faceGoalTest() {
  uiPage = 1;  // the OLED page for this test
  robot.robot_heading = goalFacingHeading();
  Vector_Motion(0.0f, 0.0f, 0.0f);
}

// What FACE and the OLED page show
struct Facing {
  bool seen;
  float off;      // camera: goal's angle round the robot - 90 (+ = left)
  float goal;     // the goal's heading round the field (camera and gyro), unfiltered
  float target;   // the heading it's told to face (filtered, limited, rate-limited)
  float heading;  // the way it points (gyro)
  float error;    // target - heading, what the heading correction works on
  bool limited;   // the goal is past GOAL_FACE_LIMIT_DEG: it stops at the limit
};

Facing facing() {
  Facing f{};
  f.seen = goalFieldHeading(&f.goal);
  f.off = f.seen ? remainderf(attackGoal().angle - 90.0f, 360.0f) : 0.0f;
  f.target = robot.robot_heading;
  f.heading = 90.0f - gyroData.heading;
  f.error = remainderf(f.target - f.heading, 360.0f);
  f.limited = f.seen && fabsf(remainderf(f.goal - 90.0f, 360.0f)) > GOAL_FACE_LIMIT_DEG;
  return f;
}

void printFacing() {
  static uint32_t lastPrint = 0;
  if (millis() - lastPrint < 50) return;
  lastPrint = millis();
  const Facing f = facing();
  if (f.seen) {
    Serial.printf("FACE: seen=1 off=%.1f goal=%.1f%s target=%.1f heading=%.1f error=%.1f omega=%.1f\n",
                  f.off, f.goal, f.limited ? " limit" : "", f.target, f.heading, f.error,
                  motionCommand.stopped ? 0.0f : motionCommand.omega);
  } else {
    Serial.printf("FACE: seen=0 target=%.1f heading=%.1f error=%.1f omega=%.1f\n", f.target, f.heading,
                  f.error, motionCommand.stopped ? 0.0f : motionCommand.omega);
  }
}

void drawFacing() {
  const Facing f = facing();
  display.setCursor(0, UI_BODY_Y);
  display.print("Face goal test");
  display.setCursor(0, UI_BODY_Y + 10);
  if (f.seen) display.printf("off %.1f%s", f.off, f.limited ? "  LIMIT" : "");
  else display.print("goal not seen");
  display.setCursor(0, UI_BODY_Y + 20);
  if (f.seen) display.printf("goal %.0f tgt %.0f", f.goal, f.target);
  else display.printf("tgt %.0f", f.target);
  display.setCursor(0, UI_BODY_Y + 30);
  display.printf("head %.0f err %.1f", f.heading, f.error);
  display.setCursor(0, UI_BODY_Y + 40);
  display.printf("omega %.1f", motionCommand.stopped ? 0.0f : motionCommand.omega);
}

// ===== Main =====
// The crash report is printed once at start-up, usually with no laptop on
// USB, and reading it clears it. So it's kept here and printed again each
// time something opens the USB port while waiting for button 1.
struct TextBuffer : public Print {
  char text[2048] = {};
  size_t length = 0;
  size_t write(uint8_t c) override {
    if (length + 1 < sizeof(text)) text[length++] = c;
    return 1;
  }
};
TextBuffer crashText;
char crashAt[16] = "";  // where it crashed ("0x..."), from the crash report, for the start screen

// Picks the address out of the crash report's "Code was executing from
// address 0x..." line. With this build's firmware.elf it gives the line that
// crashed (arm-none-eabi-addr2line -e firmware.elf 0x...), so the start screen
// shows it: a photo of the screen is enough, no laptop needed.
void findCrashAddress() {
  const char* at = strstr(crashText.text, "address 0x");
  if (!at) return;
  at += strlen("address ");
  size_t n = 0;
  while (n + 1 < sizeof(crashAt) && (isxdigit(static_cast<unsigned char>(at[n])) || (n == 1 && at[n] == 'x'))) {
    crashAt[n] = at[n];
    n++;
  }
  crashAt[n] = '\0';
}

// The camera takes a while to boot (its UART is dead till then), so the start
// screen says whether it's up yet. Wait for "Cam: ready" before pressing.
void cameraStatusText(char* out, size_t size) {
  // While waiting, the bytes that have come in so far: 0 = nothing on the
  // wire, some but still waiting = the wrong format or baud rate
  if (!goalData.linked && goalData.received == 0) snprintf(out, size, "Cam: waiting %luB", min(goalData.bytes, 99999ul));
  else if (!goalData.linked) snprintf(out, size, "Cam: lost");
  else if (goalData.fps) snprintf(out, size, "Cam: ready %u fps", goalData.fps);
  else snprintf(out, size, "Cam: ready");
}

// The attack goal's heading round the field, to check the camera and gyro
// agree: turn the robot by hand with the goal in view and it should stay put
// (within a few degrees). Moving twice as far as the robot turns means
// CAMERA_CCW is the wrong way round; facing the goal would then turn away.
// The second line shows the two parts it's made from: the camera's angle
// round the robot (90 = ahead) minus the gyro's heading. Turning, both should
// move by the same amount while the heading stays put; a part that never
// moves isn't working (the gyro stuck at 0, say).
void goalHeadingText(char* out, size_t size) {
  float heading;
  const char* name = ATTACK_BLUE ? "Blue" : "Yellow";
  if (goalFieldHeading(&heading)) {
    snprintf(out, size, "%s goal at %.0f\ncam %.0f - gyro %.0f", name, heading, attackGoal().angle, gyroData.heading);
  } else {
    snprintf(out, size, "%s goal: not seen\ngyro %.0f", name, gyroData.heading);
  }
}

void drawStartScreen(bool crashed, const char* camera, const char* goal) {
  display.clearDisplay();
  display.setTextSize(1);
  display.setCursor(0, 0);
  display.print(goal);
  if (crashed) {  // "CRASHED at 0x60001234": the crash report has more, over USB
    display.setCursor(0, 18);
    display.printf("CRASHED at %s", crashAt[0] ? crashAt : "?");
  }
  display.setTextSize(2);
  display.setCursor(0, crashed ? 30 : 20);
  display.println("Press BTN");
  display.setTextSize(1);
  display.setCursor(0, 56);
  display.print(camera);
  display.display();
}

void setup() {
  core_act_init();

  // Restart caused by a software crash? (empty after power loss or a brownout)
  const bool crashed = static_cast<bool>(CrashReport);
  if (crashed) {
    CrashReport.printTo(crashText);
    findCrashAddress();
  }

  // Motors stay stopped until button 1 is pressed
  MotorStop();
  char shownCamera[24], shownGoal[48];
  cameraStatusText(shownCamera, sizeof(shownCamera));
  goalHeadingText(shownGoal, sizeof(shownGoal));
  drawStartScreen(crashed, shownCamera, shownGoal);
  uint32_t lastWait = 0, lastDraw = millis();
  bool portOpen = false;
  while (digitalRead(START_BUTTON) == HIGH) {
    update_gyro_sensor();
    update_camera();
    print_camera_timing();  // CAMTIME: once a second
    char camera[24], goal[48];
    cameraStatusText(camera, sizeof(camera));
    goalHeadingText(goal, sizeof(goal));
    // Redraw on a change, at most 5 times a second: a redraw takes ~25 ms
    if ((strcmp(camera, shownCamera) != 0 || strcmp(goal, shownGoal) != 0) && millis() - lastDraw >= 200) {
      strcpy(shownCamera, camera);
      strcpy(shownGoal, goal);
      drawStartScreen(crashed, shownCamera, shownGoal);
      lastDraw = millis();
    }
    if (crashed && Serial && !portOpen) {  // a laptop just opened the port
      Serial.println("CRASH REPORT: begin");
      Serial.print(crashText.text);
      Serial.println("CRASH REPORT: end");
    }
    portOpen = Serial;
    if (millis() - lastWait >= 500) {  // so tools/read_runs.py can tell it restarted
      lastWait = millis();
      Serial.println(crashed ? "WAITING: press button 1 to start (restarted after a crash)"
                             : "WAITING: press button 1 to start");
      Serial.printf("CAMERA: linked=%d bytes=%lu rejected=%lu frames=%lu fps=%u\n", goalData.linked,
                    goalData.bytes, goalData.rejected, goalData.received, goalData.fps);
    }
  }
  delay(200);  // debounce
  Serial.println("Start");
  display.clearDisplay();  // off while running, see loop()
  display.display();
}

void loop() {
  update_gyro_sensor();
  update_ball_data();
  //update_camera();  if (Serial.available() && Serial.read() == 'd') sendRecording();
  goBehindBall();
  // if(abs(90-ballData.angle)<5) {
  //   Vector_Motion(0, 30, 0.0);
  // } else {
  //   MotorStop();
  // }
  // Vector_Motion(0, 30, 0.0f);
  
  // lineAvoidTest();  // line avoiding test, instead of going for the ball
  // faceGoalTest();   // sits still and turns to face the goal, instead of going for the ball
  print_motion();  // MOVE: vx vy omega every 50 ms, whatever is driving
  printFacing();   // FACE: how far it is from facing the goal, every 50 ms
  print_camera_timing();  // CAMTIME: interrupt and read cost, message gaps, once a second
  // The OLED stays off while running: each redraw stops the loop for ~25 ms,
  // long enough at speed to run over a line before it reacts. SW2 turns it
  // on to look at the numbers, and off again.
  static bool oledOn = false, lastSw2 = HIGH;
  static uint32_t sw2Ms = 0, lastDisplay = 0;
  const bool sw2 = digitalRead(SW2);
  if (lastSw2 == HIGH && sw2 == LOW && millis() - sw2Ms > 200) {  // pressed, 200 ms debounce
    sw2Ms = millis();
    oledOn = !oledOn;
    if (!oledOn) {
      display.clearDisplay();
      display.display();
    }
  }
  lastSw2 = sw2;
  if (oledOn && millis() - lastDisplay >= 100) {  // redraw every 100 ms
    lastDisplay = millis();
    drawPage();
  }
  static uint32_t lastGoal = 0;
  if (millis() - lastGoal >= 200) {
    lastGoal = millis();
    const GoalView& y = goalData.yellow;
    const GoalView& b = goalData.blue;
    Serial.printf("GOAL: linked=%d fps=%u exposure_locked=%d wb_locked=%d"
                  "  yellow seen=%d angle=%.0f raw=%.1f radius=%.1f pixels=%u"
                  "  blue seen=%d angle=%.0f raw=%.1f radius=%.1f pixels=%u"
                  "  frames=%lu dropped=%lu bytes=%lu rejected=%lu\n",
                  goalData.linked, goalData.fps, goalData.exposureLocked, goalData.whiteBalanceLocked,
                  y.seen, y.angle, y.rawAngle, y.radius, y.pixels,
                  b.seen, b.angle, b.rawAngle, b.radius, b.pixels,
                  goalData.received, goalData.dropped, goalData.bytes, goalData.rejected);
  }
}
