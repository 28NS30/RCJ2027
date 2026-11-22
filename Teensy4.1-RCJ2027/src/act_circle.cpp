#include <Arduino.h>
#include <core_act.h>
#include <ball_link.h>

// ===== OLED =====
// 128x64: top bar (y 0-9) with the gyro heading, then six rows of 9 px.
#define UI_BODY_Y 11
#define UI_ROW 9
bool lineHolding = false;  // a line is limiting the motion (limitByLine)
int linesHeld = 0;  // how many lines are limiting the motion: 2 = in a corner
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
  display.drawFastHLine(0, 9, SCREEN_WIDTH, SSD1306_WHITE);
}

// "F57 R- B300 L12": cm to whatever is front, right, back and left, "-" = no echo
void sonarText(char* out, size_t size) {
  if (!sonarData.linked) {
    snprintf(out, size, "Sonar: no link");
    return;
  }
  const char side[4] = {'F', 'R', 'B', 'L'};
  size_t used = 0;
  for (int i = 0; i < 4 && used < size; i++) {
    if (sonarData.cm[i] == ball_link::SONAR_NONE) used += snprintf(out + used, size - used, "%s%c-", i ? " " : "", side[i]);
    else used += snprintf(out + used, size - used, "%s%c%u", i ? " " : "", side[i], sonarData.cm[i]);
  }
}

// "Y 90 d106" (d = the camera's radius, higher = farther), or "Y -" when the
// camera can't see that goal
void drawGoal(char name, const GoalView& goal) {
  if (goal.seen) display.printf("%c %.0f d%.0f", name, goal.angle, goal.radius);
  else display.printf("%c -", name);
}

void drawPage() {
  display.clearDisplay();
  drawTopBar();
  // motion, plan, ball, goal, line, sonar
  // what the wheels were last asked for (RobotIKControl), 0 when stopped
  display.setCursor(0, UI_BODY_Y);
  display.printf("vx %.0f vy %.0f w %.1f", motionCommand.vx, motionCommand.vy, motionCommand.omega);
  // what the plan wants: its target, before the acceleration limit and any line
  display.setCursor(0, UI_BODY_Y + 1 * UI_ROW);
  display.printf("plan vx %.0f vy %.0f", planVx, planVy);
  // ball from the sense board
  display.setCursor(0, UI_BODY_Y + 2 * UI_ROW);
  if (!ballData.linked) {
    display.print("Ball: no link");
  } else if (!ballData.seen) {
    display.print("Ball: none");
  } else {
    display.printf("Ball %.0f I %.0f%s", ballData.angle, ballData.intensity, ballData.far ? " far" : "");
  }
  // goals from the camera: Y(ellow) and B(lue), each its angle and the
  // camera's distance (d), or "-" out of view. Raw angles: GOAL serial line
  display.setCursor(0, UI_BODY_Y + 3 * UI_ROW);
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
  display.setCursor(0, UI_BODY_Y + 4 * UI_ROW);
  if (!lineData.linked) {
    display.print("Line: no link");
  } else if (!lineData.seen) {
    display.print(linesHeld > 1 ? "Line: none corner" : lineHolding ? "Line: none hold" : "Line: none");
  } else {
    display.printf("Line a%.0f d%.2f%s", lineData.angle, lineData.distance,
                   linesHeld > 1 ? " corner" : lineHolding ? " hold" : "");
  }
  // ultrasonics: cm front, right, back, left
  char sonar[24];
  sonarText(sonar, sizeof(sonar));
  display.setCursor(0, UI_BODY_Y + 5 * UI_ROW);
  display.print(sonar);
  display.display();
}

// ===== Get behind the ball =====
// No real units: distances are in radii of the circle it goes round the ball
// on (where the ball reads ORBIT_INTENSITY), speeds in motor percent.
//
// The ball's distance is (ORBIT_INTENSITY / intensity) ^ DISTANCE_POWER
// radii, 1 on the circle. Close in the intensity goes about as 1 / distance;
// further out it falls off slower, so a far ball reads nearer than it is and
// it goes round it wide. A power over 1 makes up for that.
//
// The circle grows the further round in front of the ball the robot is, so
// the ball gets more room the more it has to go round: the smallest up to
// beside the ball, then BEHIND_GROW bigger for each 90 deg further round, up
// to the biggest. Each size is where the ball reads that intensity: lower =
// bigger.
constexpr float ORBIT_INTENSITY = 42.0f;         // the smallest circle
constexpr float BEHIND_GROW = 0.12f;             // radii it grows for each 90 deg round past beside the ball
constexpr float ORBIT_WIDEST_INTENSITY = 40.0f;  // the biggest circle
constexpr float DISTANCE_POWER = 1.3f;           // higher = tighter round far balls; no change close in

// The way round
constexpr float ORBIT_PULL = 0.5f;        // how hard it steers back out when inside the circle
constexpr float SIDE_HOLD_DEG = 1.0f;     // ball this close to straight behind the robot: it keeps going
                                          // round the way it was, so noise can't flip it

// Lining up behind the ball: sliding sideways onto the ball's line while it
// goes in, in fastest on the line and slower the further off it is
constexpr float BEHIND_CONE_DEG = 30.0f;  // this close to straight behind the ball: line up and go in
constexpr float PUSH_FULL_DEG = 10.0f;    // up to this far round it goes in while sliding; from here to
                                          // the cone's edge it turns to just sliding
static_assert(PUSH_FULL_DEG < BEHIND_CONE_DEG, "PUSH_FULL_DEG must be inside the cone");
constexpr float LINEUP_GAIN = 42.0f;      // motor % sideways per radius off the ball's line. Higher lines
                                          // up faster but overshoots, as the readings arrive late
constexpr float LINEUP_DAMPING = 0.65f;   // share of its sideways speed taken off the slide: brakes it
                                          // before it overshoots the line. 0 = none
constexpr float LINEUP_SPEED = 30.0f;     // fastest it slides, and how fast it goes in LINEUP_WIDTH or
                                          // more off the ball's line
constexpr float LINEUP_WIDTH = 0.5f;      // radii off the ball's line where going in is down to LINEUP_SPEED

// Speed. SPEED is the top speed, under MOTOR_SPEED_LIMIT (100), the wheels'
// cap: a wheel at the cap has nothing left for turning, so the heading
// correction would lose its hold. Lines and walls slow it further
// (LINE_SPEED, SONAR_SPEED).
constexpr float SPEED = 65.0f;
constexpr float APPROACH_GAIN = 40.0f;   // going round: motor % per radius left to the back of the ball.
                                         // Higher keeps its speed closer in
constexpr float RAMP = 0.75f;            // going in: radii before the ball it starts braking to CONTACT_SPEED
constexpr float CONTACT_SPEED = 60.0f;   // what it goes into the ball at
constexpr float MIN_SPEED = 22.0f;       // slowest it drives: lower and the motors stop moving the robot
constexpr float NEAR_RADII = 1.5f;       // ball further than this: near the cone's edge, lining up blends
                                         // into the way round
constexpr float CARRY_LOOKAHEAD = 0.3f;  // radii ahead to steer at while carrying
constexpr float ACCEL = 200.0f;          // motor % per second speeding up, gentle so the wheels don't slip
constexpr float BRAKE = 600.0f;          // motor % per second slowing, turning or reversing: faster than
                                         // ACCEL, or it sails past where it should stop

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

// For the PATH printout: LINE the straight run in to the circle, ARC round it,
// PUSH lining up and going in, CARRY with the ball, STRAIGHT at a far ball
enum Phase { PHASE_LINE, PHASE_ARC, PHASE_PUSH, PHASE_CARRY, PHASE_STRAIGHT };

struct Move {
  Vec direction;  // unit vector
  float speed;    // motor percent
  Phase phase;
};

// A far ball (the sense board's far flag: no 40 kHz port and at most one
// 38 kHz port sees it): straight at it, no circle. Going round only matters
// close in, and far out the direction is too rough to plan a way round by.
// It keeps going straight for FAR_HOLD_MS after the flag drops, so a ball on
// the edge of it doesn't flip it between the two.
constexpr uint32_t FAR_HOLD_MS = 150;

bool planFarBall(Vec ball, uint32_t now, Move* move) {
  static uint32_t farMs = 0;
  if (ballData.far) farMs = now;
  if (farMs == 0 || now - farMs > FAR_HOLD_MS) return false;
  *move = {unit(ball), SPEED, PHASE_STRAIGHT};
  return true;
}

// The fastest it can go with `distance` radii left to slow down to `speed`
float slowTo(float speed, float distance) {
  return sqrtf(speed * speed + (SPEED * SPEED - speed * speed) * constrain(distance / RAMP, 0.0f, 1.0f));
}

float behindSide = 1.0f;  // which way round the ball: +1 or -1

// 2 and 3 of planBehindBall: going round to the back of the ball, slowing in
// step with the way left (APPROACH_GAIN) so it doesn't sail past. ball: where
// it is, scaled to the circle; r: its distance; around: radians left to go round
Move planRound(Vec ball, float r, float around) {
  if (r > 1.0f) {
    // 2. Outside the circle: along the line that just touches it, or straight
    //    for the point behind the ball if that's in view
    const float arc = max(0.0f, around - acosf(1.0f / r));  // left to go round once on the circle
    const Vec lineEnd = ball + Vec{behindSide * sinf(arc), -cosf(arc)};
    const float speed = constrain(APPROACH_GAIN * (norm(lineEnd) + arc), MIN_SPEED, SPEED);
    return {unit(lineEnd), speed, PHASE_LINE};
  }
  // 3. On or inside the circle: round it towards the back of the ball,
  //    steering back out onto the circle
  const Vec round{-behindSide * cosf(around), -sinf(around)};
  const Vec out = ball * (-1.0f / max(r, 1e-6f));
  const float speed = min(SPEED, max(MIN_SPEED, APPROACH_GAIN * r * around));
  return {unit(round + out * (ORBIT_PULL * (1.0f - r))), speed, PHASE_ARC};
}

// The way to get behind the ball and go in. ball: where it is from the robot;
// velocity: what the wheels were last asked for, for LINEUP_DAMPING
Move planBehindBall(Vec ball, Vec velocity) {
  // Where the robot is round the ball, in degrees: 0 = straight behind it
  const float g = atan2f(-ball.x, ball.y) * RAD_TO_DEG;

  // The circle: 1 radius up to beside the ball (90), then growing by
  // BEHIND_GROW each 90 deg round until it's the biggest. Shrinking the ball's
  // position is the same as growing the circle
  const float widest = powf(ORBIT_INTENSITY / ORBIT_WIDEST_INTENSITY, DISTANCE_POWER);  // radii
  const float circle = min(widest, 1.0f + BEHIND_GROW * max(0.0f, (fabsf(g) - 90.0f) / 90.0f));
  ball = ball * (1.0f / circle);
  const float r = norm(ball);

  // Go round on the side the robot is already on; nearly in front of the
  // ball (within SIDE_HOLD_DEG) keep the last side
  if (fabsf(g) < 180.0f - SIDE_HOLD_DEG) behindSide = g >= 0.0f ? 1.0f : -1.0f;
  const float around = (g * behindSide >= 0.0f ? fabsf(g) : 360.0f - fabsf(g)) * DEG_TO_RAD;  // left to go round

  const Move round = planRound(ball, r, around);
  const float cone = BEHIND_CONE_DEG * DEG_TO_RAD;
  if (around > cone || ball.y <= 0.0f) return round;

  // 1. Behind it: line up and go in (see LINEUP_GAIN). With the ball further
  //    than NEAR_RADII, past PUSH_FULL_DEG this blends into heading for the
  //    point behind the ball (2), so the ball drifting across the cone's edge
  //    doesn't flip it between the two. Nearer, it lines up as it is (going
  //    round would pull it back out onto the circle).
  // 1 up to PUSH_FULL_DEG round, 0 at the cone's edge
  const float full = constrain((cone - around) / ((BEHIND_CONE_DEG - PUSH_FULL_DEG) * DEG_TO_RAD), 0.0f, 1.0f);
  const float top = min(SPEED, slowTo(CONTACT_SPEED, r - 1.0f));  // braking into the ball over RAMP
  const float slide = constrain(LINEUP_GAIN * ball.x - LINEUP_DAMPING * velocity.x, -LINEUP_SPEED, LINEUP_SPEED);
  const float in = top - max(0.0f, top - LINEUP_SPEED) * min(1.0f, fabsf(ball.x) / LINEUP_WIDTH);
  const Vec push{slide, in * full};
  const float far = constrain(r - NEAR_RADII, 0.0f, 1.0f);  // 0 near, 1 a radius further out
  const float edge = far * (1.0f - full);  // and 0 up to PUSH_FULL_DEG round, 1 at the cone's edge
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
//  - How far the line is from the robot's middle comes from where its sensors
//    are, along that way: each of them is on the line, so its position along
//    it is the line's distance. That works with one sensor or several, and
//    goes negative by itself once the robot's middle has gone over the line.
// Up to two lines at once, for a corner. A line at distance d lights the
// sensors about acos(d) either side of its way, so sensors further round than
// that (by LINE_CORNER_SLACK_DEG) belong to a second line: the one it meets
// while still holding at the first. Field lines meet at right angles, so that
// one's way is the first's turned by the nearest multiple of 90 deg. After
// that each sensor counts for the line whose expected sensors it's nearest,
// so one line's sensors never skew the other's distance.
// The planner's motion towards each line is capped at
// LINE_GAIN x (distance - LINE_KEEP): slower the nearer it gets to LINE_KEEP,
// backing off if nearer than that. In a corner both caps hold, so all that's
// left is out of the corner, or along a line away from it. Motion along a
// line is left alone, so it keeps going for the ball along it, but everything
// but backing off slows to LINE_SPEED while a line is near. Each line is
// remembered fixed to the field (gyro), so turning doesn't lose it, and while
// the robot is still pushing towards it: a line can slip between two sensors
// while it's right there, and forgetting it then would let the robot charge
// straight over it.
constexpr float LINE_KEEP = 0.85f;        // holds its middle this far inside the line (ring radii):
                                          // just inside the sensor ring. 1 or more and it keeps losing
                                          // sight of the line; lower lets it further onto the line
constexpr float LINE_GAIN = 60.0f;        // motor % per ring radius
constexpr float LINE_TURN_DEG = 30.0f;    // readings this close to the line's way refine it
constexpr float LINE_SAME_DEG = 30.0f;    // a line first seen this close to a held one is that one again
constexpr float LINE_CORNER_SLACK_DEG = 25.0f;  // sensors this far past where a held line lights them
                                                // are a second line (a corner)
constexpr uint32_t LINE_MEMORY_MS = 300;  // keeps the limit this long after losing sight of the line
constexpr uint32_t LINE_BACK_MS = 800;    // ... or this long if its middle was over the line
constexpr uint32_t LINE_PRESS_MS = 1500;  // ... or up to this long while still pushing towards it
constexpr float LINE_SPEED = 30.0f;       // top speed near a line, but for backing off (motor %)
constexpr float LINE_BACK_SPEED = 50.0f;  // fastest it backs off a line (motor %)
constexpr int MAX_LINES = 2;              // a corner

struct HeldLine {
  bool active = false;
  float field = 90.0f;    // which way the line is, round the field
  float distance = 1.0f;  // from the robot's middle (ring radii); negative = its middle is over it
  uint32_t seenMs = 0;
};
HeldLine heldLines[MAX_LINES];

// How far round from a line's way its sensors are, at its distance (deg)
float lineSpread(const HeldLine& line) {
  return acosf(constrain(line.distance, -1.0f, 1.0f)) * RAD_TO_DEG;
}

// Caps velocity (motor %, robot frame) towards each held line. True while a
// line is known, or the flag is up and the link hasn't said where yet
// (velocity 0)
bool limitByLine(uint32_t now, Vec* velocity) {
  static uint32_t linesSeen = 0;
  // A direction R round the robot is R - heading round the field (the gyro's
  // heading goes down as the robot turns counter-clockwise)
  const float heading = gyroData.heading;
  const bool flag = line_stop();
  auto wayOf = [&](const HeldLine& line) { return line.field + heading; };  // round the robot, now

  // A line first seen, after all sensors were clear: the held one again if
  // it's close to that, otherwise a new one in a free slot
  if (lineData.lines != linesSeen) {
    linesSeen = lineData.lines;
    const float field = lineData.firstAngle - heading;
    bool known = false;
    for (const HeldLine& line : heldLines) {
      known = known || (line.active && fabsf(remainderf(line.field - field, 360.0f)) < LINE_SAME_DEG);
    }
    for (HeldLine& line : heldLines) {
      if (known || line.active) continue;
      line = {true, field, lineData.distance, now};
      break;
    }
  }

  // Each sensor that sees a line counts for the held line whose expected
  // sensors (lineSpread either side of its way) it's nearest
  int held = 0, only = -1;
  for (int j = 0; j < MAX_LINES; j++) {
    if (heldLines[j].active) held++, only = j;
  }
  float along[MAX_LINES] = {}, x[MAX_LINES] = {}, y[MAX_LINES] = {};
  int count[MAX_LINES] = {};
  float newX = 0.0f, newY = 0.0f;  // sensors past what the only held line explains: a second line
  float newAngle[ball_link::LINE_CHANNELS];
  int newCount = 0;
  if (lineData.seen) {
    for (int i = 0; i < ball_link::LINE_CHANNELS; i++) {
      if (!((lineData.channels >> i) & 1)) continue;
      const float a = i * 360.0f / ball_link::LINE_CHANNELS;
      int best = -1;
      float bestMiss = 1e9f;
      for (int j = 0; j < MAX_LINES; j++) {
        if (!heldLines[j].active) continue;
        const float miss = fabsf(fabsf(remainderf(a - wayOf(heldLines[j]), 360.0f)) - lineSpread(heldLines[j]));
        if (miss < bestMiss) best = j, bestMiss = miss;
      }
      if (best < 0) continue;
      const float round = fabsf(remainderf(a - wayOf(heldLines[best]), 360.0f));
      if (held == 1 && round > lineSpread(heldLines[best]) + LINE_CORNER_SLACK_DEG) {
        newX += cosf(a * DEG_TO_RAD);
        newY += sinf(a * DEG_TO_RAD);
        newAngle[newCount++] = a;
        continue;
      }
      along[best] += cosf((a - wayOf(heldLines[best])) * DEG_TO_RAD);
      x[best] += cosf(a * DEG_TO_RAD);
      y[best] += sinf(a * DEG_TO_RAD);
      count[best]++;
    }
  }
  // A second line: the held one's way turned by the nearest multiple of 90 deg
  // towards its sensors
  if (newCount > 0) {
    const float turn = remainderf(atan2f(newY, newX) * RAD_TO_DEG - wayOf(heldLines[only]), 360.0f);
    float quarter = 90.0f * roundf(turn / 90.0f);
    if (quarter == 0.0f) quarter = turn > 0.0f ? 90.0f : -90.0f;
    for (HeldLine& line : heldLines) {
      if (line.active) continue;
      line = {true, heldLines[only].field + quarter, 0.0f, now};
      for (int k = 0; k < newCount; k++) line.distance += cosf((newAngle[k] - wayOf(line)) * DEG_TO_RAD) / newCount;
      break;
    }
  }

  // Each held line: its distance and way from its own sensors, or out of
  // sight. The flag (faster than the link) keeps them all if the link hasn't
  // given any of them a sensor yet.
  bool anySensor = false;
  for (int j = 0; j < MAX_LINES; j++) anySensor = anySensor || count[j] > 0;
  linesHeld = 0;
  Vec toLine[MAX_LINES];
  for (int j = 0; j < MAX_LINES; j++) {
    HeldLine& line = heldLines[j];
    if (!line.active) continue;
    if (count[j] > 0) {
      line.seenMs = now;
      line.distance = along[j] / count[j];
      // Two or more sensors pointing close to the line's way: refine it, which
      // also follows the line round
      const float turn = remainderf(atan2f(y[j], x[j]) * RAD_TO_DEG - wayOf(line), 360.0f);
      if (count[j] >= 2 && hypotf(x[j], y[j]) >= 0.25f * count[j] && fabsf(turn) < LINE_TURN_DEG) {
        line.field += 0.3f * turn;
      }
    } else if (line.distance >= 0.0f) {
      line.distance = max(line.distance, 1.0f);  // out of sight: at least out at the sensor ring, as far as it knows
    }
    if (flag && !anySensor) line.seenMs = now;
    const float way = wayOf(line) * DEG_TO_RAD;
    toLine[j] = {cosf(way), sinf(way)};
    // Forget it once out of sight for a while, but not while still pushing
    // towards it (it's still right there, between two sensors), up to a limit
    const uint32_t unseen = now - line.seenMs;
    const bool pressing = velocity->x * toLine[j].x + velocity->y * toLine[j].y > 0.0f && unseen < LINE_PRESS_MS;
    if (!pressing && unseen > (line.distance < 0.0f ? LINE_BACK_MS : LINE_MEMORY_MS)) line.active = false;
    else linesHeld++;
  }
  line_stop_arm(linesHeld == 0);  // no more emergency stops while it holds at a line
  lineHolding = linesHeld > 0;

  if (!lineHolding) {
    if (!flag) return false;
    *velocity = {0.0f, 0.0f};  // flag up, but where isn't known yet: stay stopped
    return true;
  }
  // Towards each line no more than its cap, backing off no faster than
  // LINE_BACK_SPEED: any faster and the wheels are at their limit with nothing
  // left for holding the heading, so it spins. Twice round, in case capping one
  // line nudged the motion towards the other.
  for (int pass = 0; pass < 2; pass++) {
    for (int j = 0; j < MAX_LINES; j++) {
      if (!heldLines[j].active) continue;
      const float most = max(-LINE_BACK_SPEED, LINE_GAIN * (heldLines[j].distance - LINE_KEEP));
      const float toward = velocity->x * toLine[j].x + velocity->y * toLine[j].y;
      if (toward > most) *velocity = *velocity + toLine[j] * (most - toward);
    }
  }
  // Near a line everything but backing off is held to LINE_SPEED, so it
  // doesn't run into a second line, e.g. in a corner, before it can react
  Vec back{0.0f, 0.0f};
  for (int j = 0; j < MAX_LINES; j++) {
    if (!heldLines[j].active) continue;
    back = back + toLine[j] * min(0.0f, velocity->x * toLine[j].x + velocity->y * toLine[j].y);
  }
  Vec rest = *velocity - back;
  if (norm(rest) > LINE_SPEED) rest = unit(rest) * LINE_SPEED;
  *velocity = back + rest;
  if (norm(*velocity) > SPEED) *velocity = unit(*velocity) * SPEED;
  return true;
}

// ===== Walls (ultrasonic) =====
// Each ultrasonic eases the motion towards its own side down as whatever is
// that way gets close, wall or robot alike: full speed from SONAR_SLOW_CM out,
// down to a ceiling of SONAR_SPEED at SONAR_CLOSE_CM and nearer. And with
// anything nearer than SONAR_CLOSE_CM, all motion is held to
// SONAR_CLOSE_SPEED, as near a line. Ceilings only: it never makes the robot
// go faster, never stops it and never backs it off (the line limit does
// that). Generous on where it starts, gentle on how much, so it comes up to a
// line slow enough for the line limit, and a robot nearby only costs a little
// speed towards it. Without sonar messages lately it does nothing.
// The distances count from the line: a wall reads SONAR_LINE_CM with the robot
// right at the line, so another field only needs that changed.
constexpr float SONAR_LINE_CM = 10.0f;                    // what a wall reads with the robot at its line
constexpr float SONAR_SLOW_CM = SONAR_LINE_CM + 50.0f;   // starts easing off 50 cm before the line
constexpr float SONAR_CLOSE_CM = SONAR_LINE_CM + 10.0f;  // the last 10 cm before the line: close
constexpr float SONAR_SPEED = 20.0f;       // the lowest ceiling towards a close side (motor %)
constexpr float SONAR_CLOSE_SPEED = 30.0f; // ceiling on all motion while anything is close (motor %)

void limitBySonar(Vec* velocity) {
  if (!sonarData.linked) return;
  static const Vec side[4] = {{0.0f, 1.0f}, {1.0f, 0.0f}, {0.0f, -1.0f}, {-1.0f, 0.0f}};  // front, right, back, left
  bool close = false;
  for (int i = 0; i < 4; i++) {
    if (sonarData.cm[i] == ball_link::SONAR_NONE) continue;
    const float cm = sonarData.cm[i];
    close = close || cm < SONAR_CLOSE_CM;
    const float far = constrain((cm - SONAR_CLOSE_CM) / (SONAR_SLOW_CM - SONAR_CLOSE_CM), 0.0f, 1.0f);
    const float most = SONAR_SPEED + (max(SPEED, SONAR_SPEED) - SONAR_SPEED) * far;
    const float toward = velocity->x * side[i].x + velocity->y * side[i].y;
    if (toward > most) *velocity = *velocity - side[i] * (toward - most);
  }
  if (close && norm(*velocity) > SONAR_CLOSE_SPEED) *velocity = unit(*velocity) * SONAR_CLOSE_SPEED;
}

// When a line is in the way of lining up behind the ball (it's holding at a
// line, and the ball is ahead and on the line's side), getting right behind
// the ball would mean going over the line: it would keep trying to go round,
// get pushed back by the line, and start again. Instead it goes in from where
// it is: forward, sliding towards the ball's line as far as the line lets it.
// Only with the ball within ALONG_LINE_DEG of straight ahead; a ball beside it
// is gone round as usual. False if no line is in the way.
constexpr float ALONG_LINE_DEG = 45.0f;

bool planAlongLine(Vec ball, Move* move) {
  if (!lineHolding || ball.y <= norm(ball) * cosf(ALONG_LINE_DEG * DEG_TO_RAD)) return false;
  const float lineX = cosf(lineData.angle * DEG_TO_RAD);  // + = the line is on the right
  if (ball.x * lineX <= 0.0f) return false;              // the ball isn't on the line's side
  const float speed = min(SPEED, slowTo(CONTACT_SPEED, norm(ball) - 1.0f));  // braking into the ball over RAMP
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
  uint8_t flags;                      // bit 0 seen, 1 have, 2 side is +1, 3 line, 4-6 phase, 7 corner
};
constexpr int SAMPLES = 9000;  // 3 minutes at SAMPLE_MS
constexpr uint32_t SAMPLE_MS = 20;
DMAMEM Sample samples[SAMPLES];  // in the Teensy's second RAM bank
int sampleCount = 0, sampleNext = 0;

void printSample(const Sample& s) {
  Serial.printf("PATH: t=%.2f seen=%d have=%d line=%d corner=%d angle=%.1f intensity=%.1f radii=%.2f phase=%d side=%+d v=%d,%d hdg=%.1f\n",
                s.ms / 1000.0f, s.flags & 1, (s.flags >> 1) & 1, (s.flags >> 3) & 1, s.flags >> 7, s.angle / 10.0f, s.intensity / 10.0f,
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
  s.flags = (ballData.seen ? 1 : 0) | (have ? 2 : 0) | (behindSide > 0.0f ? 4 : 0) | (line ? 8 : 0) | (phase << 4) | (linesHeld > 1 ? 128 : 0);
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
// field's forward (90).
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
//    the robot points), any of which would otherwise be a step of up to 45
//    degrees and a sharp spin. It also keeps a bad reading that gets past the
//    median from spinning it round.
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
  return target;
}

void goBehindBall() {
  static Vec velocity{0.0f, 0.0f};  // motor percent, last asked of the wheels
  static uint32_t lastUs = 0;
  const uint32_t now = millis();
  // In micros: the loop is much faster than a millisecond with the OLED off,
  // so millis would give most loops no time at all and some a whole ms
  const uint32_t nowUs = micros();
  const float dt = min((nowUs - lastUs) * 1e-6f, 0.05f);
  lastUs = nowUs;

  const bool have = digitalRead(BALL_POSESSION) == LOW;  // the possession sensor: LOW = the ball is in
  const float radii = powf(ORBIT_INTENSITY / max(ballData.intensity, 1.0f), DISTANCE_POWER);  // see ORBIT_INTENSITY
  const float a = ballData.angle * DEG_TO_RAD;
  const Vec ball = Vec{cosf(a), sinf(a)} * radii;  // where the IR says it is
  Move move{{0.0f, 0.0f}, 0.0f, PHASE_LINE};
  if (have) {
    // The possession sensor overrules everything else, the IR included: carry
    // it forward, sliding sideways to keep it centred if the IR sees it too.
    // Lines and walls still limit it (limitByLine, limitBySonar below).
    const Vec aim = ballData.seen ? Vec{ball.x, max(CARRY_LOOKAHEAD, ball.y)} : Vec{0.0f, 1.0f};
    move = {unit(aim), SPEED, PHASE_CARRY};
  } else if (ballData.seen && !planFarBall(ball, now, &move) && !planAlongLine(ball, &move)) {
    move = planBehindBall(ball, velocity);
  }

  // What the plan wants, before the acceleration limit and any line (OLED)
  planVx = move.direction.x * move.speed;
  planVy = move.direction.y * move.speed;

  // Limit acceleration: BRAKE when the change is against the way it's going
  // (slowing, turning or reversing), ACCEL when it only adds speed
  Vec change = move.direction * move.speed - velocity;
  const float rate = change.x * velocity.x + change.y * velocity.y < 0.0f ? BRAKE : ACCEL;
  if (norm(change) > rate * dt) change = unit(change) * (rate * dt);
  velocity = velocity + change;

  // A line limits how far it can go towards it (straight away, no ramp)
  const bool onLine = limitByLine(now, &velocity);
  limitBySonar(&velocity);

  logPath(now, have, onLine, radii, move.phase, velocity);

  // Too little to move the robot: stopped. velocity isn't reset to 0 here: a
  // fast loop adds less than 1 each time, so it would never get going again.
  if (norm(velocity) < 1.0f && (onLine || (!ballData.seen && !have))) {
    MotorStop();
    return;
  }
  robot.robot_heading = goalFacingHeading();  // Vector_Motion turns towards it
  Vector_Motion(velocity.x, velocity.y, 0.0f);
}

// ===== FACE line =====
// How it's facing the attack goal, every 50 ms. off is the camera's own word,
// without the gyro: how far the goal is from straight ahead (+ = it's to the
// left), 0 = facing it. Once it has settled:
//  - off about 0: the turning works.
//  - error stays over the threshold with omega not 0 but the robot not
//    turning: omega is too small to turn the wheels from standing.
//  - error about 0 but off not: the heading it's told to face is wrong; goal
//    (the camera and gyro's heading for it) should match target. Unless it
//    says "limit": the goal is past GOAL_FACE_LIMIT_DEG from the field's
//    forward, so it stops at the limit.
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
  const float omega = motionCommand.stopped ? 0.0f : motionCommand.omega;
  if (f.seen) {
    Serial.printf("FACE: seen=1 off=%.1f goal=%.1f%s target=%.1f heading=%.1f error=%.1f omega=%.1f\n",
                  f.off, f.goal, f.limited ? " limit" : "", f.target, f.heading, f.error, omega);
  } else {
    Serial.printf("FACE: seen=0 target=%.1f heading=%.1f error=%.1f omega=%.1f\n", f.target, f.heading,
                  f.error, omega);
  }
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

// ===== Onboard ball calibration =====
// Button 3 on the start screen. The same spins as tools/calibrate.py, without
// the laptop: for each, put the ball straight in front, press button 1 and
// turn the robot once in place by hand, about 10 s. The gyro says when it's
// gone round. The sense board evens the intensity out across directions from
// them and, saved, keeps that table and uses it from then on. The motors stay
// stopped, so the battery can be on. The port angles stay as
// tools/calibrate.py fitted them.
constexpr float CAL_TURN_DEG = 370.0f;    // a little over one turn, so every direction is covered
constexpr uint32_t CAL_MAX_MS = 40000;    // gives up on a turn after this
constexpr uint32_t CAL_TIMED_MS = 12000;  // without the gyro: one steady turn in about 10 s
constexpr uint8_t CAL_NO_ANSWER = 0xFF;   // the sense board didn't answer (not flashed with this?)

enum CalButton { CAL_NONE, CAL_BUTTON_1, CAL_BUTTON_3 };

// Keeps the gyro and the sense board's messages coming while it waits
void calUpdate() {
  update_gyro_sensor();
  update_ball_data();
}

// Button 1 or 3 just pressed, once both had been up for 50 ms (debounce)
CalButton calPressed() {
  static uint32_t upSince = 0;
  static bool armed = false;
  const bool b1 = digitalRead(START_BUTTON) == LOW, b3 = digitalRead(SW3) == LOW;
  if (!b1 && !b3) {
    if (upSince == 0) upSince = millis();
    armed = armed || millis() - upSince >= 50;
    return CAL_NONE;
  }
  upSince = 0;
  if (!armed) return CAL_NONE;
  armed = false;
  return b1 ? CAL_BUTTON_1 : CAL_BUTTON_3;
}

CalButton calWaitButton() {
  for (;;) {
    calUpdate();
    const CalButton button = calPressed();
    if (button != CAL_NONE) return button;
  }
}

// Up to five lines of small text
void calScreen(const char* a, const char* b = "", const char* c = "", const char* d = "", const char* e = "") {
  const char* lines[] = {a, b, c, d, e};
  display.clearDisplay();
  display.setTextSize(1);
  for (int i = 0; i < 5; i++) {
    display.setCursor(0, i * 13);
    display.print(lines[i]);
  }
  display.display();
}

// Sends a command and waits for the sense board's answer to it
uint8_t calCommand(uint8_t command, uint8_t spin) {
  const uint32_t before = calData.updates, start = millis();
  send_cal(command, spin);
  while (millis() - start < 1000) {
    calUpdate();
    if (calData.updates == before) continue;
    const bool recording = calData.state == ball_link::CAL_RECORDING;
    if (command == ball_link::CAL_START ? recording : !recording) return calData.state;
  }
  return CAL_NO_ANSWER;
}

// One spin: the robot turned once by hand while the sense board records.
// Returns the sense board's verdict (CAL_SPIN_OK ...) or CAL_NO_ANSWER
uint8_t calRecordSpin(uint8_t spin, const char* title) {
  if (calCommand(ball_link::CAL_START, spin) != ball_link::CAL_RECORDING) return CAL_NO_ANSWER;
  const bool gyro = gyro_fresh();
  float turned = 0.0f, last = gyroData.heading;
  const uint32_t start = millis();
  uint32_t lastDraw = 0;
  for (;;) {
    calUpdate();
    const uint32_t ms = millis() - start;
    if (gyro) {
      turned += remainderf(gyroData.heading - last, 360.0f);
      last = gyroData.heading;
    }
    if (gyro ? fabsf(turned) >= CAL_TURN_DEG || ms >= CAL_MAX_MS : ms >= CAL_TIMED_MS) break;
    if (calPressed() == CAL_BUTTON_3) break;  // stop early
    if (millis() - lastDraw >= 200) {
      lastDraw = millis();
      char progress[24], readings[24];
      if (gyro) snprintf(progress, sizeof(progress), "turned %.0f of %.0f", fabsf(turned), CAL_TURN_DEG);
      else snprintf(progress, sizeof(progress), "no gyro: %lu s left", (CAL_TIMED_MS - ms) / 1000 + 1);
      snprintf(readings, sizeof(readings), "readings %u", calData.readings);
      calScreen(title, "Turn it once by hand", progress, readings, ballData.seen ? "3: stop" : "ball: not seen");
    }
  }
  return calCommand(ball_link::CAL_STOP, spin);
}

void calibrateBall() {
  struct Spin {
    uint8_t spin;
    const char* name;
    const char* where;
  };
  const Spin spins[] = {{ball_link::SPIN_NEAR, "near", "a hand (~20 cm) away"},
                        {ball_link::SPIN_MIDDLE, "middle", "about 60 cm away"},
                        {ball_link::SPIN_FAR, "far", "about 1.2 m away"}};
  int good = 0;
  if (calCommand(ball_link::CAL_CANCEL, 0) == CAL_NO_ANSWER) {
    calScreen("Ball calibration", "No answer from the", "sense board. Flash it", "with this version?");
    delay(3000);
  } else {
    for (int i = 0; i < 3; i++) {
      char title[24];
      snprintf(title, sizeof(title), "Ball cal %d/3: %s", i + 1, spins[i].name);
      for (;;) {
        calScreen(title, "Ball straight ahead,", spins[i].where, "", "1: record  3: skip");
        if (calWaitButton() == CAL_BUTTON_3) break;
        const uint8_t result = calRecordSpin(spins[i].spin, title);
        if (result == ball_link::CAL_SPIN_OK) {
          char read[24];
          snprintf(read, sizeof(read), "ok, read %.1f", calData.raw);
          calScreen(title, read);
          delay(1500);
          good++;
          break;
        }
        if (result == ball_link::CAL_SPIN_MISSED) calScreen(title, "Missed directions:", "turn steadily, once", "", "1: redo  3: skip");
        else if (result == ball_link::CAL_SPIN_BLIND) calScreen(title, "Barely saw the ball:", "shake it to wake it", "", "1: redo  3: skip");
        else calScreen(title, "No answer from the", "sense board", "", "1: redo  3: skip");
        if (calWaitButton() == CAL_BUTTON_3) break;
      }
    }
    if (good == 0) {
      calScreen("Ball calibration", "Nothing recorded,", "nothing changed");
      delay(2000);
    } else {
      calScreen("Ball calibration", "Save it?", "", "1: save, use it", "3: throw it away");
      if (calWaitButton() == CAL_BUTTON_1) {
        const bool saved = calCommand(ball_link::CAL_SAVE, 0) == ball_link::CAL_SAVED;
        calScreen("Ball calibration", saved ? "Saved, in use now" : "Not saved: no answer");
      } else {
        calCommand(ball_link::CAL_CANCEL, 0);
        calScreen("Ball calibration", "Thrown away,", "nothing changed");
      }
      delay(2000);
    }
  }
  // Both buttons up before going back, so button 1 doesn't start a run
  while (digitalRead(START_BUTTON) == LOW || digitalRead(SW3) == LOW) calUpdate();
  delay(50);
}

void drawStartScreen(bool crashed, const char* camera, const char* goal, const char* sonar) {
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
  if (!crashed) {
    display.setCursor(0, 37);
    display.print("3: calibrate ball");
  }
  display.setCursor(0, 46);
  display.print(sonar);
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
  char shownCamera[24], shownGoal[48], shownSonar[24];
  cameraStatusText(shownCamera, sizeof(shownCamera));
  goalHeadingText(shownGoal, sizeof(shownGoal));
  sonarText(shownSonar, sizeof(shownSonar));
  drawStartScreen(crashed, shownCamera, shownGoal, shownSonar);
  uint32_t lastWait = 0, lastDraw = millis();
  bool portOpen = false;
  while (digitalRead(START_BUTTON) == HIGH) {
    if (digitalRead(SW3) == LOW) {
      calibrateBall();
      drawStartScreen(crashed, shownCamera, shownGoal, shownSonar);
      lastDraw = millis();
    }
    update_gyro_sensor();
    update_ball_data();  // for the sonar line: check the ultrasonics before starting
    update_camera();
    print_camera_timing();  // CAMTIME: once a second
    char camera[24], goal[48], sonar[24];
    cameraStatusText(camera, sizeof(camera));
    goalHeadingText(goal, sizeof(goal));
    sonarText(sonar, sizeof(sonar));
    // Redraw on a change, at most 5 times a second: a redraw takes ~25 ms
    if ((strcmp(camera, shownCamera) || strcmp(goal, shownGoal) || strcmp(sonar, shownSonar)) &&
        millis() - lastDraw >= 200) {
      strcpy(shownCamera, camera);
      strcpy(shownGoal, goal);
      strcpy(shownSonar, sonar);
      drawStartScreen(crashed, shownCamera, shownGoal, shownSonar);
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
  update_camera();
  if (Serial.available() && Serial.read() == 'd') sendRecording();  // tools/read_runs.py asks with 'd'
  goBehindBall();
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
