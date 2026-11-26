#include <Arduino.h>
#include <core_act.h>
#include <ball_link.h>

// ===== OLED =====
// 128x64: top bar (y 0-9) with the gyro heading, then six rows of 9 px.
#define UI_BODY_Y 11
#define UI_ROW 9
bool lineHolding = false;  // a line is limiting the motion (limitByLine)
uint32_t lastKickMs = 0;   // millis() of the last kick, for the top bar
int linesHeld = 0;  // how many lines are limiting the motion: 2 = in a corner
float planVx = 0.0f, planVy = 0.0f;  // what the plan wants, before the acceleration limit and lines, motor %

void drawTopBar() {
  display.setTextSize(1);
  display.setCursor(0, 0);
  display.print("H ");
  display.print(gyroData.heading, 1);
  if (line_flag()) {
    display.setCursor(64, 0);
    display.print("LINE");
  }
  // Kicker, top right: "KICK!" for a second after each kick, then "K 10s"
  // counting down while it charges, "K rdy" once it can kick, "K off" when it
  // isn't charging at all (KICKER false)
  display.setCursor(98, 0);
  if (kicker_kicks() > 0 && millis() - lastKickMs < 1000) display.print("KICK!");
  else if (kicker_state() == KICKER_READY) display.print("K rdy");
  else if (kicker_state() == KICKER_RAMP || kicker_state() == KICKER_HOLD) display.printf("K %lus", (kicker_ms_to_ready() + 999) / 1000);
  else display.print("K off");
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
// By the ball's direction. The direction is good all the way round; the
// intensity is only a distance with the ball in front. To the side and behind,
// one 40 kHz port sees the ball at a time: it reads about the same from 20 cm
// to 40 cm, and between two ports a ball a hand away reads like one at 60 cm.
// (src/act_circle.cpp is the older way: a circle sized from the intensity.)
//
// With the ball close, which way it drives depends only on where the ball is
// round the robot (degrees from straight ahead, either side; "ahead" is the
// way to attack, see below, which is the robot's nose once it faces the goal):
//
//   ball at               forward                sideways
//   0 to GO               SPEED                  small, to centre it (LINEUP_GAIN)
//   GO to STOP            fading to none         up to LINEUP_SPEED towards it
//   STOP to SLIDE         none                   LINEUP_SPEED, fading out by SLIDE
//   BACK to BACK_FULL     none to SPEED back     none
//   BACK_FULL to BESIDE   SPEED back             none
//   BESIDE to 180         back fading to none    away from it, up to OUT_SPEED
//
// So from in front of the ball it slides clear of it, drives straight back
// past it, slides in behind it and comes forward. Straight lines, because the
// readings arrive late: going round a ball 20 cm away at speed, the ball's
// direction has moved on some 30 degrees by the time it's acted on, which a
// circle can't take (it cuts in or swings wide) and a straight pass can.
//
// With the ball not close it drives at SPEED for the ball, turned a little
// further from straight ahead (LEAD) so it comes up beside the ball, not at
// it. In between it blends the two by how close the ball is.
//
// How close: from the intensity, but held. It goes up at once and comes down
// slowly (CLOSE_FALL), because a high reading is always a close ball and a low
// one may only be the ball between two ports. And with the ball behind the
// robot it's taken to be at least a little close (BEHIND_CLOSE), as backing
// into it is the worst it can do.
//
// How tight it goes round is set by how late it counts the ball as close
// (CLOSE_FULL_INTENSITY: it keeps heading for the ball until then) and by how
// soon it stops backing and comes in (BACK_DEG, STOP_DEG, STOP_OPEN_DEG).
// Tighter costs hits: nothing tells it a ball 15 cm to the side from one at
// 40 cm, so the closer it cuts in, the more often the ball is nearer than it
// took it to be.
constexpr float GO_DEG = 5.0f;       // ball this close to straight ahead: forward at full
constexpr float STOP_DEG = 40.0f;    // ball this far off, and close: no forward, only sliding.
                                     // Lower lines up more exactly but ends further behind the ball
constexpr float STOP_OPEN_DEG = 50.0f;  // the same with the ball not close: it can come forward from
                                        // further off the ball's line while it still has room
constexpr float BACK_DEG = 80.0f;    // further off than this it backs away.
                                     // Higher stops backing sooner: less far behind the ball
constexpr float BACK_FULL_DEG = 100.0f;  // backing at SPEED from here round, easing off in step down
                                         // to BACK_DEG. So it starts to slow while the ball is still
                                         // beside it: at 90 it sailed on well behind the ball
constexpr float SLIDE_DEG = 80.0f;   // the slide in behind the ball starts here, full by STOP
constexpr float BESIDE_DEG = 135.0f; // from BACK_FULL round to here: straight back. Past here it
                                     // slides away from the ball more and backs less. Higher passes
                                     // a ball that starts behind it closer
static_assert(GO_DEG < STOP_DEG && STOP_DEG <= STOP_OPEN_DEG && STOP_OPEN_DEG < BACK_DEG && STOP_OPEN_DEG < SLIDE_DEG &&
              BACK_DEG < BACK_FULL_DEG && SLIDE_DEG <= 90.0f && BESIDE_DEG > BACK_FULL_DEG && BESIDE_DEG < 150.0f, "the angles must be in order");
constexpr float LINEUP_GAIN = 130.0f;     // motor % sideways with the ball 90 deg off ahead, less in
                                          // step (the sine): 34 at 15 deg. Higher closes in faster but
                                          // overshoots, as readings arrive late
constexpr float LINEUP_DAMPING = 0.3f;    // takes this much of its sideways speed off the slide. The
                                          // readings arrive late, so it has slid further than they say:
                                          // this brakes it before it overshoots. 0 = no braking
constexpr float LINEUP_SPEED = 45.0f;     // fastest it slides sideways lining up (motor %)
constexpr float SIDE_HOLD_DEG = 15.0f;    // ball this close to straight behind the robot: keeps going
                                          // round the way it was. The rear readings sit at about +-169
                                          // whichever side the ball is, so this has to cover them, or a
                                          // ball behind flips it left and right

// How close the ball is, 0 to 1
constexpr float CLOSE_FROM_INTENSITY = 22.0f;  // this or lower: not close (0). Higher = heads for the
                                               // ball for longer before it starts round it (14 went round wide)
constexpr float CLOSE_FULL_INTENSITY = 34.0f;  // this or higher: close (1): about what one port reads
                                               // full. In between in step. Higher = goes round tighter
static_assert(CLOSE_FROM_INTENSITY < CLOSE_FULL_INTENSITY, "CLOSE_FROM_INTENSITY must be the lower");
constexpr float CLOSE_FALL = 40.0f;    // intensity a second the held reading comes down by: about
                                       // half a second from close to not. Faster forgets a close ball
                                       // sooner between ports; slower is later to see it has gone
constexpr float BEHIND_CLOSE = 0.3f;   // with the ball behind the robot (150 or more; fading in from
                                       // BESIDE_DEG) it's at least this close
// Touching: with the ball against the robot and not in front, it never drives
// into it. Whatever part of the move heads for the ball is taken out, so what
// is left goes round it (back and across) until the ball is in front. Before
// this it slid or drove into a ball at its corner or side and pushed it away
// (2026-11-22). The intensities are on the calibration's scale: near (a hand
// away) reads 34 and the touching spin 60 (SPIN_TARGET in ball_intensity.h).
constexpr float TOUCH_FROM_INTENSITY = 42.0f;  // this or lower: not touching. Set it very high
                                               // (1000) to switch the rule off
constexpr float TOUCH_FULL_INTENSITY = 54.0f;  // this or higher: touching. In between in step
constexpr float TOUCH_SIDE_DEG = 20.0f;  // ball this far off straight ahead or more: the rule in
                                         // full, fading to none at GO_DEG. Nearer ahead than that
                                         // it's going in, and driving into the ball is the point
static_assert(TOUCH_FROM_INTENSITY < TOUCH_FULL_INTENSITY && TOUCH_SIDE_DEG > GO_DEG, "touching: from below full, side past GO");
// Not close: drives for the ball's direction turned further from ahead by
// LEAD times it, up to LEAD_MAX_DEG
constexpr float LEAD = 1.0f;
constexpr float LEAD_MAX_DEG = 30.0f;  // 0.5 and 15 (to 2026-11-25) drove nearly at the ball: 11 deg
                                       // outside one 30 deg off the nose. Higher goes round it wider

// Speed, motor percent. SPEED: for a ball that isn't close, in at a lined-up
// ball, back past a ball beside it, and carrying. OUT_SPEED: sliding clear of
// a ball behind it. LINEUP_SPEED: the slide in behind the ball. They stay
// under MOTOR_SPEED_LIMIT (100), the wheels' cap: a wheel at the cap has
// nothing left for turning, so the heading correction would lose its hold.
// Lines and walls still slow it (LINE_SPEED, SONAR_SPEED).
constexpr float SPEED = 80.0f;           // 100 gets behind the ball no sooner (it sails past and has
                                         // to come back) and hits it side-on more
constexpr float OUT_SPEED = 65.0f;
static_assert(LINEUP_SPEED <= OUT_SPEED && OUT_SPEED <= SPEED, "LINEUP_SPEED <= OUT_SPEED <= SPEED");
constexpr float MIN_SPEED = 22.0f;       // slowest it drives: lower and the motors stop moving the robot
constexpr float CARRY_LOOKAHEAD = 0.3f;  // carrying, it steers no further sideways than the ball being
                                         // this far ahead for 1 to the side (about 73 deg off ahead)
constexpr float ACCEL = 400.0f;          // motor percent per second speeding up: 0 to SPEED in
                                         // SPEED / ACCEL seconds. This has the most say in how long
                                         // getting behind the ball takes: that's nearly all setting
                                         // off and changing direction, hardly any steady driving.
                                         // Lower it (it was 200) if the wheels spin setting off
constexpr float BRAKE = 600.0f;          // motor percent per second slowing down, turning or going back
                                         // the other way. At ACCEL it took 0.3 s to stop from 65 and
                                         // backed up well past the back of the ball before it came forward

// Robot frame: +y = the way the robot faces, +x = its right (0 deg of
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

// For the PATH printout. PHASE_PUSH is with the ball within the stop angle of ahead
// (lining up and going in), PHASE_ARC the rest of the way round it,
// PHASE_STRAIGHT straight at a far ball (planFarBall).
// PHASE_LINE (src/act_circle.cpp's run in to its circle) is only "no plan" here.
enum Phase { PHASE_LINE, PHASE_ARC, PHASE_PUSH, PHASE_CARRY, PHASE_STRAIGHT };

struct Move {
  Vec direction;  // unit vector
  float speed;    // motor percent
  Phase phase;
};

// A far ball (only the 38 kHz ports see it, beyond about 1.2 m): straight at
// it, not round it. Going round only matters close in, and far
// out the direction is too rough to plan a way round by. It keeps going
// straight for FAR_HOLD_MS after the 40 kHz ports first see the ball again,
// so the ball flickering in and out of their range doesn't flip it between
// the two.
constexpr uint32_t FAR_HOLD_MS = 150;

bool planFarBall(Vec ball, uint32_t now, Move* move) {
  static uint32_t farMs = 0;
  if (ballData.far) farMs = now;
  if (farMs == 0 || now - farMs > FAR_HOLD_MS) return false;
  *move = {unit(ball), SPEED, PHASE_STRAIGHT};
  return true;
}

// ===== The way to attack =====
// "Ahead" in the table above is the way to attack, not the way the robot's
// nose points. They differ whenever it turns to face the goal:
//  - The heading correction leaves the nose up to 6 degrees off the heading
//    it's told to face (robot.heading_resume), and a turn is slow: about 2
//    degrees a second for each degree off, so half a second into a 45 degree
//    turn it's still some 15 off. Planned from the nose, the path bent with
//    every turn and every wobble, and it met the ball lined up with wherever
//    the nose had got to, not with the goal.
//  - The robot looks at the goal from beside the ball while it goes round, not
//    from behind it. From there the goal is further round, by BALL_GOAL_SHARE
//    of the way the ball is off it.
// So the way to attack is the heading it's told to face (robot.robot_heading:
// at the goal, or up the field with no goal in view), less BALL_GOAL_SHARE of
// the ball's direction: about the way from the ball to the goal. The ball's
// direction is turned into that frame for the planner and the move it gives is
// turned back for the wheels, so the nose can be anywhere without the path
// changing. Carrying the ball still goes by the nose: the ball is on it.
constexpr float BALL_GOAL_SHARE = 0.2f;  // how far the ball is taken to be, over how far the goal
                                         // is: 0.2 is a ball 30 cm away with the goal 1.5 m away.
                                         // 0 = straight from the heading it's told to face. Higher
                                         // backs further past the ball before it comes in

// v turned by deg, counter-clockwise
Vec turn(Vec v, float deg) {
  const float c = cosf(deg * DEG_TO_RAD), s = sinf(deg * DEG_TO_RAD);
  return {v.x * c - v.y * s, v.x * s + v.y * c};
}

// How far the way to attack is from the robot's nose, degrees: + = to its
// left. ball: the ball's direction from the nose (unit)
float attackOffNose(Vec ball) {
  if (!gyro_fresh()) return 0.0f;  // not holding a heading (headingCorrection): by the nose
  // The heading it's told to face, from the nose: both are 90 = up the field, CCW positive
  const float told = remainderf(robot.robot_heading - (90.0f - gyroData.heading), 360.0f) * DEG_TO_RAD;
  const Vec attack = Vec{-sinf(told), cosf(told)} - ball * BALL_GOAL_SHARE;
  return atan2f(-attack.x, attack.y) * RAD_TO_DEG;
}
float attackTurn = 0.0f;  // attackOffNose as last used, for PATH

float behindSide = 1.0f;  // which way round the ball: +1 or -1
float ballClose = 0.0f;   // how close the ball is taken to be, 0 to 1 (see CLOSE_FROM_INTENSITY), for PATH

// 0 at `from` or less, 1 at `to` or more, in step in between
float ramp(float value, float from, float to) {
  return constrain((value - from) / (to - from), 0.0f, 1.0f);
}

// The way to drive to get behind the ball, all of it measured from the way to
// attack (attackOffNose), not the robot's nose. ball: the direction it's in (unit).
// velocity: what the wheels were last asked for (motor %), for LINEUP_DAMPING.
// heldIntensity: the intensity, held (CLOSE_FALL)
Move planBehindBall(Vec ball, Vec velocity, float heldIntensity) {
  // How far the ball is from straight ahead, in degrees: + = to the left
  const float off = atan2f(-ball.x, ball.y) * RAD_TO_DEG;
  const float away = fabsf(off);

  // Which side the ball is taken to be on. With it nearly straight behind
  // (within SIDE_HOLD_DEG) keep the last side, so noise can't flip it; then
  // its direction is measured that way round (so it can be over 180)
  if (away < 180.0f - SIDE_HOLD_DEG) behindSide = off >= 0.0f ? 1.0f : -1.0f;
  const float around = off * behindSide >= 0.0f ? away : 360.0f - away;

  const float close = ramp(heldIntensity, CLOSE_FROM_INTENSITY, CLOSE_FULL_INTENSITY);
  ballClose = max(close, BEHIND_CLOSE * ramp(away, BESIDE_DEG, 150.0f));

  // 1. Close: by the table above. towards = sideways, towards the ball's side.
  //    stop: where forward has faded to none, further off with room in front
  const float a = min(around, 180.0f);
  const float stop = STOP_OPEN_DEG + (STOP_DEG - STOP_OPEN_DEG) * close;
  float forward, towards;
  if (a <= stop) {
    forward = SPEED * (1.0f - ramp(a, GO_DEG, stop));
    towards = min(LINEUP_SPEED, LINEUP_GAIN * sinf(a * DEG_TO_RAD));
  } else {
    const float out = ramp(a, BESIDE_DEG, 180.0f);  // 0 beside the ball, 1 with it straight behind
    forward = -SPEED * ramp(a, BACK_DEG, BACK_FULL_DEG) * (1.0f - out);
    towards = LINEUP_SPEED * (1.0f - ramp(a, stop, SLIDE_DEG)) - OUT_SPEED * out;
  }

  // 2. Not close: for the ball, turned a little further from ahead
  const float lead = (around + min(LEAD * around, LEAD_MAX_DEG)) * DEG_TO_RAD;
  forward = SPEED * cosf(lead) * (1.0f - ballClose) + forward * ballClose;
  towards = SPEED * sinf(lead) * (1.0f - ballClose) + towards * ballClose;

  // The ball's side is the left (-x) with behindSide +1
  Vec wanted{-behindSide * towards, forward};
  if (a <= stop) wanted.x -= LINEUP_DAMPING * velocity.x;

  // 3. Touching and not in front: without the part that heads for the ball
  const float touching = ramp(heldIntensity, TOUCH_FROM_INTENSITY, TOUCH_FULL_INTENSITY) * ramp(away, GO_DEG, TOUCH_SIDE_DEG);
  const float into = wanted.x * ball.x + wanted.y * ball.y;  // motor % towards the ball
  if (into > 0.0f) wanted = wanted - ball * (touching * into);
  return {unit(wanted), max(MIN_SPEED, norm(wanted)), a <= stop ? PHASE_PUSH : PHASE_ARC};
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
constexpr bool LINE_SENSORS = false;      // false: lines limit nothing and never stop the motors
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
constexpr bool SONAR_LIMITS = true;   // false: the ultrasonics limit nothing
constexpr float SONAR_LINE_CM = 10.0f;                    // what a wall reads with the robot at its line
constexpr float SONAR_SLOW_CM = SONAR_LINE_CM + 50.0f;   // starts easing off 50 cm before the line
constexpr float SONAR_CLOSE_CM = SONAR_LINE_CM + 10.0f;  // the last 10 cm before the line: close
constexpr float SONAR_SPEED = 20.0f;       // the lowest ceiling towards a close side (motor %)
constexpr float SONAR_CLOSE_SPEED = 30.0f; // ceiling on all motion while anything is close (motor %)
// The ultrasonics see the ball too: with it on the nose the front one read 5
// to 8 cm (2026-11-22 21:39 recording), and in the 20:43 one, circling the
// ball, all motion sat at SONAR_CLOSE_SPEED for 94% of the run. So an
// ultrasonic that looks the ball's way while the ball is near counts for
// nothing: what it reads may be the ball. That leaves the robot blind to a
// wall behind the ball, so towards that side it's held to SONAR_BALL_SPEED:
// slower than SPEED, as it may meet a line with no warning, but well over
// SONAR_SPEED, as most of the time there's only the ball there.
// (With the limits off altogether it ran over the lines at SPEED: the line
// sensors only see a line once it's under the robot, too late to stop from 80.)
constexpr float SONAR_BALL_DEG = 40.0f;        // the ball within this of the way an ultrasonic looks,
constexpr float SONAR_BALL_INTENSITY = 20.0f;  // and this near or nearer (about 40 cm): it may be reading
                                               // the ball
constexpr float SONAR_BALL_SPEED = 50.0f;      // ceiling towards that side meanwhile (motor %)

// ball: the ball's direction from the nose (unit). ballNear: it's near enough
// for an ultrasonic to be reading it (SONAR_BALL_INTENSITY, or the robot has it)
void limitBySonar(Vec* velocity, Vec ball, bool ballNear) {
  if (!SONAR_LIMITS || !sonarData.linked) return;
  static const Vec side[4] = {{0.0f, 1.0f}, {1.0f, 0.0f}, {0.0f, -1.0f}, {-1.0f, 0.0f}};  // front, right, back, left
  bool close = false;
  for (int i = 0; i < 4; i++) {
    float most;
    if (ballNear && side[i].x * ball.x + side[i].y * ball.y > cosf(SONAR_BALL_DEG * DEG_TO_RAD)) {
      most = SONAR_BALL_SPEED;  // it may be reading the ball: blind this way
    } else {
      if (sonarData.cm[i] == ball_link::SONAR_NONE) continue;
      const float cm = sonarData.cm[i];
      close = close || cm < SONAR_CLOSE_CM;
      const float far = constrain((cm - SONAR_CLOSE_CM) / (SONAR_SLOW_CM - SONAR_CLOSE_CM), 0.0f, 1.0f);
      most = SONAR_SPEED + (max(SPEED, SONAR_SPEED) - SONAR_SPEED) * far;
    }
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
  if (!lineHolding || ball.y <= cosf(ALONG_LINE_DEG * DEG_TO_RAD)) return false;
  const float lineX = cosf(lineData.angle * DEG_TO_RAD);  // + = the line is on the right
  if (ball.x * lineX <= 0.0f) return false;              // the ball isn't on the line's side
  *move = {unit({LINEUP_GAIN * ball.x, SPEED}), SPEED, PHASE_PUSH};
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
  int16_t attack;                     // tenths: attackTurn
  int16_t face;                       // tenths: the heading it's told to face (robot.robot_heading)
  int16_t goal;                       // tenths: the attack goal's heading round the field as the camera
                                      // has it, unfiltered (goalFieldHeading); GOAL_UNSEEN = not in view
  uint8_t sonar[4];                   // cm front, right, back, left; 255 = no echo, or 255 and over
  uint8_t kicker, kicks;              // kicker_state() (3 = ready) and kicks so far (wraps at 256)
  uint8_t in;                         // percent: haveShare
  uint8_t goalWidth;                  // degrees: the attack goal's width as the camera has it, 0 = not known
  uint16_t close;                     // hundredths: ballClose
  int8_t vx, vy;                      // motor percent
  uint8_t flags;                      // bit 0 seen, 1 have, 2 side is +1, 3 line, 4-6 phase, 7 corner
};
constexpr int SAMPLES = 9000;  // 3 minutes at SAMPLE_MS
constexpr uint32_t SAMPLE_MS = 20;
constexpr int16_t GOAL_UNSEEN = 9999;
bool goalFieldHeading(float* heading);  // below, with facing the goal
const GoalView& attackGoal();           // likewise
extern float haveShare;                 // below, with having the ball
DMAMEM Sample samples[SAMPLES];  // in the Teensy's second RAM bank
int sampleCount = 0, sampleNext = 0;

void printSample(const Sample& s) {
  Serial.printf("PATH: t=%.2f seen=%d have=%d line=%d corner=%d angle=%.1f intensity=%.1f close=%.2f phase=%d side=%+d v=%d,%d hdg=%.1f attack=%.1f face=%.1f goal=%.1f sonar=%u,%u,%u,%u kicker=%u kicks=%u in=%u gw=%u\n",
                s.ms / 1000.0f, s.flags & 1, (s.flags >> 1) & 1, (s.flags >> 3) & 1, s.flags >> 7, s.angle / 10.0f, s.intensity / 10.0f,
                s.close / 100.0f, (s.flags >> 4) & 7, (s.flags & 4) ? 1 : -1, s.vx, s.vy, s.heading / 10.0f, s.attack / 10.0f, s.face / 10.0f, s.goal / 10.0f,
                s.sonar[0], s.sonar[1], s.sonar[2], s.sonar[3], s.kicker, s.kicks, s.in, s.goalWidth);
}

// Called every loop: records every SAMPLE_MS, and prints live every 3rd sample
void logPath(uint32_t now, bool have, bool line, Phase phase, Vec velocity) {
  static uint32_t lastSample = 0;
  static int sinceLive = 0;
  if (now - lastSample < SAMPLE_MS) return;
  lastSample = now;
  Sample s;
  s.ms = now;
  s.angle = lroundf(ballData.angle * 10.0f);
  s.intensity = lroundf(constrain(ballData.intensity, -3000.0f, 3000.0f) * 10.0f);
  s.heading = lroundf(gyroData.heading * 10.0f);
  s.attack = lroundf(attackTurn * 10.0f);
  s.face = lroundf(robot.robot_heading * 10.0f);
  float goalHeading;
  s.goal = goalFieldHeading(&goalHeading) ? lroundf(goalHeading * 10.0f) : GOAL_UNSEEN;
  s.kicker = kicker_state();
  s.in = lroundf(haveShare * 100.0f);
  s.goalWidth = lroundf(constrain(attackGoal().width, 0.0f, 255.0f));
  s.kicks = kicker_kicks();
  for (int i = 0; i < 4; i++) s.sonar[i] = sonarData.linked && sonarData.cm[i] < 255 ? sonarData.cm[i] : 255;
  s.close = lroundf(ballClose * 100.0f);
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
// The robot turns to face the goal it attacks. "Behind the ball" then means
// lined up with that goal (see "The way to attack" above planBehindBall), and
// carrying the ball goes towards it. The camera's angle for the goal becomes a heading round the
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
//    the robot points). Before this, each of those was a step of up to 45
//    degrees, which the heading correction turned into a sharp spin. It also
//    keeps a bad reading that gets past the median from spinning it round.
constexpr bool ATTACK_BLUE = true;            // false: attack the yellow goal
constexpr float GOAL_FACE_LIMIT_DEG = 45.0f;  // furthest it turns from the field's forward, either way
constexpr uint32_t GOAL_HOLD_MS = 1000;
constexpr float GOAL_SMOOTH = 0.3f;           // share of each new camera reading taken, 0-1
constexpr float GOAL_TURN_DPS = 30.0f;        // fastest the heading to face moves, deg a second. "Behind
                                              // the ball" is measured from this heading (attackOffNose), so
                                              // the faster it moves, the more the way round the ball shifts
                                              // under the robot. At 90 (2026-11-22 recording) it was moving
                                              // faster than 45 a second for a quarter of the run, between 45
                                              // and 135, and the robot went round and round the ball. Standing
                                              // still, the camera's goal jumped 30 degrees for 0.5 to 2 s five
                                              // times in a minute: at 30 a jump like that moves it far less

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

// ===== Having the ball =====
// The possession sensor's pin doesn't sit LOW while the ball is in: it
// flickers. In the 2026-11-22 21:39 recording, with the ball against the nose
// it read LOW in 10 to 20% of samples and never in two running (20 ms apart);
// with the ball 10 degrees to one side or a hand away, in none. Most likely it
// answers to the ball's own light, which is pulsed. So "has the ball" goes by
// the share of the last readings that were LOW, not by the pin's level now.
constexpr float HAVE_AVERAGE_S = 0.05f;  // the share is over about this long
constexpr float HAVE_ON_SHARE = 0.05f;   // this share LOW or more: it has the ball
constexpr float HAVE_OFF_SHARE = 0.02f;  // under this: it doesn't. In between: as it was
constexpr float HAVE_MOST_WEIGHT = 0.02f;  // the most one reading counts, so that after a long
                                           // loop (an OLED redraw) one LOW can't make it "have"
float haveShare = 0.0f;  // share of the possession sensor's last readings that were LOW, for PATH

// Call once every loop. dt: seconds since the last call
bool haveBall(float dt) {
  static bool have = false;
  const float low = digitalRead(BALL_POSESSION) == LOW ? 1.0f : 0.0f;
  haveShare += (low - haveShare) * min(dt / HAVE_AVERAGE_S, HAVE_MOST_WEIGHT);
  if (haveShare >= HAVE_ON_SHARE) have = true;
  else if (haveShare < HAVE_OFF_SHARE) have = false;
  return have;
}

// ===== Kicking =====
// It kicks when all of these hold:
//  - the kicker is charged (10 s after the start and after each kick),
//  - the possession sensor has had the ball for KICK_HAVE_MS, so a ball that
//    only bounces past it doesn't count,
//  - the robot's nose, which is the way the ball leaves, points into the goal
//    it attacks: no further from the goal's middle than KICK_GOAL_SHARE of
//    the way to its end, as the camera sees it. So the nearer the goal, the
//    wider it looks and the further off its middle a kick may be.
// Otherwise it carries the ball as before, turning towards the goal, and kicks
// once they hold. With the goal out of the camera's view it never kicks.
constexpr bool KICKER = true;             // false: never charges, never kicks
constexpr float KICK_GOAL_SHARE = 0.6f;   // 1 = anywhere between the goal's two ends as the camera
                                          // has them. The ball is 7 cm of the goal's 60, and the
                                          // ends and the nose are each a few degrees out, so less
constexpr float KICK_AIM_MIN_DEG = 6.0f;  // never asks for closer than this, however narrow the goal
                                          // looks: the heading correction leaves the nose up to 6
                                          // off (robot.heading_resume), so it might never kick
constexpr float KICK_AIM_DEG = 20.0f;     // with a camera that doesn't send the goal's ends (an older
                                          // main.py): the goal's direction within this of the nose.
                                          // A goal 60 cm wide reaches this far either side of its
                                          // middle from about 0.7 m (10: 1.5 m, 15: 1 m, 30: 0.45 m)
constexpr uint32_t KICK_HAVE_MS = 40;

bool readyToKick(bool have, uint32_t now) {
  static uint32_t haveSince = 0;
  static bool had = false;
  if (have && !had) haveSince = now;
  had = have;
  if (!have || now - haveSince < KICK_HAVE_MS) return false;
  const GoalView& goal = attackGoal();
  if (!goal.seen) return false;
  if (goal.width <= 0.0f) return fabsf(remainderf(goal.angle - 90.0f, 360.0f)) <= KICK_AIM_DEG;
  const float most = max(KICK_AIM_MIN_DEG, KICK_GOAL_SHARE * goal.width / 2.0f);
  return fabsf(remainderf(goal.middle - 90.0f, 360.0f)) <= most;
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

  const bool have = haveBall(dt);  // the possession sensor, see "Having the ball"
  if (KICKER && readyToKick(have, now) && kicker_kick()) {
    lastKickMs = now;
    Serial.println("KICK");
  }
  const float a = ballData.angle * DEG_TO_RAD;
  const Vec ball{cosf(a), sinf(a)};  // the direction the IR says it's in, from the robot's nose
  // The intensity, held: up at once, down at CLOSE_FALL (see "How close")
  static float heldIntensity = 0.0f;
  heldIntensity = max(ballData.seen ? ballData.intensity : 0.0f, heldIntensity - CLOSE_FALL * dt);
  Move move{{0.0f, 0.0f}, 0.0f, PHASE_LINE};
  if (have) {
    // The possession sensor overrules everything else, the IR included: carry
    // it forward, sliding sideways to keep it centred if the IR sees it too.
    // Lines and walls still limit it (limitByLine, limitBySonar below).
    const Vec aim = ballData.seen ? Vec{ball.x, max(CARRY_LOOKAHEAD, ball.y)} : Vec{0.0f, 1.0f};
    move = {unit(aim), SPEED, PHASE_CARRY};
  } else if (ballData.seen && !planFarBall(ball, now, &move) && !planAlongLine(ball, &move)) {
    // Planned from the way to attack, then turned back to the robot's own frame
    attackTurn = attackOffNose(ball);
    move = planBehindBall(turn(ball, -attackTurn), turn(velocity, -attackTurn), heldIntensity);
    move.direction = turn(move.direction, attackTurn);
  }

  // What the plan wants, before the acceleration limit and any line (OLED)
  planVx = move.direction.x * move.speed;
  planVy = move.direction.y * move.speed;

  // Under MIN_SPEED the robot doesn't move, so setting off, or coming back the
  // other way, it starts from MIN_SPEED: ramping up to it was time stood still
  if (norm(velocity) < MIN_SPEED && move.speed >= MIN_SPEED) velocity = move.direction * MIN_SPEED;

  // Limit acceleration: BRAKE when the change is against the way it's going
  // (slowing, turning or reversing), ACCEL when it only adds speed
  Vec change = move.direction * move.speed - velocity;
  const float rate = change.x * velocity.x + change.y * velocity.y < 0.0f ? BRAKE : ACCEL;
  if (norm(change) > rate * dt) change = unit(change) * (rate * dt);
  velocity = velocity + change;

  // A line limits how far it can go towards it (straight away, no ramp)
  const bool onLine = LINE_SENSORS && limitByLine(now, &velocity);
  // With the ball in (and the IR maybe not seeing it) it's on the nose
  const bool ballNear = have || (ballData.seen && heldIntensity >= SONAR_BALL_INTENSITY);
  limitBySonar(&velocity, have && !ballData.seen ? Vec{0.0f, 1.0f} : ball, ballNear);

  logPath(now, have, onLine, move.phase, velocity);

  // Too little to move the robot: stopped. velocity keeps building meanwhile:
  // set back to 0 here, a fast loop (OLED off) never got past 1 at a line, as
  // one loop's acceleration is far less than that, and it froze there.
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
  const Spin spins[] = {{ball_link::SPIN_TOUCH, "touch", "touching the robot"},
                        {ball_link::SPIN_NEAR, "near", "a hand (~20 cm) away"},
                        {ball_link::SPIN_MIDDLE, "middle", "about 60 cm away"},
                        {ball_link::SPIN_FAR, "far", "about 1.2 m away"}};
  const int spinCount = sizeof(spins) / sizeof(spins[0]);
  int good = 0;
  if (calCommand(ball_link::CAL_CANCEL, 0) == CAL_NO_ANSWER) {
    calScreen("Ball calibration", "No answer from the", "sense board. Flash it", "with this version?");
    delay(3000);
  } else {
    for (int i = 0; i < spinCount; i++) {
      char title[24];
      snprintf(title, sizeof(title), "Ball cal %d/%d: %s", i + 1, spinCount, spins[i].name);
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
  line_stop_arm(LINE_SENSORS);  // off: the line flag's interrupt leaves the motors alone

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
  kicker_arm(KICKER);  // charges from here on, not while it waits on the start screen
  display.clearDisplay();  // off while running, see loop()
  display.display();
}

void loop() {
  update_gyro_sensor();
  update_ball_data();
  update_camera();
  kicker_update();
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
                  "  yellow seen=%d angle=%.0f raw=%.1f radius=%.1f pixels=%u width=%.0f"
                  "  blue seen=%d angle=%.0f raw=%.1f radius=%.1f pixels=%u width=%.0f"
                  "  frames=%lu dropped=%lu bytes=%lu rejected=%lu\n",
                  goalData.linked, goalData.fps, goalData.exposureLocked, goalData.whiteBalanceLocked,
                  y.seen, y.angle, y.rawAngle, y.radius, y.pixels, y.width,
                  b.seen, b.angle, b.rawAngle, b.radius, b.pixels, b.width,
                  goalData.received, goalData.dropped, goalData.bytes, goalData.rejected);
  }
}
