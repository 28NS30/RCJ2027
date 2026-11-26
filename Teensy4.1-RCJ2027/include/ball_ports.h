#ifndef BALL_PORTS_H
#define BALL_PORTS_H
#include <stdint.h>

// The 2026-11 board's 20 IR ports, port N = out N on the board (index N - 1),
// as in upstream's src/ir_sensing.cpp. Edited by hand. tools/calibrate.py
// takes the receivers from here for sense.cpp's fitted table
// (include/ball_ports_cal.h) and starts its angles from here.
//
// Degrees: which way each port points, counter-clockwise from straight ahead
// (upstream counts from the right, 90 = front: these are theirs minus 90).
// Kind: the receiver on the port, off or not.
//       40 = 40 kHz, narrow beam: these give the direction.
//       38 = 38 kHz, sees all round: used only when no 40 kHz port sees the ball.
// Off: 1 = left out of the direction. Still counted for "far" (no 40 kHz
// receiver sees the ball), as it still sees the ball.
// Off now: none. 6 and 8 (both 40 kHz, either side of the middle front port
// 7) were off with the pink cover, where close in all the front ports read
// full and with them on a near ball read about straight ahead from 40 deg
// right to 40 deg left. Behind the black cover they're the only 40 kHz ports
// that see a ball dead ahead: off, it read 15-25 deg right, then flipped to
// about 24 deg left just past 10 deg left, so the robot zig-zagged in.
constexpr float IR_PORT_DEGREES[20] = {
    270, 270, 315, 315, 330, 355,   0,   5,  30,  45,  // ports 1-10
     45,  90,  90, 135, 140, 170, 180, 190, 220, 225,  // ports 11-20
};
// 1/2 and 12/13 (the pairs facing right and left) are the other way round
// from upstream's table since 2026-11-25: that day's spin shows 1 and 13
// seeing the ball from all round (38 kHz) and 2 and 12 only when it's on
// their side (40 kHz). On 2026-11-21 it was 1 and 13 that were narrow. With
// the old kinds a ball to one side read as on the other past a hand or two
// away, and the two always-on ports put a floor of 17 under the raw intensity.
constexpr uint8_t IR_PORT_KIND[20] = {
    38, 40, 38, 40, 40, 40, 38, 40, 40, 40,  // ports 1-10
    38, 40, 38, 38, 40, 40, 38, 40, 40, 38,  // ports 11-20
};
constexpr uint8_t IR_PORT_OFF[20] = {
     0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  // ports 1-10
     0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  // ports 11-20
};

#endif
