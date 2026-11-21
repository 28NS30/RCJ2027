#ifndef BALL_PORTS_H
#define BALL_PORTS_H
#include <stdint.h>

// The 2026-11 board's 20 IR ports, port N = out N on the board (index N - 1),
// as in upstream's src/ir_sensing.cpp. Edited by hand. src/sense_simple.cpp
// uses it as it is. tools/calibrate.py takes the receivers from here for
// sense.cpp's fitted table (include/ball_ports_cal.h), and starts its angles
// from here, so the receivers are never worked out from a calibration run.
//
// Degrees: which way each port points, counter-clockwise from straight ahead
// (upstream counts from the right, 90 = front: these are theirs minus 90).
// Kind: 40 = 40 kHz, narrow beam: these give the direction.
//       38 = 38 kHz, sees all round: used only when no 40 kHz port sees the ball.
//       0  = off.
// Off now: 6 and 8 (both 40 kHz), either side of the middle front port 7.
// Close in, all the front ports read full, and with these two on as well a
// near ball read about straight ahead from 40 deg right to 40 deg left.
constexpr float IR_PORT_DEGREES[20] = {
    270, 270, 315, 315, 330, 355,   0,   5,  30,  45,  // ports 1-10
     45,  90,  90, 135, 140, 170, 180, 190, 220, 225,  // ports 11-20
};
constexpr uint8_t IR_PORT_KIND[20] = {
    40, 38, 38, 40, 40,  0, 38,  0, 40, 40,  // ports 1-10
    38, 38, 40, 38, 40, 40, 38, 40, 40, 38,  // ports 11-20
};

#endif
