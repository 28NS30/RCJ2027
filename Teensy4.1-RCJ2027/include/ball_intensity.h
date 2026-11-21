#ifndef BALL_INTENSITY_H
#define BALL_INTENSITY_H
#include <ball_intensity_cal.h>
#include <math.h>

// Evens out raw intensity across directions with the table from
// tools/calibrate.py. Each spin there gives, for every direction,
// the raw value the robot read at one distance and the value it should
// read (that spin's average over all directions). Between spins it
// interpolates, so the correction can differ near and far. Same as
// correct() in tools/calibrate.py.

namespace ball_intensity {

inline float correctBin(int bin, float raw) {
  const float* points = INTENSITY_RAW[bin];
  if (raw <= points[0]) return points[0] > 0.0f ? raw * INTENSITY_TARGET[0] / points[0] : raw;
  for (int k = 1; k < INTENSITY_LEVELS; k++) {
    if (raw < points[k]) {  // so points[k] > points[k - 1]
      return INTENSITY_TARGET[k - 1] + (INTENSITY_TARGET[k] - INTENSITY_TARGET[k - 1]) *
                                           (raw - points[k - 1]) / (points[k] - points[k - 1]);
    }
  }
  return INTENSITY_TARGET[INTENSITY_LEVELS - 1] + raw - points[INTENSITY_LEVELS - 1];
}

// angleDegrees: ball direction, counter-clockwise from the front
inline float correct(float raw, float angleDegrees) {
  float degrees = fmodf(angleDegrees, 360.0f);
  if (degrees < 0.0f) degrees += 360.0f;
  const float pos = degrees / (360.0f / INTENSITY_BINS);
  const int bin = static_cast<int>(pos) % INTENSITY_BINS;
  const float f = pos - static_cast<int>(pos);
  return (1.0f - f) * correctBin(bin, raw) + f * correctBin((bin + 1) % INTENSITY_BINS, raw);
}

}  // namespace ball_intensity

#endif
