#ifndef BALL_INTENSITY_H
#define BALL_INTENSITY_H
#include <ball_intensity_cal.h>
#include <math.h>
#include <stddef.h>
#include <stdint.h>

// Evens out raw intensity across directions. Each calibration spin gives, for
// every direction, the raw value the robot read at one distance, and stands
// for a fixed intensity (SPIN_TARGET). Between spins it interpolates, so the
// correction can differ near and far.
//
// The table is either built in (include/ball_intensity_cal.h, from
// tools/calibrate.py) or made on the robot (the onboard calibration, see
// calibrateBall in src/act.cpp and src/sense.cpp). Plain C++, so it can be
// tested on a laptop. Same as correct(), bin_spin() and build_table() in
// tools/calibrate.py.

namespace ball_intensity {

constexpr int BINS = 32;  // directions, the first centred on straight ahead
constexpr int MAX_LEVELS = 4;  // spins: far, middle, near, touching
constexpr int MAX_EMPTY_BINS = 8;  // filled in from their neighbours; more and the spin is no good
// What each spin reads once evened out, farthest first (ball_link's SPIN_FAR,
// SPIN_MIDDLE, SPIN_NEAR, SPIN_TOUCH). Fixed, at the scale src/act.cpp's orbit
// is set for, so ORBIT_INTENSITY means the same after every calibration.
// Touching (the ball pressed against the robot) is 60: a round number well
// above near, picked before any touching spin had been recorded (2026-11-22).
// Without that spin, readings above near go up one for one with the raw
// intensity, which isn't evened out across directions.
constexpr float SPIN_TARGET[MAX_LEVELS] = {7.3f, 11.5f, 34.0f, 60.0f};
static_assert(INTENSITY_BINS == BINS, "ball_intensity_cal.h has another number of directions");
static_assert(INTENSITY_LEVELS <= MAX_LEVELS, "ball_intensity_cal.h has too many spins");

struct Table {
  int32_t levels;                // spins in it, farthest first
  float target[MAX_LEVELS];      // what each reads once evened out
  float raw[BINS][MAX_LEVELS];   // the raw intensity in each direction for each
};

// The table built into this firmware
inline Table builtIn() {
  Table table = {};
  table.levels = INTENSITY_LEVELS;
  for (int k = 0; k < INTENSITY_LEVELS; k++) {
    table.target[k] = INTENSITY_TARGET[k];
    for (int b = 0; b < BINS; b++) table.raw[b][k] = INTENSITY_RAW[b][k];
  }
  return table;
}

inline float correctBin(const Table& table, int bin, float raw) {
  const float* points = table.raw[bin];
  const float* target = table.target;
  if (raw <= points[0]) return points[0] > 0.0f ? raw * target[0] / points[0] : raw;
  // A spin no brighter here than the one before it (buildTable gave them the
  // same value) isn't a level of its own: counting it made the intensity jump
  // from one spin's target to the next at that value
  int below = 0;  // the level under raw
  for (int k = 1; k < table.levels; k++) {
    if (points[k] <= points[below]) continue;
    if (raw < points[k]) {
      return target[below] + (target[k] - target[below]) * (raw - points[below]) / (points[k] - points[below]);
    }
    below = k;
  }
  return target[below] + raw - points[below];
}

// angleDegrees: ball direction, counter-clockwise from the front
inline float correct(const Table& table, float raw, float angleDegrees) {
  float degrees = fmodf(angleDegrees, 360.0f);
  if (degrees < 0.0f) degrees += 360.0f;
  const float pos = degrees / (360.0f / BINS);
  const int bin = static_cast<int>(pos) % BINS;
  const float f = pos - static_cast<int>(pos);
  return (1.0f - f) * correctBin(table, bin, raw) + f * correctBin(table, (bin + 1) % BINS, raw);
}

// Median, sorting values in place. Of an even count, the mean of the middle two
inline float median(float* values, int count) {
  for (int i = 1; i < count; i++) {
    const float v = values[i];
    int j = i;
    for (; j > 0 && values[j - 1] > v; j--) values[j] = values[j - 1];
    values[j] = v;
  }
  return count % 2 ? values[count / 2] : 0.5f * (values[count / 2 - 1] + values[count / 2]);
}

// One spin's readings (direction, raw intensity) -> the median raw intensity
// in each direction, gaps filled from neighbours and lightly smoothed. False
// if too much of the turn is missing. scratch: room for count floats.
inline bool binSpin(const float* directions, const float* raws, int count, float* scratch, float out[BINS]) {
  const float width = 360.0f / BINS;
  float values[BINS];
  bool known[BINS];
  int knownCount = 0, first = -1, last = -1;
  for (int b = 0; b < BINS; b++) {
    int n = 0;
    for (int i = 0; i < count; i++) {
      int bin = static_cast<int>(rintf(directions[i] / width)) % BINS;  // rintf: halves to even, as Python's round
      if (bin < 0) bin += BINS;
      if (bin == b) scratch[n++] = raws[i];
    }
    known[b] = n > 0;
    if (!known[b]) continue;
    values[b] = median(scratch, n);
    knownCount++;
    if (first < 0) first = b;
    last = b;
  }
  if (BINS - knownCount > MAX_EMPTY_BINS) return false;

  float filled[BINS];
  for (int i = 0; i < BINS; i++) {
    if (known[i]) {
      filled[i] = values[i];
      continue;
    }
    int before = last - BINS, after = first + BINS;  // round the other way if none on this side
    for (int k = i - 1; k >= 0; k--) {
      if (known[k]) {
        before = k;
        break;
      }
    }
    for (int k = i + 1; k < BINS; k++) {
      if (known[k]) {
        after = k;
        break;
      }
    }
    const float f = static_cast<float>(i - before) / (after - before);
    filled[i] = (1.0f - f) * values[(before + BINS) % BINS] + f * values[after % BINS];
  }
  for (int i = 0; i < BINS; i++) {
    out[i] = (filled[(i + BINS - 1) % BINS] + 2.0f * filled[i] + filled[(i + 1) % BINS]) / 4.0f;
  }
  return true;
}

// The closest non-decreasing sequence, so brighter always maps to brighter
inline void pav(float* values, int count) {
  float mean[MAX_LEVELS];
  int size[MAX_LEVELS], blocks = 0;
  for (int i = 0; i < count; i++) {
    mean[blocks] = values[i];
    size[blocks++] = 1;
    while (blocks > 1 && mean[blocks - 2] > mean[blocks - 1]) {
      const int n = size[blocks - 2] + size[blocks - 1];
      mean[blocks - 2] = (mean[blocks - 2] * size[blocks - 2] + mean[blocks - 1] * size[blocks - 1]) / n;
      size[blocks - 2] = n;
      blocks--;
    }
  }
  for (int b = 0, i = 0; b < blocks; b++) {
    for (int j = 0; j < size[b]; j++) values[i++] = mean[b];
  }
}

// The table from count spins' binned values: spins[k] says which spin
// binned[k] is (SPIN_FAR...), farthest first
inline Table buildTable(const float binned[][BINS], const uint8_t* spins, int count) {
  Table table = {};
  table.levels = count;
  for (int k = 0; k < count; k++) table.target[k] = SPIN_TARGET[spins[k]];
  for (int b = 0; b < BINS; b++) {
    float column[MAX_LEVELS];
    for (int k = 0; k < count; k++) column[k] = binned[k][b];
    pav(column, count);
    for (int k = 0; k < count; k++) table.raw[b][k] = column[k];
  }
  return table;
}

// FNV-1a, to tell one table (or saved copy) from another
inline uint32_t checksum(const void* data, size_t size) {
  uint32_t hash = 2166136261u;
  const uint8_t* bytes = static_cast<const uint8_t*>(data);
  for (size_t i = 0; i < size; i++) hash = (hash ^ bytes[i]) * 16777619u;
  return hash;
}

}  // namespace ball_intensity

#endif
