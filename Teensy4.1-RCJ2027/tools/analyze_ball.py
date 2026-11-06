#!/usr/bin/env python3
"""Replays a tools/record_ball.py recording through each direction method and
reports how far off each one is, plus how each distance signal behaves.

    ~/.platformio/penv/bin/python tools/analyze_ball.py tools/recordings/<file>.jsonl
"""
import argparse
import json
import math
import re
import statistics
from collections import defaultdict
from pathlib import Path

IR_COUNT = 16
ON_RATE = 50  # percent of recent windows a port must see the ball to count as on
ARC_LIMIT_DEG = 11.25  # half a sensor spacing
ARC_K_VALUES = [0.0, 0.3]

# Where each port points, anticlockwise from port 1. Ports 4, 5 and 6 all
# point straight forward. The vector and original methods assume even spacing,
# as the firmware does.
EVEN_ANGLES = [i * 360.0 / IR_COUNT for i in range(IR_COUNT)]
REAL_ANGLES = EVEN_ANGLES[:3] + [90.0, 90.0, 90.0] + EVEN_ANGLES[6:]

RAW = re.compile(r"RAW: s=(\d+) c=([\d,]+) on=([\d,]+) t=([\d,]+)")
# Only the last readings of each capture are used. Older recordings also
# contain readings that queued up while the robot was being moved.
LIVE_READINGS = 45


def parse(line):
    match = RAW.match(line)
    if not match:
        return None
    ints = lambda text: [int(v) for v in text.split(",")]
    return {"s": int(match[1]), "c": ints(match[2]), "on": ints(match[3]),
            "t": [v / 1000 for v in ints(match[4])]}


def wrap(deg):
    return deg % 360.0


def angle_diff(a, b):
    return (a - b + 180.0) % 360.0 - 180.0


def circular_mean(angles):
    x = sum(math.cos(math.radians(a)) for a in angles)
    y = sum(math.sin(math.radians(a)) for a in angles)
    return wrap(math.degrees(math.atan2(y, x)))


def circular_spread(angles):
    mean = circular_mean(angles)
    return math.sqrt(statistics.mean(angle_diff(a, mean) ** 2 for a in angles))


# ----- Direction methods. Each takes one parsed RAW line, returns degrees or None.

def original(r):
    """The direction code from before this work, on the latest window only."""
    c = r["c"]
    x = y = total = 0.0
    for group in (0, 1):
        ports = range(group, IR_COUNT, 2)
        values = sorted(c[i] for i in ports)
        baseline = max((values[3] + values[4]) / 2, 0)
        peak = max(max(0, c[i] - baseline) for i in ports)
        if peak <= 0:
            continue
        gx = gy = strength_sum = 0.0
        for i in ports:
            strength = (max(0, c[i] - baseline) / peak) ** 2
            gx += strength * math.cos(math.radians(EVEN_ANGLES[i]))
            gy += strength * math.sin(math.radians(EVEN_ANGLES[i]))
            strength_sum += strength
        if strength_sum > 0:
            concentration = math.hypot(gx, gy) / strength_sum
            x += gx * concentration
            y += gy * concentration
            total += strength_sum * concentration
    if total <= 0:
        return None
    return wrap(math.degrees(math.atan2(y, x)))


def vector(r):
    """The current firmware: detection-time-weighted sum of ports that are on."""
    x = y = 0.0
    for i in range(IR_COUNT):
        if r["on"][i] > 0:
            x += r["t"][i] * math.cos(math.radians(EVEN_ANGLES[i]))
            y += r["t"][i] * math.sin(math.radians(EVEN_ANGLES[i]))
    if x == 0 and y == 0:
        return None
    return wrap(math.degrees(math.atan2(y, x)))


GROUPS = [list(range(0, IR_COUNT, 2)), list(range(1, IR_COUNT, 2))]
ALL_PORTS = list(range(IR_COUNT))


def find_arc(r, ports):
    """Longest run of on ports around the ring, allowing a 1-port gap.
    Returns (ports in ring order, width in ports), or None if nothing is on."""
    on = [r["on"][i] >= ON_RATE for i in ports]
    count = len(ports)
    if not any(on):
        return None
    if all(on):
        return ports, count

    best = None
    for start in range(count):
        if not on[start] or on[(start - 1) % count]:
            continue  # a run starts at an on port with an off port before it
        run = [start]
        step = 1
        while step < count:
            if on[(start + step) % count]:
                run.append((start + step) % count)
                step += 1
            elif step + 1 < count and on[(start + step + 1) % count]:
                step += 1  # skip a single gap
            else:
                break
        score = (len(run), sum(r["t"][ports[k]] for k in run))
        if best is None or score > best[0]:
            best = (score, run)
    run = best[1]
    width = (run[-1] - run[0]) % count + 1
    return [ports[k] for k in run], width


def arc_direction(r, ports, k):
    # Unwrap angles in ring order so the run never jumps across 0/360
    angles = []
    for i in ports:
        a = REAL_ANGLES[i]
        while angles and a < angles[-1]:
            a += 360.0
        angles.append(a)
    mid = (angles[0] + angles[-1]) / 2
    weights = [r["t"][i] for i in ports]
    if sum(weights) > 0:
        weighted = sum(w * a for w, a in zip(weights, angles)) / sum(weights)
        mid += max(-ARC_LIMIT_DEG, min(ARC_LIMIT_DEG, k * (weighted - mid)))
    return wrap(mid)


def group_arcs(r):
    """Arcs from each frequency group that are not on all the way round,
    since a full ring gives no direction."""
    arcs = []
    for ports in GROUPS:
        found = find_arc(r, ports)
        if found and found[1] < len(ports):
            arcs.append(found)
    return arcs


def arc_narrow(r, k):
    """Centre of the narrower group arc, nudged by detection time."""
    arcs = group_arcs(r)
    if not arcs:
        return None
    return arc_direction(r, min(arcs, key=lambda a: a[1])[0], k)


def arc_both(r, k):
    """Average of both group arc centres."""
    arcs = group_arcs(r)
    if not arcs:
        return None
    return circular_mean([arc_direction(r, a[0], k) for a in arcs])


def arc_all(r, k):
    """One arc across all 16 ports."""
    found = find_arc(r, ALL_PORTS)
    if not found or found[1] == IR_COUNT:
        return None
    return arc_direction(r, found[0], k)


def methods():
    found = {"original": original, "vector": vector}
    for name, method in (("narrow", arc_narrow), ("both", arc_both), ("all16", arc_all)):
        for k in ARC_K_VALUES:
            found[f"{name} k={k}"] = lambda r, k=k, m=method: m(r, k)
    return found


# ----- Distance from detection time
#
# A port that sees the ball directly stays on for longer the closer it is.
# The 40 kHz ports ignore reflections, so their longest detection time gives
# distance from about 120 cm in, until they max out. Closer than that, two
# cues each rise only when the ball really is close: the longest 38 kHz
# detection time, and more 40 kHz ports seeing the ball. The closer of the two
# wins, since each one fails at some headings by staying at its far value.

TIME_STEP = 0.005  # table points closer than this in detection time are merged
COUNT40_STEP = 0.3  # same, for the number of 40 kHz ports on
COUNT_STEP = 0.02  # matches MIN_SIGNAL_STEP in tools/calibrate_ball.py
HEADER = Path(__file__).resolve().parent.parent / "include" / "ball_distance.h"


def time40(r):
    """Longest detection time of a 40 kHz port that is on, or None if none are."""
    times = [r["t"][i] for i in GROUPS[1] if r["on"][i] >= ON_RATE]
    return max(times) if times else None


def time38(r):
    return max(r["t"][i] for i in GROUPS[0])


def count40(r):
    """Number of 40 kHz ports seeing the ball, counting flicker partly."""
    return sum(r["on"][i] for i in GROUPS[1]) / 100


def rising_table(samples, key, step):
    """samples: {distance: [readings]}. Median value per distance, farthest
    first, keeping only distances where it rises as the ball gets closer."""
    table = []
    for d in sorted(samples, reverse=True):
        values = [v for v in map(key, samples[d]) if v is not None]
        if not values:
            continue
        value = statistics.median(values)
        if not table or value >= table[-1][0] + step:
            table.append((value, d))
    return table


def lookup(value, table):
    """Straight lines between table points, clamped at both ends. Same as
    lookupDistance in src/sense.cpp."""
    if value <= table[0][0]:
        return table[0][1]
    for (v0, d0), (v1, d1) in zip(table, table[1:]):
        if value < v1:
            return d0 + (d1 - d0) * (value - v0) / (v1 - v0)
    return table[-1][1]


def build_time_tables(samples):
    t40 = rising_table(samples, time40, TIME_STEP)
    if not t40:
        return None
    close = {d: rows for d, rows in samples.items() if d <= t40[-1][1]}
    return (t40, rising_table(close, time38, TIME_STEP),
            rising_table(close, count40, COUNT40_STEP))


def time_distance(r, tables):
    """Distance in cm, or None when no 40 kHz port sees the ball (far away)."""
    t40, t38, c40 = tables
    value = time40(r)
    if value is None:
        return None
    if value < t40[-1][0]:
        return lookup(value, t40)
    close = [lookup(f(r), t) for f, t in ((time38, t38), (count40, c40)) if t]
    return min(close) if close else t40[-1][1]


def count_signal(r):
    """The old firmware's distance signal: fraction of ports on."""
    return sum(r["on"]) / 100 / IR_COUNT


def held_out_report(samples):
    """Leaves out each inner distance in turn, builds from the rest, and
    estimates the one left out: the real accuracy between recorded marks."""
    distances = sorted(samples)
    if len(distances) < 3:
        print("Needs at least 3 distances ahead")
        return

    print("\nAhead: error when that distance was left out (median / jitter), cm")
    print(f"{'actual':>8}  {'count table':>16}  {'detection time':>16}")
    errors = {"count": [], "time": []}
    for held in distances[1:-1]:
        others = {d: samples[d] for d in distances if d != held}
        count = rising_table(others, count_signal, COUNT_STEP)
        tables = build_time_tables(others)
        cells = []
        for name, estimate in (
                ("count", lambda r: lookup(count_signal(r), count) if len(count) > 1 else None),
                ("time", lambda r: time_distance(r, tables) if tables else None)):
            values = [e for e in map(estimate, samples[held]) if e is not None]
            if not values:
                cells.append(f"{'-':>16}")
                continue
            error = statistics.median(values) - held
            errors[name].append(abs(error))
            cells.append(f"{error:+7.0f} / {statistics.pstdev(values):5.0f}  ")
        print(f"{held:>8}  " + "  ".join(cells))
    if errors["count"] and errors["time"]:
        print(f"{'mean':>8}  {statistics.mean(errors['count']):>7.0f}{'':>11}"
              f"{statistics.mean(errors['time']):>7.0f}")


def side_report(tables, side_captures):
    print("\nAround the robot, using the tables from the ahead captures, cm")
    print(f"{'actual':>8}  {'heading':>8}  {'estimate':>9}")
    for cm, heading, rows in side_captures:
        values = [time_distance(r, tables) for r in rows]
        known = [v for v in values if v is not None]
        estimate = f"{statistics.median(known):.0f}" if len(known) >= len(values) / 2 else "far"
        print(f"{cm:>8}  {heading:>8g}  {estimate:>9}")


def write_header(path, tables):
    t40, t38, c40 = tables

    def rows(table):
        # An empty table still needs one entry to compile; its count stays 0
        return "".join(f"    {{{v:.4f}f, {d:.1f}f}},\n" for v, d in table) or "    {0.0f, 0.0f},\n"

    path.write_text(
        "// Generated by tools/analyze_ball.py --write-header, rerun it instead of editing.\n"
        "#ifndef BALL_DISTANCE_H\n#define BALL_DISTANCE_H\n#include <stdint.h>\n\n"
        "struct TimePoint {\n  float time;\n  float distanceCm;\n};\n\n"
        "// Longest 40 kHz detection time -> distance, farthest first\n"
        f"constexpr uint8_t TIME40_COUNT = {len(t40)};\n"
        f"constexpr TimePoint TIME40[] = {{\n{rows(t40)}}};\n\n"
        "// Once the 40 kHz ports max out: longest 38 kHz detection time -> distance\n"
        f"constexpr uint8_t TIME38_COUNT = {len(t38)};\n"
        f"constexpr TimePoint TIME38[] = {{\n{rows(t38)}}};\n\n"
        "// ...and number of 40 kHz ports on -> distance. The closer answer wins.\n"
        f"constexpr uint8_t COUNT40_COUNT = {len(c40)};\n"
        f"constexpr TimePoint COUNT40[] = {{\n{rows(c40)}}};\n"
        "\n#endif\n")


# ----- Report

def fit_mapping(captures):
    """Finds the sign and offset that best map robot heading to reported
    direction, since port numbering direction and zero are not known for sure."""
    best = None
    for sign in (1, -1):
        for offset in range(360):
            errors = [abs(angle_diff(est, sign * heading + offset))
                      for heading, est in captures]
            score = statistics.mean(errors)
            if best is None or score < best[0]:
                best = (score, sign, offset)
    return best


def direction_report(with_ball):
    """Prints each method's error and jitter. Returns the best method."""
    groups = [("ahead", lambda part, cm: part == "ahead")]
    for cm in sorted({cm for part, cm, _, _ in with_ball if part == "side"}):
        groups.append((f"side {cm} cm", lambda part, c, cm=cm: part == "side" and c == cm))

    print("DIRECTION: mean error / mean jitter in degrees (lower is better)")
    print("Jitter is how much single readings move with everything still.\n")
    print(f"{'method':<14}{'fit':>12}" + "".join(f"{g:>16}" for g, _ in groups) + f"{'all':>10}")
    best = None
    for name, method in methods().items():
        per_capture = []
        for part, cm, heading, rows in with_ball:
            estimates = [e for e in map(method, rows) if e is not None]
            if len(estimates) >= len(rows) / 2:
                per_capture.append((part, cm, heading, circular_mean(estimates),
                                    circular_spread(estimates)))
        if not per_capture:
            print(f"{name:<14}  no direction")
            continue
        _, sign, offset = fit_mapping([(h, e) for _, _, h, e, _ in per_capture])
        cells = []
        all_errors = []
        for _, belongs in groups:
            here = [(abs(angle_diff(e, sign * h + offset)), s)
                    for part, cm, h, e, s in per_capture if belongs(part, cm)]
            all_errors += [err for err, _ in here]
            if here:
                cells.append(f"{statistics.mean(e for e, _ in here):5.1f} /{statistics.mean(s for _, s in here):5.1f}")
            else:
                cells.append("-")
        missing = len(with_ball) - len(per_capture)
        score = statistics.mean(all_errors) + 10 * missing
        if best is None or score < best[0]:
            best = (score, name, method)
        fit = f"{'+' if sign > 0 else '-'}h{offset:+d}"
        print(f"{name:<14}{fit:>12}" + "".join(f"{c:>16}" for c in cells)
              + f"{statistics.mean(all_errors):>10.1f}" + (f"  ({missing} lost)" if missing else ""))
    print("\nfit: reported direction = (+/-)heading + offset. All methods should agree on it.")
    print(f"Best: {best[1]}")
    return best[2]


def main():
    parser = argparse.ArgumentParser(description="Compare ball sensing methods")
    parser.add_argument("recording", type=Path)
    parser.add_argument("--write-header", action="store_true",
                        help="write include/ball_distance.h from the ahead captures")
    args = parser.parse_args()

    captures = []
    for line in args.recording.read_text().splitlines():
        record = json.loads(line)
        rows = [p for p in map(parse, record["raw"]) if p][-LIVE_READINGS:]
        if rows:
            captures.append((record.get("part"), record["distance_cm"],
                             record["heading_deg"], rows))
    with_ball = [c for c in captures if c[1] is not None]
    print(f"{len(with_ball)} captures with the ball, {len(captures) - len(with_ball)} without\n")

    direction_report(with_ball)

    ahead = defaultdict(list)
    for part, cm, _, rows in with_ball:
        if part == "ahead":
            ahead[cm].extend(rows)
    print("\nDISTANCE")
    held_out_report(ahead)
    tables = build_time_tables(ahead) if ahead else None
    if tables:
        side_report(tables, [(cm, h, rows) for part, cm, h, rows in with_ball if part == "side"])
        print(f"\nTables from all ahead captures:\n  40 kHz time: {tables[0]}"
              f"\n  38 kHz time: {tables[1]}\n  40 kHz count: {tables[2]}")
        if args.write_header:
            write_header(HEADER, tables)
            print(f"Wrote {HEADER}")

    no_ball = [rows for _, cm, _, rows in captures if cm is None]
    if no_ball:
        rows = [r for rs in no_ball for r in rs]
        stuck = [i + 1 for i in range(IR_COUNT)
                 if statistics.mean(r["on"][i] for r in rows) > 5]
        print("\nNo ball: " + (f"ports {stuck} report the ball anyway, check them"
                               if stuck else "no port reports a ball, good"))


if __name__ == "__main__":
    main()
