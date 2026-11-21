#!/usr/bin/env python3
"""Looks at a recording more closely than tools/calibrate.py does. For the
older ahead/side recordings (like ball_20261106_1423.jsonl) it compares
direction methods and shows raw intensity at each distance. For spins with
the gyro on (calibrate.py recordings) it shows how far off the all-16-port
direction formula is all the way round.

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


# ----- Intensity

FULL_TIME = 0.30  # matches src/sense.cpp


def intensity(r):
    """The firmware's raw intensity: mean detection time over all 16 ports,
    as a percentage of every port seeing the whole burst."""
    return 100 * sum(r["t"]) / (IR_COUNT * FULL_TIME)


def intensity_report(with_ball):
    by_distance = defaultdict(list)
    for _, cm, _, rows in with_ball:
        by_distance[cm].append(statistics.median(map(intensity, rows)))
    print("\nRAW INTENSITY: median, then lowest-highest across headings")
    for cm in sorted(by_distance, reverse=True):
        values = by_distance[cm]
        print(f"  {cm:5g} cm  {statistics.median(values):5.1f}  "
              f"({min(values):.1f}-{max(values):.1f}, {len(values)} headings)")


# ----- Spins (tools/calibrate.py): the gyro says where the ball really was

HEADING = re.compile(r" hdg=(-?[\d.]+)")
# A RAW line's t values average roughly the 55 ms before it, so the heading
# that matches them is about half a reading (they come 50 ms apart) earlier
HEADING_LAG = 0.55
SPIN_BIN_DEG = 22.5


def spin_readings(raw_lines):
    """[(parsed RAW line, gyro heading lined up with it, unwrapped)]"""
    out = []
    unwrapped = previous = None
    for line in raw_lines:
        r = parse(line)
        m = HEADING.search(line)
        if not r or not m:
            continue
        h = float(m[1])
        h_unwrapped = h if unwrapped is None else unwrapped + angle_diff(h, previous)
        aligned = h_unwrapped if unwrapped is None else h_unwrapped - HEADING_LAG * (h_unwrapped - unwrapped)
        unwrapped, previous = h_unwrapped, h
        out.append((r, aligned))
    return out


def spin_truth(readings):
    """Where the ball really was for each reading, clockwise from the front, and
    the robot's own reading: [(true, measured)]. The ball stayed put, so it moved
    round the robot by however far the gyro says the robot turned. Which way the
    gyro counts and the starting direction are fitted over the whole turn."""
    pairs = [(h, wrap(vector(r) - 90.0)) for r, h in readings if vector(r) is not None]
    if not pairs:
        return [], 0, 0
    h0 = pairs[0][0]
    best = None
    for sign in (1, -1):
        start = circular_mean([m - sign * (h - h0) for h, m in pairs])
        err = statistics.mean(abs(angle_diff(m, start + sign * (h - h0))) for h, m in pairs)
        if best is None or err < best[0]:
            best = (err, sign, start)
    _, sign, start = best
    return [(wrap(start + sign * (h - h0)), m) for h, m in pairs], sign, start


def spin_report(spins):
    print("\nSPINS: the robot's direction reading against where the gyro says the ball was")
    tables = []
    for cm, raw in spins:
        truth, sign, start = spin_truth(spin_readings(raw))
        if not truth:
            print(f"  {cm} cm spin: no readings with a heading")
            continue
        print(f"  {cm:g} spin: {len(truth)} readings, the gyro's yaw goes up turning "
              f"{'clockwise' if sign < 0 else 'anticlockwise'}, "
              f"the ball started {angle_diff(start, 0):+.0f} deg from straight ahead")
        bins = {}
        for true, measured in truth:
            bins.setdefault(round(true / SPIN_BIN_DEG) % round(360 / SPIN_BIN_DEG), []).append(angle_diff(measured, true))
        tables.append((cm, bins))
    if not tables:
        return
    print("\n  error of the reading (reading - true), mean +- spread, degrees")
    print("  " + f"{'ball at':>8}" + "".join(f"{f'{cm:g} spin':>18}" for cm, _ in tables))
    for k in range(round(360 / SPIN_BIN_DEG)):
        cells = []
        for _, bins in tables:
            errs = bins.get(k, [])
            cells.append(f"{statistics.mean(errs):+7.1f} +-{statistics.pstdev(errs):5.1f} ({len(errs):2d})" if errs else f"{'-':>18}")
        print("  " + f"{k * SPIN_BIN_DEG:7.1f}" + "".join(f"{c:>18}" for c in cells))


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
    for cm in sorted({cm for part, cm, _, _ in with_ball if part == "front"}):  # older --front recordings
        groups.append((f"front {cm}", lambda part, c, cm=cm: part == "front" and c == cm))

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
    args = parser.parse_args()

    captures = []
    spins = []
    for line in args.recording.read_text().splitlines():
        record = json.loads(line)
        if record.get("part") == "spin":
            raw = record.get("raw") or [l for l in record.get("lines", []) if l.startswith("RAW:")]
            spins.append((record["distance_cm"], raw))
            continue
        rows = [p for p in map(parse, record["raw"]) if p][-LIVE_READINGS:]
        if rows:
            captures.append((record.get("part"), record["distance_cm"],
                             record["heading_deg"], rows))
    with_ball = [c for c in captures if c[1] is not None]
    if with_ball:
        print(f"{len(with_ball)} captures with the ball, {len(captures) - len(with_ball)} without\n")
        direction_report(with_ball)
        intensity_report(with_ball)
    if spins:
        spin_report(spins)

    no_ball = [rows for _, cm, _, rows in captures if cm is None]
    if no_ball:
        rows = [r for rs in no_ball for r in rs]
        stuck = [i + 1 for i in range(IR_COUNT)
                 if statistics.mean(r["on"][i] for r in rows) > 5]
        print("\nNo ball: " + (f"ports {stuck} report the ball anyway, check them"
                               if stuck else "no port reports a ball, good"))


if __name__ == "__main__":
    main()
