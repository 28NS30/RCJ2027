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


# ----- Distance by pattern matching

PATTERN_REACH_DEG = 67.5  # ports this close to the ball's direction form the pattern
SPREAD_FLOOR = 0.03  # stops a perfectly steady feature from dominating
GRID_STEPS = 10  # estimates tried between each pair of recorded distances
COUNT_STEP = 0.02  # matches MIN_SIGNAL_STEP in tools/calibrate_ball.py


def count_signal(r):
    """The current firmware's distance signal: fraction of ports on."""
    return sum(r["on"]) / 100 / IR_COUNT


def features(r, direction):
    """Per frequency group, from its ports near the ball's direction: the
    strongest on-rate, the mean on-rate and the longest detection time."""
    values = []
    for ports in GROUPS:
        near = [i for i in ports
                if abs(angle_diff(REAL_ANGLES[i], direction)) <= PATTERN_REACH_DEG]
        if not near:
            values += [0.0, 0.0, 0.0]
            continue
        on = [r["on"][i] / 100 for i in near]
        values += [max(on), statistics.mean(on), max(r["t"][i] for i in near)]
    return values


def build_templates(samples):
    """samples: {distance: [feature lists]} -> {distance: (means, spreads)}"""
    templates = {}
    for d, rows in samples.items():
        columns = list(zip(*rows))
        templates[d] = ([statistics.mean(c) for c in columns],
                        [max(SPREAD_FLOOR, statistics.pstdev(c)) for c in columns])
    return templates


def match_distance(values, templates):
    """Tries distances between the recorded ones (in log distance) and returns
    the best one and its mismatch per feature."""
    best = None
    ds = sorted(templates)
    for near_d, far_d in zip(ds, ds[1:]):
        (m0, s0), (m1, s1) = templates[near_d], templates[far_d]
        for step in range(GRID_STEPS + 1):
            f = step / GRID_STEPS
            d = math.exp(math.log(near_d) + f * (math.log(far_d) - math.log(near_d)))
            cost = sum(((x - (a + f * (b - a))) / (sa + f * (sb - sa))) ** 2
                       for x, a, b, sa, sb in zip(values, m0, m1, s0, s1))
            if best is None or cost < best[1]:
                best = (d, cost)
    return best[0], best[1] / len(values)


def count_table(samples):
    """The current method: mean count signal per distance, keeping only
    distances where it rises as the ball gets closer."""
    table = []
    last = None
    for d in sorted(samples, reverse=True):
        signal = statistics.mean(samples[d])
        if last is None or signal >= last + COUNT_STEP:
            table.append((signal, d))
            last = signal
    return table


def count_distance(signal, table):
    """Same as signalToDistance in src/sense.cpp."""
    if len(table) < 2:
        return None
    if signal <= table[0][0]:
        return table[0][1]
    for (s0, d0), (s1, d1) in zip(table, table[1:]):
        if signal < s1:
            return d0 + (d1 - d0) * (signal - s0) / (s1 - s0)
    return table[-1][1]


def held_out_report(name, part_captures, direction_method):
    """Leaves out each inner distance in turn, builds from the rest, and
    estimates the one left out: the real accuracy between recorded marks."""
    by_distance = defaultdict(list)
    for cm, _, rows in part_captures:
        by_distance[cm].append(rows)
    distances = sorted(by_distance)
    if len(distances) < 3:
        print(f"{name}: needs at least 3 distances")
        return

    def feature_rows(cm):
        out = []
        for rows in by_distance[cm]:
            for r in rows:
                direction = direction_method(r)
                if direction is not None:
                    out.append(features(r, direction))
        return out

    feature_cache = {cm: feature_rows(cm) for cm in distances}
    count_cache = {cm: [count_signal(r) for rows in by_distance[cm] for r in rows]
                   for cm in distances}

    print(f"\n{name}: error when that distance was left out (median, then jitter), cm")
    print(f"{'actual':>8}  {'count table':>18}  {'pattern match':>18}  {'match quality':>14}")
    count_errors, match_errors = [], []
    for held in distances[1:-1]:
        others = [d for d in distances if d != held]
        table = count_table({d: count_cache[d] for d in others})
        counts = [e for e in (count_distance(s, table) for s in count_cache[held]) if e is not None]
        templates = build_templates({d: feature_cache[d] for d in others})
        matches = [match_distance(v, templates) for v in feature_cache[held]]

        def cell(estimates, errors):
            if not estimates:
                return f"{'-':>18}"
            error = statistics.median(estimates) - held
            errors.append(abs(error))
            jitter = statistics.pstdev(estimates)
            return f"{error:+8.0f} / {jitter:6.0f}  "

        quality = statistics.median(q for _, q in matches) if matches else float("nan")
        print(f"{held:>8}  {cell(counts, count_errors)}  "
              f"{cell([d for d, _ in matches], match_errors)}  {quality:>14.2f}")
    if count_errors and match_errors:
        print(f"{'mean':>8}  {statistics.mean(count_errors):>8.0f}{'':>10}  "
              f"{statistics.mean(match_errors):>8.0f}")
    print("Match quality: average mismatch per feature, in units of its normal spread.")
    print("About 1 or below is a good match; much higher means the pattern looks unlike")
    print("any recorded one.")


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

    direction_method = direction_report(with_ball)

    print("\nDISTANCE (direction from the best method above)")
    held_out_report("Ahead", [(cm, h, rows) for part, cm, h, rows in with_ball
                              if part == "ahead"], direction_method)
    held_out_report("Side", [(cm, h, rows) for part, cm, h, rows in with_ball
                             if part == "side"], direction_method)

    no_ball = [rows for _, cm, _, rows in captures if cm is None]
    if no_ball:
        rows = [r for rs in no_ball for r in rs]
        stuck = [i + 1 for i in range(IR_COUNT)
                 if statistics.mean(r["on"][i] for r in rows) > 5]
        print("\nNo ball: " + (f"ports {stuck} report the ball anyway, check them"
                               if stuck else "no port reports a ball, good"))


if __name__ == "__main__":
    main()
