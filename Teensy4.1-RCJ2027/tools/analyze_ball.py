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


# ----- Distance signals

def count_signal(r):
    return sum(r["on"]) / 100 / IR_COUNT


def arc_width_signal(r):
    return sum((find_arc(r, ports) or ((), 0))[1] for ports in GROUPS)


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


def main():
    parser = argparse.ArgumentParser(description="Compare ball sensing methods")
    parser.add_argument("recording", type=Path)
    args = parser.parse_args()

    captures = []
    for line in args.recording.read_text().splitlines():
        record = json.loads(line)
        rows = [p for p in map(parse, record["raw"]) if p]
        if rows:
            captures.append((record["distance_cm"], record["heading_deg"], rows))
    with_ball = [c for c in captures if c[0] is not None]
    distances = sorted({c[0] for c in with_ball})
    print(f"{len(with_ball)} captures with the ball, {len(captures) - len(with_ball)} without\n")

    print("DIRECTION: mean error / mean jitter in degrees (lower is better)")
    print("Jitter is how much single readings move with everything still.\n")
    header = f"{'method':<14}{'fit':>12}" + "".join(f"{d:>13} cm" for d in distances) + f"{'all':>14}"
    print(header)
    for name, method in methods().items():
        per_capture = []
        for cm, heading, rows in with_ball:
            estimates = [e for e in map(method, rows) if e is not None]
            if len(estimates) >= len(rows) / 2:
                per_capture.append((cm, heading, circular_mean(estimates),
                                    circular_spread(estimates)))
        if not per_capture:
            print(f"{name:<14}  no direction")
            continue
        _, sign, offset = fit_mapping([(h, e) for _, h, e, _ in per_capture])
        cells = []
        all_errors = []
        for d in distances:
            here = [(abs(angle_diff(e, sign * h + offset)), s)
                    for cm, h, e, s in per_capture if cm == d]
            all_errors += [err for err, _ in here]
            if here:
                cells.append(f"{statistics.mean(e for e, _ in here):6.1f} /{statistics.mean(s for _, s in here):5.1f}")
            else:
                cells.append(f"{'-':>12}")
        missing = len(with_ball) - len(per_capture)
        fit = f"{'+' if sign > 0 else '-'}h{offset:+d}"
        print(f"{name:<14}{fit:>12}" + "".join(f"{c:>16}" for c in cells)
              + f"{statistics.mean(all_errors):>13.1f}" + (f"  ({missing} lost)" if missing else ""))
    print("\nfit: reported direction = (+/-)heading + offset. All methods should agree on it.")

    print("\nDISTANCE SIGNALS: mean, and range across headings (narrow range = works at any heading)\n")
    print(f"{'cm':>5}  {'count ahead':>12}  {'count all headings':>20}  {'arc width ahead':>16}  {'arc width all':>15}")
    for d in distances:
        here = [(h, rows) for cm, h, rows in with_ball if cm == d]
        counts = {h: statistics.mean(map(count_signal, rows)) for h, rows in here}
        widths = {h: statistics.mean(map(arc_width_signal, rows)) for h, rows in here}
        ahead_count = f"{counts[0]:.3f}" if 0 in counts else "-"
        ahead_width = f"{widths[0]:.1f}" if 0 in widths else "-"
        print(f"{d:>5}  {ahead_count:>12}  {min(counts.values()):>9.3f}-{max(counts.values()):<10.3f}"
              f"  {ahead_width:>16}  {min(widths.values()):>7.1f}-{max(widths.values()):<7.1f}")

    no_ball = [rows for cm, _, rows in captures if cm is None]
    if no_ball:
        noise = statistics.mean(count_signal(r) for rows in no_ball for r in rows)
        print(f"\nNo ball: count signal {noise:.3f} (should be near 0)")


if __name__ == "__main__":
    main()
