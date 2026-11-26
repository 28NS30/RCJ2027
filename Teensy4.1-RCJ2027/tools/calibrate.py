#!/usr/bin/env python3
"""Ball sensor calibration: three or four spins, about a minute. With the sense board
on USB:

    ~/.platformio/penv/bin/python tools/calibrate.py

For each spin, put the ball down straight in front of the robot (near,
middle, far, and touching it; nothing to measure) and turn the robot once, in
place, by hand.
Have the act board on too (battery off, act board on USB): its gyro measures
the turn and says where the ball really was. From the same spins it:
  - fits which way each IR port points and how much it counts (writes
    include/ball_ports_cal.h), starting from the board's table in
    include/ball_ports.h, which also fixes which receiver each port has.
    Gyro spins only; without the gyro the layout stays as it is
  - evens out intensity across directions (writes include/ball_intensity_cal.h),
    each spin to a fixed intensity (SPIN_TARGET), the scale src/act.cpp's
    orbit is set for
  - shows how far off the direction reading is all the way round
then offers to flash the sense board.

Without the laptop, button 3 on the act board's start screen does the
intensity part on the robot (calibrateBall in src/act.cpp). Flashing a table
from here replaces one made on the robot.

Look at a saved recording again without the robot:

    ~/.platformio/penv/bin/python tools/calibrate.py --fit tools/recordings/<file>.jsonl
"""
import argparse
import json
import math
import re
import statistics
import subprocess
import sys
import time
from datetime import datetime
from pathlib import Path

PROJECT = Path(__file__).resolve().parent.parent
HEADER = PROJECT / "include" / "ball_intensity_cal.h"
PORTS_HEADER = PROJECT / "include" / "ball_ports_cal.h"
BOARD_HEADER = PROJECT / "include" / "ball_ports.h"  # the board: receivers and angles, by hand
RECORDINGS = PROJECT / "tools" / "recordings"
# (name, where the ball goes, label in cm). The labels are only for reports.
SPINS = [("near", "about 20 cm (a hand's width) straight in front of the robot", 20),
         ("middle", "about 60 cm straight in front of the robot", 60),
         ("far", "about 1.2 m straight in front of the robot", 120),
         ("touch", "pressed against the front of the robot", 0)]
TURN_DEG = 370  # a little over one turn, so every direction is covered
MIN_TURN_DEG = 340
MAX_SPIN_SECONDS = 40
TIMED_SPIN_SECONDS = 12  # without the gyro: one steady turn in about 10 s
# A spin whose ball started further than this from straight ahead is redone:
# the fit counts from there (good spins start within a few degrees)
START_LIMIT_DEG = 30
BINS = 32  # directions, 11.25 deg apart
MAX_EMPTY_BINS = 8  # filled in from their neighbours
MIN_LEVEL_GAP = 2.0  # spins closer than this in intensity are too alike to help
# What each spin reads once evened out: same as SPIN_TARGET in include/ball_intensity.h
SPIN_TARGET = {"far": 7.3, "middle": 11.5, "near": 34.0, "touch": 60.0}
TEENSY_VID = 0x16C0
# Sent to the sense board for a reading every 50 ms (it prints every 200 ms
# otherwise) until it restarts
FAST_PRINTS = b"c"
BALL = re.compile(r"BALL: direction=([\d.]+) deg .*?raw=([\d.]+)")
RAW = re.compile(r"RAW: s=\d+ c=[\d,]+ on=([\d,]+) t=([\d,]+)")
HEADING = re.compile(r" hdg=(-?[\d.]+)")
# A line's readings average roughly the 55 ms before it and lines come 50 ms
# apart, so the gyro heading that matches them is about half a line earlier
HEADING_LAG = 0.55
# The ball's direction from the robot changes the same way as the gyro heading
GYRO_SIGN = 1
# Same as in src/sense.cpp
ACTIVE = 0.03  # ACTIVE_SAMPLE_FRACTION
MIN_SIGNAL = 0.02
FULL_TIME = 0.30
FAR_SUM40 = 0.2
FAR_INTENSITY_SCALE = 0.1
# Port layout fit. A ball burst keeps a port low about 0.3 of the time at most,
# so a port low more than STUCK_TIME isn't seeing the ball.
STUCK_TIME = 0.6
# The near spin counts this many times in the fit: a ball close in matters most
# and is the hardest to get right
NEAR_WEIGHT = 3.0
GAIN_MIN, GAIN_MAX = 0.05, 5.0


def wrap180(deg):
    return (deg + 180.0) % 360.0 - 180.0


def circular_mean(angles):
    x = sum(math.cos(math.radians(a)) for a in angles)
    y = sum(math.sin(math.radians(a)) for a in angles)
    return math.degrees(math.atan2(y, x)) % 360.0


def parse_ball(line):
    """(direction, raw intensity) from a BALL line, or None."""
    match = BALL.match(line)
    return (float(match[1]), float(match[2])) if match else None


# ----- Talking to the sense board

def teensy_ports():
    from serial.tools import list_ports
    return [p.device for p in list_ports.comports() if p.vid == TEENSY_VID]


def sends_ball(link, seconds):
    end = time.time() + seconds
    while time.time() < end:
        if link.readline().startswith(b"BALL:"):
            return True
    return False


def find_port():
    """The sense board: with more than one Teensy plugged in (the act board on
    USB for the gyro, say), the one sending BALL lines."""
    import serial
    ports = teensy_ports()
    if len(ports) <= 1:
        return ports[0] if ports else None
    for port in ports:
        try:
            with serial.Serial(port, 115200, timeout=0.2) as link:
                if sends_ball(link, 1.5):
                    return port
        except serial.SerialException:
            continue
    return None


def wait_for_port(timeout=15):
    end = time.time() + timeout
    while time.time() < end:
        port = find_port()
        if port:
            return port
        time.sleep(0.25)
    return None


def open_link(port):
    import serial
    port = port or wait_for_port(3)
    if not port:
        found = teensy_ports()
        if len(found) > 1:
            sys.exit(f"{len(found)} Teensys are plugged in but none is sending ball readings.\n"
                     "Flash the sense board with only it plugged in, or pick it with --port.")
        sys.exit("No Teensy found. Check the USB cable and that the sense board is on.")
    link = serial.Serial(port, 115200, timeout=0.2)
    link.write(FAST_PRINTS)
    return link


def upload():
    """Flashes the sense firmware. Refuses if platformio.ini picks another
    program or more than one Teensy is plugged in, so nothing lands on the
    wrong board."""
    ini = (PROJECT / "platformio.ini").read_text()
    match = re.search(r"^program_name\s*=\s*(\w+)", ini, re.M)
    if not match or match[1] != "sense":
        sys.exit("platformio.ini has program_name = " + (match[1] if match else "?") +
                 ". Set it to sense, then run this again to flash the sense board.")
    if len(teensy_ports()) > 1:
        sys.exit("More than one Teensy is plugged in, so the upload could go to the wrong one.\n"
                 "Unplug the act board, then run this again.")
    print("\nFlashing the sense board...")
    if subprocess.run([sys.executable, "-m", "platformio", "run", "-t", "upload"], cwd=PROJECT).returncode:
        sys.exit("Flash failed, see the output above.")
    time.sleep(2)


def connect(port):
    link = open_link(port)
    if sends_ball(link, 2):
        return link
    link.close()
    print("The sense board isn't sending ball readings, so it needs the current firmware.")
    if input("Flash it now? [Y/n] ").strip().lower() == "n":
        sys.exit("Stopped.")
    upload()
    link = open_link(port)
    if not sends_ball(link, 4):
        sys.exit("Still no ball readings. Check platformio.ini has program_name = sense.")
    return link


def drain(link):
    """Throws away lines that queued up while waiting at a prompt. Stops once a
    read has to wait for new data, which means the backlog is gone."""
    link.reset_input_buffer()
    while True:
        start = time.time()
        link.readline()
        if time.time() - start > 0.03:
            return


def show_live(port):
    import serial
    print("\nLive readings. Ctrl+C to finish.")
    port = port or wait_for_port()
    if not port:
        sys.exit("The sense board didn't come back after flashing.")
    with serial.Serial(port, 115200, timeout=0.2) as link:
        try:
            while True:
                line = link.readline()
                if line.startswith(b"BALL:"):
                    print(line.decode(errors="replace").strip())
        except KeyboardInterrupt:
            print()


# ----- Recording

def has_gyro(link, seconds=1.0):
    """True if RAW lines carry the act board's gyro heading."""
    end = time.time() + seconds
    while time.time() < end:
        line = link.readline()
        if line.startswith(b"RAW:") and b" hdg=" in line:
            return True
    return False


def record_spin(link, name, where, board):
    """BALL and RAW lines, in order, from one turn of the robot. None to skip.
    The gyro measures the turn. Without it the spin is timed: the ball
    direction can't measure it, since it is only right once the port layout
    has been fitted for this board. With the gyro, a spin whose ball didn't
    start straight in front is redone (start_offset)."""
    while True:
        answer = input(f"\n{name.capitalize()} spin: ball {where}. Press Enter, then turn the "
                       "robot once in place (s = skip, q = quit): ").strip().lower()
        if answer == "q":
            sys.exit("Quit. Spins so far are saved.")
        if answer == "s":
            return None

        link.write(FAST_PRINTS)  # again, in case the board restarted
        drain(link)
        lines, seen, blind, old = [], 0, 0, 0
        turned, last_heading = 0.0, None
        start = time.time()
        while True:
            elapsed = time.time() - start
            if last_heading is None and elapsed >= TIMED_SPIN_SECONDS:
                break
            if last_heading is not None and (abs(turned) >= TURN_DEG or elapsed >= MAX_SPIN_SECONDS):
                break
            line = link.readline().decode(errors="replace").strip()
            if line.startswith("RAW:"):
                lines.append(line)
                match = HEADING.search(line)
                if match:
                    heading = float(match[1])
                    if last_heading is not None:
                        turned += wrap180(heading - last_heading)
                    last_heading = heading
            elif line.startswith("BALL:"):
                if not parse_ball(line):
                    old += line.startswith("BALL: direction=")
                    blind += line.startswith("BALL: none")
                    continue
                lines.append(line)
                seen += 1
            if last_heading is None:
                print(f"\r  no gyro, turn steadily: {max(0.0, TIMED_SPIN_SECONDS - elapsed):2.0f} s left  ",
                      end="", flush=True)
            else:
                print(f"\r  turned {abs(turned):3.0f} of {TURN_DEG} deg  ", end="", flush=True)
        print()

        if old > seen:
            sys.exit("The sense board runs older firmware without raw intensity. Flash it with\n"
                     "only the sense board plugged in and program_name = sense, then run this again.")
        if blind > seen:
            print("  The robot barely saw the ball. Shake the ball to wake it, then redo.")
        elif last_heading is not None and abs(turned) < MIN_TURN_DEG:
            print(f"  Only {abs(turned):.0f} deg in {MAX_SPIN_SECONDS} s. Redo, turning a bit faster.")
        elif last_heading is not None and not starts_in_front(lines, board):
            print(f"  The ball started about {start_offset(lines, board):+.0f} deg round (0 = straight ahead, "
                  "+ = to the left), not in front. Put it straight in front of the robot and redo.")
        else:
            print(f"  {seen} readings{', gyro on' if last_heading is not None else ', no gyro'}")
            return lines


def choose_spin(left):
    """Asks which of the spins still to do comes next. None = stop here."""
    names = [name for name, _, _ in left]
    while True:
        answer = input(f"\nNext spin: {' / '.join(names)} (Enter = {names[0]}, "
                       "d = done): ").strip().lower()
        if answer == "d":
            return None
        if not answer:
            return left[0]
        match = [s for s in left if s[0].startswith(answer)]
        if len(match) == 1:
            return match[0]
        print(f"  Type one of: {', '.join(names)} (the first letter is enough)")


def record(port):
    RECORDINGS.mkdir(exist_ok=True)
    out = RECORDINGS / f"calibration_{datetime.now():%Y%m%d_%H%M%S}.jsonl"
    print("For each spin, put the ball straight in front of the robot and leave it, then")
    print("turn the robot in place, about 10 s for a full turn, either way round.")
    print("Distances are rough. Stand on the side away from the ball and keep the area")
    print("clear: the robot also sees light bouncing off nearby things.")
    print("Battery off, act board on USB (any port or charger): its gyro measures the")
    print("turn and shows which way each port points.")
    board = read_ports(BOARD_HEADER)
    link = connect(port)
    while not has_gyro(link):
        answer = input("\nNo gyro heading from the act board. Plug it into USB and press Enter,\n"
                       "or type c to go on without it (the spins are then timed and the port\n"
                       "layout isn't fitted): ").strip().lower()
        if answer == "c":
            break
    left = list(SPINS)
    while left:
        spin = choose_spin(left)
        if spin is None:
            break
        left.remove(spin)
        name, where, cm = spin
        lines = record_spin(link, name, where, board)
        if lines:
            with out.open("a") as f:
                f.write(json.dumps({"part": "spin", "spin": name, "distance_cm": cm,
                                    "ball_start": "front", "lines": lines}) + "\n")
    link.close()
    print(f"\nSaved to {out}")
    return out


def load(path):
    """[(name, cm, lines, front)], front = the spin started with the ball
    straight in front (older recordings don't say, so they count as not)."""
    spins = []
    for line in path.read_text().splitlines():
        rec = json.loads(line)
        if rec.get("part") == "spin" and rec.get("lines"):
            spins.append((rec.get("spin", "?"), rec.get("distance_cm"), rec["lines"],
                          rec.get("ball_start") == "front"))
    return spins


# ----- Ports: which way each one points and which receiver it has

def parse_raw(line):
    """(on, t) per port from a RAW line, as fractions, or None."""
    match = RAW.match(line)
    if not match:
        return None
    return ([int(v) / 100 for v in match[1].split(",")],
            [int(v) / 1000 for v in match[2].split(",")])


def bearings(lines):
    """[(true ball direction, on, t)] for each RAW line with a gyro heading,
    the direction counter-clockwise from where the ball was at the start. The
    ball stayed put, so it went round the robot by however far the gyro says
    the robot turned."""
    rows, unwrapped, previous, h0 = [], None, None, None
    for line in lines:
        raw, match = parse_raw(line), HEADING.search(line)
        if not raw or not match:
            continue
        h = float(match[1])
        now = h if unwrapped is None else unwrapped + wrap180(h - previous)
        aligned = now if unwrapped is None else now - HEADING_LAG * (now - unwrapped)
        unwrapped, previous = now, h
        h0 = aligned if h0 is None else h0
        rows.append(((GYRO_SIGN * (aligned - h0)) % 360.0, *raw))
    return rows


def start_offset(lines, board):
    """Where the ball was when the spin started, degrees from straight ahead
    (+ = to the left), or None without the gyro: the board's own port angles
    against the gyro over the whole turn, so the bunched-up readings of a near
    ball in front don't throw it."""
    diffs = [r[0] - b for b, on, t in bearings(lines) for r in [estimate(on, t, board)] if r]
    return wrap180(circular_mean(diffs)) if len(diffs) >= 20 else None


def starts_in_front(lines, board):
    """False if the gyro says the spin's ball started more than
    START_LIMIT_DEG from straight ahead; True without the gyro (no way to tell)."""
    offset = start_offset(lines, board)
    return offset is None or abs(offset) <= START_LIMIT_DEG


def fit_ports(spins, board):
    """(degrees, kinds, gains) per port from the gyro spins that started with
    the ball straight in front, or None without any. The receivers (kinds) are
    the board's, from include/ball_ports.h (0 = off there), never worked out
    from the spins. refine_ports() fits each port's angle and gain (its weight
    in the direction) to the gyro, starting from the board's angles and
    spans(), kept mirror images left and right (mirrors()). The gains matter
    for a near ball: the bunched front ports all read full close up and would
    pull it their way. A port that looks stuck low or never sees the ball is
    only reported, never turned off here."""
    rows = [(b, on, t, NEAR_WEIGHT if name == "near" else 1.0)
            for name, _, lines, front in spins if front and name != "touch"  # intensity only
            for b, on, t in bearings(lines)]
    if len(rows) < 20:
        return None
    degrees, kinds, _ = board
    for i in range(len(kinds)):
        times = [t[i] for _, _, t, _ in rows]
        if kinds[i] and statistics.mean(times) > STUCK_TIME:
            print(f"\nPort {i + 1} reads low nearly all the time: stuck, or nothing plugged in? It's still "
                  "used. Check it, or turn it off in include/ball_ports.h.")
        elif kinds[i] and max(times) <= ACTIVE:
            print(f"\nPort {i + 1} never saw the ball. It's still used. Check it, or turn it off in "
                  "include/ball_ports.h.")
    degrees, gains = refine_ports(degrees, spans(degrees, kinds), kinds, rows, mirrors((degrees, kinds, None)))
    return degrees, kinds, gains


def spans(degrees, kinds):
    """How much of the circle each port covers among the ports of its kind, half
    the gaps to its neighbours either side, 1 = evenly spaced."""
    gains = [1.0] * len(kinds)
    for kind in (40, 38):
        group = sorted((i for i in range(len(kinds)) if kinds[i] == kind), key=lambda i: degrees[i])
        if len(group) < 2:
            continue
        for j, i in enumerate(group):
            before = (degrees[i] - degrees[group[j - 1]]) % 360.0
            after = (degrees[group[(j + 1) % len(group)]] - degrees[i]) % 360.0
            gains[i] = max((before + after) / 2.0 / (360.0 / len(group)), GAIN_MIN)
    return gains


def mirrors(board):
    """Each port's mirror image across the robot's front-back line on the
    board: the other port of the same kind at minus its angle, or itself (on
    the line, off, or no partner). Mirror pairs share one gain and mirrored
    angles."""
    degrees, kinds, _ = board
    pair = []
    for i in range(len(kinds)):
        match = [j for j in range(len(kinds)) if j != i and kinds[i] and kinds[j] == kinds[i]
                 and abs(wrap180(degrees[i] + degrees[j])) < 1.0]
        pair.append(match[0] if match else i)
    return pair


def refine_ports(degrees, gains, kinds, rows, pair):
    """Nudges each mirror pair's angles (mirrored: one +d, the other -d) and
    its shared gain, one at a time with shrinking steps, while that brings the
    direction readings closer to the gyro's. A port that is its own mirror
    (on the front-back line) keeps its angle. Rows are (true direction, on, t,
    how much the row counts)."""
    data = []
    for b, on, t, counts in rows:
        weighted = port_weights(on, t, kinds)
        if weighted:
            data.append((math.radians(b), weighted[0], counts))
    # Pairs start equal: the gain averaged, the angles mirrored about their average
    gains = [(g + gains[pair[i]]) / 2.0 for i, g in enumerate(gains)]
    degrees = [circular_mean([d, -degrees[pair[i]]]) for i, d in enumerate(degrees)]
    ports = [i for i in range(len(kinds)) if kinds[i]]

    def arrow(i, deg, gain):  # port i's pull on the direction, per unit weight
        return gain * math.cos(math.radians(deg)), gain * math.sin(math.radians(deg))

    vx = [sum(w[i] * arrow(i, degrees[i], gains[i])[0] for i in ports) for _, w, _ in data]
    vy = [sum(w[i] * arrow(i, degrees[i], gains[i])[1] for i in ports) for _, w, _ in data]

    def cost(vx, vy):
        return sum(counts * (1.0 - math.cos(math.atan2(y, x) - b))
                   for (b, _, counts), x, y in zip(data, vx, vy))

    def change(i, deg, gain):  # (dx, dy) per unit weight of port i set to deg and gain
        old, new = arrow(i, degrees[i], gains[i]), arrow(i, deg, gain)
        return new[0] - old[0], new[1] - old[1]

    best = cost(vx, vy)
    for step in (20, 10, 5, 2.5, 1.25, 0.6):
        grow = 1.0 + step / 20.0
        for i in ports:
            if pair[i] < i:
                continue  # each pair once, from its first port
            m = pair[i]
            # The pair's angles, mirrored, or its gain: [(port, angle, gain)] for each move
            moves = [] if m == i else [[(i, degrees[i] + k * step, gains[i]), (m, -(degrees[i] + k * step), gains[m])]
                                       for k in (-2, -1, 1, 2)]
            for f in (1.0 / grow, grow):
                gain = min(max(gains[i] * f, GAIN_MIN), GAIN_MAX)
                moves.append([(j, degrees[j], gain) for j in {i, m}])
            for move in moves:
                deltas = [(j, *change(j, deg, gain)) for j, deg, gain in move]
                nx = [x + sum(w[j] * dx for j, dx, _ in deltas) for (_, w, _), x in zip(data, vx)]
                ny = [y + sum(w[j] * dy for j, _, dy in deltas) for (_, w, _), y in zip(data, vy)]
                k = cost(nx, ny)
                if k < best:
                    best, vx, vy = k, nx, ny
                    for j, deg, gain in move:
                        degrees[j], gains[j] = deg % 360.0, gain
    return degrees, gains


def port_weights(on, t, kinds):
    """(weight per port in the direction, far, 40 kHz total, 38 kHz total) from
    one RAW line, or None when the robot wouldn't see the ball. The 38 kHz ports
    only fade in (far) as the 40 kHz ones lose the ball, as in src/sense.cpp."""
    used = [i for i in range(len(kinds)) if kinds[i]]
    if not used or statistics.mean(on[i] for i in used) < MIN_SIGNAL:
        return None
    total40 = sum(t[i] for i in used if kinds[i] == 40)
    total38 = sum(t[i] for i in used if kinds[i] == 38)
    far = min(max(1.0 - total40 / FAR_SUM40, 0.0), 1.0)
    if total40 + far * total38 <= 0.0:
        far = 1.0
    if total40 + far * total38 <= 0.0:
        return None
    weights = [t[i] if kinds[i] == 40 else far * t[i] if kinds[i] == 38 else 0.0
               for i in range(len(kinds))]
    return weights, far, total40, total38


def estimate(on, t, ports):
    """(direction, raw intensity) from one RAW line's per-port values with this
    port layout, or None when the robot wouldn't see the ball. Same as
    estimateBall in src/sense.cpp, from the averages it prints."""
    degrees, kinds, gains = ports
    weighted = port_weights(on, t, kinds)
    if not weighted:
        return None
    w, far, total40, total38 = weighted
    x = sum(w[i] * gains[i] * math.cos(math.radians(degrees[i])) for i in range(len(kinds)))
    y = sum(w[i] * gains[i] * math.sin(math.radians(degrees[i])) for i in range(len(kinds)))
    direction = math.degrees(math.atan2(y, x)) % 360.0
    raw = 100.0 * (total40 + far * FAR_INTENSITY_SCALE * total38) / (max(kinds.count(40), 1) * FULL_TIME)
    return direction, raw


def spin_readings(lines, ports):
    """(direction, raw intensity) for each RAW line, worked out with this port
    layout, so spins recorded before it was fitted still bin right."""
    return [r for r in (estimate(*raw, ports) for raw in map(parse_raw, lines) if raw) if r]


def write_ports(path, ports, receivers):
    degrees, kinds, gains = ports
    floats = lambda values, digits: ", ".join(f"{v:.{digits}f}f" for v in values)
    path.write_text(
        "// Generated by tools/calibrate.py, rerun it instead of editing.\n"
        "#ifndef BALL_PORTS_CAL_H\n#define BALL_PORTS_CAL_H\n#include <stdint.h>\n\n"
        "// Per IR port, port N at index N - 1: which way it points, degrees\n"
        "// counter-clockwise from straight ahead; its receiver: 40 = 40 kHz\n"
        "// (narrow beam), 38 = 38 kHz (sees all round), 0 = not used; and its gain,\n"
        "// how much it counts towards the direction (less for bunched ports, which\n"
        "// would otherwise pull a near ball their way)\n"
        f"constexpr float IR_PORT_DEGREES[{len(degrees)}] = {{{floats(degrees, 1)}}};\n"
        f"constexpr uint8_t IR_PORT_KIND[{len(kinds)}] = {{{', '.join(map(str, kinds))}}};\n"
        f"constexpr float IR_PORT_GAIN[{len(gains)}] = {{{floats(gains, 3)}}};\n"
        "// The receiver on every port, used for the direction or not, for the\n"
        "// far flag in src/sense.cpp\n"
        f"constexpr uint8_t IR_PORT_RECEIVER[{len(receivers)}] = {{{', '.join(map(str, receivers))}}};\n"
        "\n#endif\n")


def port_arrays(path):
    """{name: [values]} of the constexpr arrays in a port header, comments left out."""
    text = re.sub(r"//[^\n]*", "", path.read_text())
    return {name: [float(v.strip().rstrip("f")) for v in body.split(",") if v.strip()]
            for name, body in re.findall(r"(IR_PORT_\w+)\[\d+\] = \{([^}]*)\}", text)}


def read_ports(path):
    """(degrees, kinds, gains), kind 0 for a port that's off (IR_PORT_OFF in the
    board's table); gains are all 1 where the file has none."""
    arrays = port_arrays(path)
    kinds = [int(k) for k in arrays["IR_PORT_KIND"]]
    off = arrays.get("IR_PORT_OFF", [0] * len(kinds))
    kinds = [0 if o else k for k, o in zip(kinds, off)]
    return arrays["IR_PORT_DEGREES"], kinds, arrays.get("IR_PORT_GAIN", [1.0] * len(kinds))


def read_receivers(path):
    """The receiver on every port of the board's table, off or not."""
    return [int(k) for k in port_arrays(path)["IR_PORT_KIND"]]


def ports_report(ports, board):
    """The fitted layout, and how far each port moved from the board's angle."""
    degrees, kinds, gains = ports
    label = {40: "40 kHz", 38: "38 kHz"}
    print("\nPorts, fitted from the gyro (degrees counter-clockwise from straight ahead):")
    for i in range(len(kinds)):
        if not kinds[i]:
            print(f"  port {i + 1:2}  off (include/ball_ports.h)")
            continue
        print(f"  port {i + 1:2}  {wrap180(degrees[i]):+5.0f} deg  {label[kinds[i]]}  gain {gains[i]:4.2f}"
              f"   moved {wrap180(degrees[i] - board[0][i]):+4.0f}")


# ----- Intensity: the same in every direction

def bin_spin(readings):
    """Median raw intensity in each direction, gaps filled from neighbours and
    lightly smoothed. None if too much of the turn is missing."""
    width = 360.0 / BINS
    groups = [[] for _ in range(BINS)]
    for direction, raw in readings:
        groups[round(direction / width) % BINS].append(raw)
    values = [statistics.median(g) if g else None for g in groups]
    known = [i for i, v in enumerate(values) if v is not None]
    if BINS - len(known) > MAX_EMPTY_BINS:
        return None
    filled = []
    for i, v in enumerate(values):
        if v is None:
            before = max((k for k in known if k < i), default=known[-1] - BINS)
            after = min((k for k in known if k > i), default=known[0] + BINS)
            f = (i - before) / (after - before)
            v = (1 - f) * values[before % BINS] + f * values[after % BINS]
        filled.append(v)
    return [(filled[i - 1] + 2 * filled[i] + filled[(i + 1) % BINS]) / 4 for i in range(BINS)]


def pav(values):
    """Closest non-decreasing sequence, so brighter always maps to brighter."""
    blocks = []
    for v in values:
        blocks.append([v, 1])
        while len(blocks) > 1 and blocks[-2][0] > blocks[-1][0]:
            v2, n2 = blocks.pop()
            v1, n1 = blocks[-1]
            blocks[-1] = [(v1 * n1 + v2 * n2) / (n1 + n2), n1 + n2]
    return [v for v, n in blocks for _ in range(n)]


def spin_order(names):
    """Indexes of the spins, farthest first."""
    return sorted(range(len(names)), key=lambda k: SPIN_TARGET[names[k]])


def build_table(binned, names):
    """binned: per spin, raw intensity in each direction; names: which spin
    each is. Returns (targets, raw[bin][level]) with levels ordered farthest
    first. Same as buildTable in include/ball_intensity.h."""
    order = spin_order(names)
    targets = [SPIN_TARGET[names[k]] for k in order]
    raw = [pav([binned[k][b] for k in order]) for b in range(BINS)]
    return targets, raw


def correct_bin(table, b, raw):
    """Same as correctBin in include/ball_intensity.h."""
    targets, points = table[0], table[1][b]
    if raw <= points[0]:
        return raw * targets[0] / points[0] if points[0] > 0 else raw
    below = 0  # the level under raw; a spin no brighter than the one before isn't a level
    for k in range(1, len(targets)):
        if points[k] <= points[below]:
            continue
        if raw < points[k]:
            return targets[below] + (targets[k] - targets[below]) * (raw - points[below]) / (points[k] - points[below])
        below = k
    return targets[below] + raw - points[below]


def correct(table, raw, direction):
    """Same as correct in include/ball_intensity.h."""
    pos = (direction % 360.0) / (360.0 / BINS)
    b = int(pos) % BINS
    f = pos - int(pos)
    return (1 - f) * correct_bin(table, b, raw) + f * correct_bin(table, (b + 1) % BINS, raw)


def spread(readings, value):
    """Highest minus lowest of the per-direction medians."""
    binned = bin_spin([(d, value(d, r)) for d, r in readings])
    return max(binned) - min(binned)


def write_header(path, table):
    targets, raw = table
    floats = lambda values: ", ".join(f"{v:.2f}f" for v in values)
    rows = "".join(f"    {{{floats(r)}}},  // {b * 360 / BINS:g} deg\n" for b, r in enumerate(raw))
    path.write_text(
        "// Generated by tools/calibrate.py, rerun it instead of editing.\n"
        "#ifndef BALL_INTENSITY_CAL_H\n#define BALL_INTENSITY_CAL_H\n#include <stdint.h>\n\n"
        f"constexpr int INTENSITY_BINS = {BINS};  // directions, the first centred on straight ahead\n"
        f"constexpr int INTENSITY_LEVELS = {len(targets)};  // spins\n"
        "// Average over all directions for each spin, farthest first\n"
        f"constexpr float INTENSITY_TARGET[INTENSITY_LEVELS] = {{{floats(targets)}}};\n"
        "// Raw intensity in each direction for each spin\n"
        f"constexpr float INTENSITY_RAW[INTENSITY_BINS][INTENSITY_LEVELS] = {{\n{rows}}};\n"
        "\n#endif\n")


def intensity_report(names, readings, binned, table):
    print("\nIntensity, spread across directions (highest - lowest):")
    print(f"  {'spin':8} {'average':>7} {'before':>7} {'after':>6}")
    order = sorted(range(len(names)), key=lambda k: -statistics.mean(binned[k]))
    for k in order:
        before = spread(readings[k], lambda d, r: r)
        after = spread(readings[k], lambda d, r: correct(table, r, d))
        print(f"  {names[k]:8} {statistics.mean(binned[k]):7.1f} {before:7.1f} {after:6.1f}")
    if len(names) >= 3:
        print("  Check, each middle spin corrected using only the others:")
        for k in order[1:-1]:
            rest = [j for j in range(len(names)) if j != k]
            others = build_table([binned[j] for j in rest], [names[j] for j in rest])
            print(f"    {names[k]}: {spread(readings[k], lambda d, r: r):.1f} -> "
                  f"{spread(readings[k], lambda d, r: correct(others, r, d)):.1f}")


# ----- Direction against the gyro

def direction_errors(lines, ports, front):
    """[(true direction, reading error)] from one spin, or [] without the gyro.
    Readings are worked out from each RAW line with this port layout. The gyro
    gives the true direction: from straight ahead if the spin started with the
    ball in front, otherwise the start is fitted over the whole turn."""
    pairs = []
    for b, on, t in bearings(lines):
        reading = estimate(on, t, ports)
        if reading:
            pairs.append((b, reading[0]))
    if len(pairs) < 20:
        return []
    start = 0.0 if front else circular_mean([m - b for b, m in pairs])
    return [((b + start) % 360.0, wrap180(m - b - start)) for b, m in pairs]


def direction_report(names, lines, fronts, ports):
    rows = [(name, direction_errors(l, ports, f)) for name, l, f in zip(names, lines, fronts)]
    rows = [(name, e) for name, e in rows if e]
    if not rows:
        print("\nDirection: no gyro headings in this recording, so no check. Power the act")
        print("board over USB during the spins for one.")
        return
    print("\nDirection reading against the gyro (degrees off, mean):")
    print(f"  {'spin':8} {'all round':>9} {'front corners':>14}   worst place")
    for name, errors in rows:
        corner = [abs(e) for t, e in errors if 15 <= abs(wrap180(t)) <= 60]
        by = {}
        for t, e in errors:
            by.setdefault(round(t / 22.5) % 16, []).append(e)
        worst = max(by.items(), key=lambda kv: abs(statistics.mean(kv[1])))
        print(f"  {name:8} {statistics.mean(abs(e) for _, e in errors):9.1f} "
              f"{statistics.mean(corner) if corner else float('nan'):14.1f}   "
              f"ball at {wrap180(worst[0] * 22.5):+.0f} deg reads {statistics.mean(worst[1]):+.0f} deg off")


# ----- Main

def main():
    parser = argparse.ArgumentParser(description="Ball sensor calibration from spins")
    parser.add_argument("--port", help="the sense board's port, found automatically by default")
    parser.add_argument("--fit", type=Path, help="use a saved recording instead of recording")
    parser.add_argument("--header", type=Path, default=HEADER, help="intensity file to write")
    parser.add_argument("--ports", type=Path, default=PORTS_HEADER, help="port layout file to write")
    args = parser.parse_args()

    spins = load(args.fit or record(args.port))
    if not spins:
        sys.exit("No spins recorded, nothing written.")
    names = [name for name, _, _, _ in spins]
    lines = [l for _, _, l, _ in spins]
    fronts = [front for _, _, _, front in spins]
    board = read_ports(BOARD_HEADER)
    counts = {len(raw[1]) for l in lines for raw in map(parse_raw, l) if raw}
    if counts != {len(board[1])}:
        sys.exit(f"This recording has {'/'.join(map(str, sorted(counts)))} IR ports but {BOARD_HEADER} has "
                 f"{len(board[1])}, so it is from another board.")
    off = [(name, start_offset(l, board)) for name, _, l, front in spins if front and not starts_in_front(l, board)]
    if off:
        sys.exit("\n".join(f"The {name} spin's ball started about {offset:+.0f} deg round (0 = straight ahead, "
                           "+ = to the left), not in front." for name, offset in off) +
                 "\nRedo with the ball straight in front of the robot. Nothing written.")
    current = read_ports(args.ports) if args.ports.exists() else board
    fitted = fit_ports(spins, board)
    if fitted:
        ports_report(fitted, board)
    else:
        print(f"\nPorts: no gyro spin started with the ball in front, so the layout in\n"
              f"{args.ports} stays as it is.")
    ports = fitted or current
    readings = [spin_readings(l, ports) for l in lines]
    binned = []
    for name, r in zip(names, readings):
        values = bin_spin(r)
        if values is None:
            sys.exit(f"The {name} spin missed too many directions. Redo it, turning steadily.")
        binned.append(values)

    table = build_table(binned, names)
    means = [statistics.mean(binned[k]) for k in spin_order(names)]
    for a, b in zip(means, means[1:]):
        if b - a < MIN_LEVEL_GAP:
            print(f"\nTwo spins read about the same ({a:.1f} and {b:.1f}). Put the ball "
                  "nearer or farther apart next time.")
    intensity_report(names, readings, binned, table)
    direction_report(names, lines, fronts, ports)

    print("\nEach spin now reads " + ", ".join(f"{n} {SPIN_TARGET[n]:g}" for n in names) +
          ": the scale ORBIT_INTENSITY in src/act.cpp is set for.")

    print()
    if fitted:
        write_ports(args.ports, fitted, read_receivers(BOARD_HEADER))
        print(f"Wrote {args.ports}")
    write_header(args.header, table)
    print(f"Wrote {args.header}")
    if args.fit:
        print("Flash with only the sense board plugged in: ~/.platformio/penv/bin/pio run -t upload")
        return
    if input("Flash it to the sense board now? [Y/n] ").strip().lower() == "n":
        return
    while len(teensy_ports()) > 1:
        if input("Unplug the act board first, then press Enter (n = don't flash): ").strip().lower() == "n":
            return
    upload()
    show_live(args.port)


if __name__ == "__main__":
    main()
