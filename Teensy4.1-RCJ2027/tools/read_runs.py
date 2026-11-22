#!/usr/bin/env python3
"""Reads the run recording off the act board.

The act board keeps the last 3 minutes of its PATH lines in memory. After a run:

  1. plug the laptop into the act Teensy while the robot is still switched on,
  2. then switch the robot off: USB keeps the Teensy running, so the recording
     survives and the motors can't move. Switch off first and the Teensy
     restarts when you plug in, and the recording is gone,
  3. run  ~/.platformio/penv/bin/python tools/read_runs.py

It saves everything to tools/recordings/runs_<date>_<time>.txt and lists the
runs it finds (driving, with a pause of 2 s or more between runs).

  ~/.platformio/penv/bin/python tools/read_runs.py --file tools/recordings/runs_....txt
      lists the runs in a saved file
"""
import argparse
import re
import sys
import time
from datetime import datetime
from pathlib import Path

TEENSY_VID = 0x16C0
RECORDINGS = Path(__file__).resolve().parent / "recordings"
PAUSE_S = 2.0  # this long without driving ends a run
PHASES = ["line", "arc", "push", "carry", "straight"]  # "line": the run in to the circle; "straight": at a far ball


def teensy_ports():
    from serial.tools import list_ports
    return [p.device for p in list_ports.comports() if p.vid == TEENSY_VID]


def act_state(link, seconds):
    """('running' (PATH lines), 'waiting' (restarted, waiting for button 1) or None,
    the crash report lines if it restarted after a crash)."""
    end = time.time() + seconds
    crash, in_crash = [], False
    while time.time() < end:
        line = link.readline().decode(errors="replace").rstrip()
        if line.startswith("CRASH REPORT: begin"):
            in_crash, end = True, time.time() + 2
        elif line.startswith("CRASH REPORT: end"):
            in_crash = False
        elif in_crash:
            crash.append(line)
        elif line.startswith("PATH:"):
            return "running", crash
        elif line.startswith("WAITING:"):
            return "waiting", crash
    return None, crash


def find_act_port():
    """The act board is the Teensy sending PATH or WAITING lines: (port, state, crash report)."""
    import serial
    for port in teensy_ports():
        try:
            with serial.Serial(port, 115200, timeout=0.2) as link:
                state, crash = act_state(link, 1.5)
                if state:
                    return port, state, crash
        except serial.SerialException:
            continue
    return None, None, []


def read_recording(port):
    import serial
    with serial.Serial(port, 115200, timeout=0.5) as link:
        link.reset_input_buffer()
        link.write(b"d")
        lines, started, quiet_since = [], False, time.time()
        while time.time() - quiet_since < 5:
            raw = link.readline()
            if not raw:
                continue
            quiet_since = time.time()
            line = raw.decode(errors="replace").strip()
            if line.startswith("RECORDING: begin"):
                started, lines = True, []
            elif line.startswith("RECORDING: end"):
                return lines
            elif started and line.startswith("PATH:"):
                lines.append(line)
    sys.exit("The act board didn't send its recording. Is it running the latest act firmware?")


def parse(line):
    fields = dict(re.findall(r"(\w+)=(\S+)", line))
    vx, vy = (float(v) for v in fields["v"].split(","))
    return {"t": float(fields["t"]), "seen": fields["seen"] == "1", "have": fields["have"] == "1",
            "line": fields.get("line") == "1", "phase": int(fields["phase"]),
            "speed": (vx * vx + vy * vy) ** 0.5}


def find_runs(samples):
    runs, current, last_drive = [], None, None
    for s in samples:
        if s["speed"] >= 2:
            if current is None or s["t"] - last_drive > PAUSE_S:
                current = []
                runs.append(current)
            last_drive = s["t"]
        if current is not None and last_drive is not None and s["t"] - last_drive <= PAUSE_S:
            current.append(s)
    return [r for r in runs if r[-1]["t"] - r[0]["t"] >= 0.5]


def summarise(lines):
    samples = [parse(line) for line in lines]
    if not samples:
        print("The recording is empty.")
        return
    print(f"{len(samples)} samples, {samples[0]['t']:.1f} s to {samples[-1]['t']:.1f} s after the act board started.")
    runs = find_runs(samples)
    if not runs:
        print("No driving found in it.")
        return
    for i, run in enumerate(runs, 1):
        got = sum(1 for a, b in zip(run, run[1:]) if b["have"] and not a["have"])
        lines = sum(1 for a, b in zip(run, run[1:]) if b["line"] and not a["line"])
        seen = 100 * sum(s["seen"] for s in run) / len(run)
        phases = ", ".join(f"{PHASES[p]} {100 * sum(s['phase'] == p for s in run) / len(run):.0f}%"
                           for p in range(len(PHASES)))
        print(f"  run {i}: t={run[0]['t']:.1f}-{run[-1]['t']:.1f} s ({run[-1]['t'] - run[0]['t']:.1f} s), "
              f"ball seen {seen:.0f}%, got the ball {got}x, on a field line {lines}x | {phases}")


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--port", help="the act board's serial port (found automatically)")
    parser.add_argument("--file", type=Path, help="list the runs in a saved recording instead")
    args = parser.parse_args()

    if args.file:
        summarise([l.strip() for l in args.file.read_text().splitlines() if l.startswith("PATH:")])
        return

    port, state, crash = (args.port, "running", []) if args.port else find_act_port()
    if crash:
        RECORDINGS.mkdir(exist_ok=True)
        out = RECORDINGS / f"crash_{datetime.now():%Y%m%d_%H%M%S}.txt"
        out.write_text("\n".join(crash) + "\n")
        print("The act board crashed and restarted. Its crash report:\n")
        print("\n".join(crash))
        print(f"\nSaved {out.relative_to(Path.cwd()) if out.is_relative_to(Path.cwd()) else out}\n")
    if state == "waiting":
        sys.exit("The act board has restarted (it's waiting for button 1), so the recording is gone:\n"
                 "it's only kept while the board stays powered. If it didn't crash, it lost power,\n"
                 "even briefly. Next time plug the laptop in first, then switch the robot off.")
    if not port:
        found = teensy_ports()
        sys.exit("No Teensy found. Check the USB cable to the act board." if not found else
                 "Found a Teensy but it isn't sending PATH or WAITING lines. Is it the act board,\n"
                 "running this branch's act firmware?")
    lines = read_recording(port)
    RECORDINGS.mkdir(exist_ok=True)
    out = RECORDINGS / f"runs_{datetime.now():%Y%m%d_%H%M%S}.txt"
    out.write_text("\n".join(lines) + "\n")
    print(f"Saved {out.relative_to(Path.cwd()) if out.is_relative_to(Path.cwd()) else out}")
    summarise(lines)


if __name__ == "__main__":
    main()
