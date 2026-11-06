#!/usr/bin/env python3
"""Records raw ball sensor data for comparing direction and distance methods.
Run from anywhere, with the robot on USB:

    ~/.platformio/penv/bin/python tools/record_ball.py

Captures every heading at each distance and saves as it goes, so quitting
early keeps what was captured. Then run tools/analyze_ball.py on the file.
"""
import argparse
import json
import sys
import time
from datetime import datetime
from pathlib import Path

from calibrate_ball import PROJECT, connect

# Ahead: the ball in front, on port 5's axis and then half a sensor spacing off it
AHEAD_DISTANCES_CM = [250, 200, 160, 120, 90, 60, 45, 30, 20, 15]
AHEAD_HEADINGS_DEG = [0, 11.25]
# Side: a mix of 45 deg steps (ball on a 38 kHz axis) and 22.5 deg offsets
# (ball on a 40 kHz axis). Heading 0 is included to check direction.
SIDE_DISTANCES_CM = [120, 60, 30]
SIDE_HEADINGS_DEG = [0, 45, 67.5, 135, 157.5, 225, 247.5, 315]
CAPTURE_SECONDS = 5
RECORDINGS = PROJECT / "tools" / "recordings"


SETTLE_SECONDS = 0.5  # lets the robot's 50 ms average and your hands settle


def drain(link):
    """Throws away readings that queued up while waiting at the prompt. Stops
    once a read has to wait for new data, which means the backlog is gone."""
    link.reset_input_buffer()
    while True:
        start = time.time()
        link.readline()
        if time.time() - start > 0.03:
            return


def read_raw_lines(link, seconds):
    drain(link)
    settle_end = time.time() + SETTLE_SECONDS
    while time.time() < settle_end:
        link.readline()
    lines = []
    end = time.time() + seconds
    while time.time() < end:
        line = link.readline().decode(errors="replace").strip()
        if line.startswith("RAW:"):
            lines.append(line)
    return lines


def capture(link, out, prompt, part, distance_cm, heading_deg):
    while True:
        answer = input(f"\n{prompt}, then press Enter (s = skip, q = quit): ")
        answer = answer.strip().lower()
        if answer == "q":
            sys.exit(f"Quit. Captures so far are in {out}")
        if answer == "s":
            return

        print(f"Hold still, {CAPTURE_SECONDS} s...")
        lines = read_raw_lines(link, CAPTURE_SECONDS)
        if not lines:
            print("No RAW lines arrived. Check the USB cable, then try again.")
            continue

        with out.open("a") as f:
            f.write(json.dumps({"part": part, "distance_cm": distance_cm,
                                "heading_deg": heading_deg, "raw": lines}) + "\n")
        print(f"  saved {len(lines)} readings")
        return


def main():
    parser = argparse.ArgumentParser(description="Record raw ball sensor data")
    parser.add_argument("--port", help="serial port, found automatically by default")
    parser.add_argument("--out", type=Path, help="file to write")
    args = parser.parse_args()

    RECORDINGS.mkdir(exist_ok=True)
    out = args.out or RECORDINGS / f"ball_{datetime.now():%Y%m%d_%H%M}.jsonl"

    headings = sorted(set(AHEAD_HEADINGS_DEG + SIDE_HEADINGS_DEG))
    print("Before starting:")
    print("  - Draw lines on top of the robot at these angles clockwise from the front: "
          + ", ".join(f"{h:g}" for h in headings) + " deg.")
    print("  - Mark ball spots along one straight floor line at "
          + ", ".join(map(str, AHEAD_DISTANCES_CM)) + " cm from where the robot's centre sits.")
    print("Turning the robot 'h deg clockwise' means turning it until its h line points at")
    print("the ball. The ball stays put while you turn the robot.")
    print("Keep the ball moving between distances. It sleeps after 60 s of stillness.")

    link = connect(args.port)
    capture(link, out, "Take the ball away", "none", None, None)

    def prompt(cm, heading):
        if heading == 0:
            return f"Ball at {cm} cm, robot facing it"
        return f"Ball at {cm} cm, robot turned {heading:g} deg clockwise"

    print("\nPart 1 of 2: ball ahead")
    for cm in AHEAD_DISTANCES_CM:
        for heading in AHEAD_HEADINGS_DEG:
            capture(link, out, prompt(cm, heading), "ahead", cm, heading)
    print("\nPart 2 of 2: ball around the robot")
    for cm in SIDE_DISTANCES_CM:
        for heading in SIDE_HEADINGS_DEG:
            capture(link, out, prompt(cm, heading), "side", cm, heading)
    link.close()

    print(f"\nDone. Saved to {out}")
    print("Next: ~/.platformio/penv/bin/python tools/analyze_ball.py " + str(out))


if __name__ == "__main__":
    main()
