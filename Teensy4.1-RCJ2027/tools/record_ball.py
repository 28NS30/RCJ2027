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

DISTANCES_CM = [15, 30, 60, 120, 200]
HEADINGS_DEG = [0, 45, 90, 135, 180, 225, 270, 315]
CAPTURE_SECONDS = 5
RECORDINGS = PROJECT / "tools" / "recordings"


def read_raw_lines(link, seconds):
    link.reset_input_buffer()
    lines = []
    end = time.time() + seconds
    while time.time() < end:
        line = link.readline().decode(errors="replace").strip()
        if line.startswith("RAW:"):
            lines.append(line)
    return lines


def capture(link, out, prompt, distance_cm, heading_deg):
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
            f.write(json.dumps({"distance_cm": distance_cm, "heading_deg": heading_deg,
                                "raw": lines}) + "\n")
        print(f"  saved {len(lines)} readings")
        return


def main():
    parser = argparse.ArgumentParser(description="Record raw ball sensor data")
    parser.add_argument("--port", help="serial port, found automatically by default")
    parser.add_argument("--out", type=Path, help="file to write")
    args = parser.parse_args()

    RECORDINGS.mkdir(exist_ok=True)
    out = args.out or RECORDINGS / f"ball_{datetime.now():%Y%m%d_%H%M}.jsonl"

    print("Before starting:")
    print("  - Draw 8 lines on top of the robot, 45 degrees apart, starting from the front.")
    print("  - Mark the ball spots on the floor at " + ", ".join(map(str, DISTANCES_CM))
          + " cm from where the robot's centre sits.")
    print("At each distance you turn the robot 45 degrees clockwise (seen from above) between")
    print("captures, so the ball moves anticlockwise around it. The ball stays put.")
    print("Keep the ball moving between distances. It sleeps after 60 s of stillness.")

    link = connect(args.port)
    capture(link, out, "Take the ball away", None, None)
    for cm in DISTANCES_CM:
        for heading in HEADINGS_DEG:
            if heading == 0:
                prompt = f"Ball at {cm} cm, robot facing it"
            else:
                prompt = f"Ball at {cm} cm, robot turned {heading} deg clockwise"
            capture(link, out, prompt, cm, heading)
    link.close()

    print(f"\nDone. Saved to {out}")
    print("Next: ~/.platformio/penv/bin/python tools/analyze_ball.py " + str(out))


if __name__ == "__main__":
    main()
