# IR cover: new windows for today's sensors

Numbers for modelling the next cover on top of `Cover4.stl`. Nothing here is printed or tested yet.

![New cover at window height](windows.png)

## Conventions

- Coordinates are Cover4.stl's own, in mm: origin at the cover's centre, +y is the robot's front, +x is its right.
- z = 0 is the top of the base plate, where today's slots start. The cover's underside is z = -1.25, the roof starts at z = 6.
- Angles are degrees from straight ahead, positive to the left.
- "Right" and "left" are as seen from the receiver looking out.
- `windows.dxf` holds the same cross-section (z = 0 to 6) as plain lines, in mm, for importing as a sketch. The 38 kHz slit walls are on their own layer, because the slits are only 2 mm tall.

## Steps

1. Fill all 20 of today's slots, so every pocket has a solid front wall from z = 0 to 6.
2. For each 40 kHz port, draw its two wall lines from the second table. Cut away everything in front of the receiver between the two lines, from z = 0 to z = 6. Each line starts on the pocket's edge and ends on the outline, or on the neighbouring window where two windows meet.
3. For each 38 kHz port, draw its two wall lines from the last table. Cut away everything in front of the receiver between the two lines, but only in a band 2 mm tall centred on the lens height. The cut runs through the dividers into the neighbouring 40 kHz windows; the dividers stay whole above and below it.
4. Keep the base plate (below z = 0), the roof, the pockets and the screw holes as they are. Blunt any divider tip thinner than 0.8 mm.

## All ports

| Port | Kind | Pocket centre x, y | Faces | Lens centre x, y |
|---|---|---|---|---|
| 1 | 40 kHz | 52.40, -3.66 | -90 | 52.60, -3.66 |
| 2 | 38 kHz | 52.25, 4.67 | -90 | 52.33, 4.67 |
| 3 | 38 kHz | 42.84, 34.39 | -45 | 42.99, 34.53 |
| 4 | 40 kHz | 36.52, 41.06 | -45 | 36.58, 41.12 |
| 5 | 40 kHz | 21.13, 51.65 | -30 | 21.18, 51.74 |
| 6 | 40 kHz | 9.59, 52.50 | 0 | 9.59, 52.58 |
| 7 | 38 kHz | 0.00, 52.50 | 0 | 0.00, 53.03 |
| 8 | 40 kHz | -9.59, 52.50 | 0 | -9.59, 52.58 |
| 9 | 40 kHz | -21.13, 51.65 | +30 | -21.18, 51.74 |
| 10 | 40 kHz | -36.52, 41.06 | +45 | -36.58, 41.12 |
| 11 | 38 kHz | -42.84, 34.39 | +45 | -42.99, 34.53 |
| 12 | 38 kHz | -52.25, 4.67 | +90 | -52.33, 4.67 |
| 13 | 40 kHz | -52.40, -3.66 | +90 | -52.60, -3.66 |
| 14 | 38 kHz | -46.56, -28.75 | +130 | -46.62, -28.80 |
| 15 | 40 kHz | -39.69, -37.80 | +135 | -39.85, -37.96 |
| 16 | 40 kHz | -19.26, -50.75 | +160 | -19.29, -50.83 |
| 17 | 38 kHz | 0.00, -52.36 | 180 | 0.00, -52.56 |
| 18 | 40 kHz | 19.26, -50.76 | -160 | 19.29, -50.83 |
| 19 | 40 kHz | 39.69, -37.80 | -135 | 39.85, -37.96 |
| 20 | 38 kHz | 46.55, -28.75 | -130 | 46.62, -28.80 |

## 40 kHz ports: window walls

| Port | Right wall from | Right wall to | Right wall runs at | Left wall from | Left wall to | Left wall runs at | Sees from | Sees to | Limited by |
|---|---|---|---|---|---|---|---|---|---|
| 1 | 53.17, -6.99 | 57.12, -14.73 | -153 | 54.15, -0.77 | 57.12, 2.10 | -46 | -157 | -39 | left: port 2 |
| 4 | 40.03, 40.06 | 45.01, 39.96 | -91 | 35.58, 44.51 | 35.60, 52.66 | 0 | -97 | +4 | right: port 3 |
| 5 | 24.25, 53.23 | 28.83, 57.50 | -47 | 20.18, 54.72 | 20.18, 56.20 | 0 | -52 | +12 | right: mounting screw |
| 6 | 12.92, 52.97 | 20.18, 56.20 | -66 | 7.06, 54.64 | 5.20, 57.50 | +33 | -71 | +41 | nothing |
| 8 | -7.06, 54.64 | -5.20, 57.50 | -33 | -12.92, 52.97 | -20.17, 56.20 | +66 | -41 | +71 | nothing |
| 9 | -20.17, 54.72 | -20.17, 56.20 | 0 | -24.25, 53.23 | -28.81, 57.50 | +47 | -12 | +52 | left: mounting screw |
| 10 | -35.58, 44.51 | -35.58, 52.68 | 0 | -40.09, 40.00 | -45.14, 39.82 | +92 | -4 | +98 | left: port 11 |
| 13 | -54.15, -0.77 | -57.12, 2.10 | +46 | -53.17, -6.99 | -57.12, -14.73 | +153 | +39 | +157 | right: port 12 |
| 15 | -42.94, -36.34 | -48.48, -35.26 | +79 | -38.33, -41.15 | -36.76, -51.09 | -171 | +73 | -167 | nothing |
| 16 | -22.34, -52.02 | -29.06, -57.50 | +129 | -16.49, -52.87 | -12.98, -57.50 | -143 | +125 | -137 | right: mounting screw |
| 18 | 16.48, -52.88 | 12.98, -57.50 | +143 | 22.34, -52.03 | 29.05, -57.50 | -129 | +137 | -125 | left: mounting screw |
| 19 | 38.33, -41.15 | 36.76, -51.09 | +171 | 42.94, -36.34 | 48.48, -35.26 | -79 | +167 | -73 | nothing |

"Sees" is a straight-line estimate for light reaching the middle of the lens. It ignores the receiver's own fall-off, which is down to half at 45 degrees off its facing.

Counting the twelve windows, every direction is seen by 2 to 6 of them: 2 in 15% of directions (around 100 to 124 degrees on each side), 3 in 36%, 4 or more in 48%.

## 40 kHz ports: the same windows as cones

Each window is a flat wedge seen from above: the two walls meet at the tip point, inside the pocket just behind the lens centre. "Centred" means the wedge's centre line is the pocket's own centre line.

| Port | Cone angle | Centre line | Tip x, y |
|---|---|---|---|
| 4 | 90 | centred | 35.58, 40.12 |
| 10 | 90 | centred | -35.58, 40.12 |
| 15 | 108 | centred | -38.97, -37.08 |
| 19 | 108 | centred | 38.97, -37.08 |
| 6 | 99 | points forward, 16.5 from vertical, leaning right | 9.22, 51.32 |
| 8 | 99 | points forward, 16.5 from vertical, leaning left | -9.22, 51.32 |
| 5 | 47 | points forward, 23.5 from vertical, leaning right | 20.18, 49.44 |
| 9 | 47 | points forward, 23.5 from vertical, leaning left | -20.18, 49.44 |
| 1 | 107 | points right, 9.5 from horizontal, leaning back | 51.37, -3.45 |
| 13 | 107 | points left, 9.5 from horizontal, leaning back | -51.37, -3.45 |
| 16 | 88 | points back, 6.8 from vertical, leaning left | -19.12, -49.40 |
| 18 | 88 | points back, 6.8 from vertical, leaning right | 19.12, -49.40 |

Ports 4, 10, 15 and 19 are rounded to an exactly centred cone here, one or two degrees narrower than the wall table above.

## 38 kHz ports: one low slit each

Every 38 kHz port gets the same opening: a centred 90 degree cone, 2 mm tall. Each wall line starts on the pocket's edge and ends on the outline; where it crosses a 40 kHz window there is nothing left to cut.

| Port | Faces | Tip x, y | Right wall from | Right wall to | Right wall runs at | Left wall from | Left wall to | Left wall runs at | Sees from | Sees to |
|---|---|---|---|---|---|---|---|---|---|---|
| 2 | -90 | 50.92, 4.67 | 54.02, 1.57 | 57.12, -1.53 | -135 | 54.02, 7.77 | 57.12, 10.87 | -45 | -145 | -38 |
| 3 | -45 | 41.99, 33.54 | 46.18, 33.53 | 49.76, 33.52 | -90 | 42.00, 37.71 | 42.01, 44.06 | 0 | -98 | +10 |
| 7 | 0 | 0.00, 51.62 | 2.95, 54.57 | 5.88, 57.50 | -45 | -2.95, 54.57 | -5.88, 57.50 | +45 | -53 | +53 |
| 11 | +45 | -41.99, 33.54 | -42.00, 37.71 | -42.01, 44.06 | 0 | -46.18, 33.53 | -49.77, 33.52 | +90 | -10 | +98 |
| 12 | +90 | -50.92, 4.67 | -54.02, 7.77 | -57.12, 10.87 | +45 | -54.02, 1.57 | -57.12, -1.53 | +135 | +38 | +145 |
| 14 | +130 | -45.53, -27.89 | -49.91, -27.50 | -52.04, -27.31 | +85 | -45.92, -32.27 | -46.43, -38.02 | +175 | +75 | -177 |
| 17 | 180 | 0.00, -51.15 | -2.96, -54.11 | -6.35, -57.50 | +135 | 2.96, -54.11 | 6.35, -57.50 | -135 | +128 | -128 |
| 20 | -130 | 45.53, -27.89 | 45.91, -32.27 | 46.42, -38.05 | -175 | 49.91, -27.51 | 52.06, -27.33 | -85 | +177 | -75 |

Counting the eight slits, every direction is seen by 2 or 3 of them: 2 in 60% of directions, 3 in 40%. A 1.0 mm hole, the earlier plan, would have given each port a view about 13 degrees wide and left three quarters of directions seen by none.

The slits open the 40 kHz views a little where they cut through a divider: at most 5 degrees wider (ports 1, 4, 10 and 13), and only for light arriving at slit height.

The slit height is not in the STL. The pocket is 7.25 mm tall, so the receiver stands on the board; my estimate for the lens centre is about 4 mm above the board (z of about +2.8, so the slit runs from about z = 1.8 to 3.8). Measure it on a receiver before modelling.

The 2 mm is a guess at how much light the 38 kHz ports should get. If they see too much, tape over part of the slit; that is easier than reprinting a slit that is too small.

In the firmware, `FAR_MAX_SEEN38` in `src/sense.cpp` (the ball counts as far when at most one 38 kHz port sees it) will need retuning, because more of them will see a far ball.
