from maix import camera, image, app, time, uart, pinmap, err
import math
import struct
from time import perf_counter  # Python's own clock (time above is maix's), for the per-step timing

SHOW_EVERY = 0          # draw what the camera sees on its screen (and in MaixVision)
                        # every Nth frame, 0 = never. Costs some fps: the fps on
                        # screen is what you get with it on
VIEW = "goals"          # "goals": the picture with each goal's outline. "raw": the
                        # picture alone (for screenshots to tune thresholds from).
                        # "yellow" or "blue": white wherever a pixel passes that
                        # colour's thresholds
PRINT = True            # print fps, colour lock, both goals and the UART count
                        # to the console with each status message
LOCK_COLOURS = True     # freeze exposure and gain after the warm-up, so the LAB
                        # thresholds see the same brightness all game
MAX_EXPOSURE_US = 16000 # longest exposure it locks: the sensor runs at most 60 fps
                        # (16.7 ms a frame), and a longer exposure stretches the frame
                        # (33 ms, auto exposure's pick in a dim room, means 30 fps at
                        # most). Gain is raised to keep the brightness, so the picture
                        # gets noisier. None: lock what auto exposure picked
WHITE_BALANCE = None    # None: white balance stays automatic. The camera reports its
                        # automatic gains as [0, 0, 0, 0], so they can't be read and
                        # frozen (setting those made the picture black). Or fixed gains
                        # [r, gr, gb, b], each 0-1: Sipeed suggests starting from
                        # [0.134, 0.0625, 0.0625, 0.1239] on MaixCAM. Retune the
                        # colour thresholds after changing this
WARMUP_FRAMES = 60      # frames of auto exposure / white balance before locking

YELLOW_LAB = [50, 72, -29, 5, 36, 68]
BLUE_LAB = [20, 50, -11, 18, -70, -15]  # 2026-11-21: L floor 28 -> 20 and b top -18
                        # -> -15 for the goal's shaded side (median L 27 in that
                        # picture; 28 caught only a quarter of the goal and read it
                        # 20 deg off). Black walls stay out on b (-1 to -13).
                        # 2026-11-14: widened from [31, 46, -11, 14, -46, -20] to
                        # take in the goal's most saturated blue

WIDTH, HEIGHT = 320, 240
CENTER_X = 156          # checked on the 2026-11-21 picture: the robot's reflection
CENTER_Y = 120          # is centred at (155.6, 120.2), the field's edge at (155.1, 122.0)
R_MIN = 37              # the robot's reflection ends at r 34
R_MAX = 100             # how far out goals are looked for. 2026-11-21 picture: the
                        # field's edge sits at r ~93 all round and the mirror ends
                        # at r ~99 (left) to ~120 (right), red housing beyond, so
                        # goals stay inside 100. (Was 125 for the 2026-11-14
                        # mirror view, which reached past the top of the picture;
                        # on this one it took in the housing, where a false
                        # yellow showed up at the left edge)
ROI = (max(CENTER_X - R_MAX, 0), max(CENTER_Y - R_MAX, 0),
       min(CENTER_X + R_MAX, WIDTH) - max(CENTER_X - R_MAX, 0),
       min(CENTER_Y + R_MAX, HEIGHT) - max(CENTER_Y - R_MAX, 0))  # kept inside the picture

# find_blobs cost knobs
X_STRIDE = 2            # seed search step (2/2 halves the scan vs 2/1 default)
Y_STRIDE = 2
MIN_PIXELS = 8          # raising this (e.g. 30) drops speckle before Python sees it
SHAPE_RAYS = 5          # rays across each goal to find its inner and outer edge
RAY_STEP = 1            # pixels between the points tested along a ray, then back
                        # to the exact edge. 1 tests every pixel. 2 halves the
                        # points (the ray scan is most of the goals step), but
                        # skips over a part 1 pixel thick: on made-up goals with
                        # a clean edge the radius came out different in ~1% of
                        # them, with a speckled edge (5% holes) in ~3%, by up to
                        # 8 px (2026-11-22). Try 2 if the fps matters more

# Link to the act Teensy: the same framing as the sense board's, see
# include/ball_link.h in Teensy4.1-RCJ2027. The camera sends on its own, a
# GOALS message after every frame and a status every STATUS_MS; it never
# waits for a request. A19 (TX) goes to the Teensy's RX3 (pin 15).
UART_PINS = {"A19": "UART1_TX", "A18": "UART1_RX"}
UART_DEVICE = "/dev/ttyS1"
UART_BAUD = 115200      # ball_link::CAMERA_BAUD
CAMERA_PROTOCOL = 1     # ball_link::CAMERA_PROTOCOL
MSG_GOALS = 4
MSG_CAMERA_STATUS = 5
MSG_GOAL_SPANS = 9      # each goal's two ends, sent after every GOALS message
STATUS_MS = 500

# UART first, before the camera's warm-up: the TX pin is only a UART (idle
# high) once this runs. Until then the line is dead or noisy, and the act board
# just waits for the first good message, which comes after the warm-up.
for pin, func in UART_PINS.items():
    err.check_raise(pinmap.set_pin_function(pin, func),
                    "Failed to set pin %s to %s" % (pin, func))
ser = uart.UART(UART_DEVICE, UART_BAUD)
uart_sent = 0           # messages the UART took whole
uart_failed = 0         # messages it refused or cut short

# camera: flips done in the driver, max fps
cam = camera.Camera(WIDTH, HEIGHT, image.Format.FMT_RGB888, fps=80)
cam.hmirror(True)
cam.vflip(True)
cam.skip_frames(WARMUP_FRAMES)
exposure_locked = False
white_balance_locked = False


def brightness():
    return cam.read().get_statistics().l_mean()  # mean L (0-100) of a fresh frame


def back_to_auto():
    cam.exp_mode(camera.AeMode.Auto)
    cam.awb_mode(camera.AwbMode.Auto)


def lock_colours():
    # Freezes exposure and gain where auto exposure settled, and white balance
    # at WHITE_BALANCE if set. Returns (exposure locked, white balance locked).
    before = brightness()
    exposure, gain = cam.exposure(), cam.gain()
    exposure_ok = exposure > 0 and gain > 0
    if exposure_ok:
        if MAX_EXPOSURE_US and exposure > MAX_EXPOSURE_US:
            gain = int(gain * exposure / MAX_EXPOSURE_US)  # the same light in a shorter time
            exposure = MAX_EXPOSURE_US
        cam.exp_mode(camera.AeMode.Manual)
        cam.exposure(exposure)
        cam.gain(gain)
    else:
        print("exposure %d us, gain %d can't be right: exposure stays automatic" % (exposure, gain))
    if WHITE_BALANCE:
        cam.set_wb_gain(WHITE_BALANCE)  # also turns auto white balance off
    cam.skip_frames(5)
    after = brightness()
    if (exposure_ok or WHITE_BALANCE) and after < before / 2:
        # Something it set doesn't suit this camera: never run with a dark picture
        back_to_auto()
        print("locking made the picture dark (brightness %d -> %d): back to automatic"
              % (before, after))
        return False, False
    print("exposure %s (%d us, gain %d), white balance %s, brightness %d -> %d"
          % ("locked" if exposure_ok else "auto", exposure, gain,
             WHITE_BALANCE if WHITE_BALANCE else "auto", before, after))
    return exposure_ok, bool(WHITE_BALANCE)


if LOCK_COLOURS:
    try:
        exposure_locked, white_balance_locked = lock_colours()
    except Exception as e:  # keep going on automatic rather than stop
        print("colour lock failed, back to automatic:", e)
        try:
            back_to_auto()
        except Exception:
            pass

if SHOW_EVERY:
    from maix import display
    disp = display.Display()

WHITE = image.Color.from_rgb(255, 255, 255)
GREEN = image.Color.from_rgb(0, 255, 0)
RED = image.Color.from_rgb(255, 0, 0)


def _crc8_table():
    # CRC-8, polynomial 0x07, the same as ball_link::crc8, one byte at a time
    table = []
    for byte in range(256):
        crc = byte
        for _ in range(8):
            crc = ((crc << 1) ^ 0x07) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
        table.append(crc)
    return table


CRC8_TABLE = _crc8_table()


def crc8(data):
    crc = 0
    for b in data:
        crc = CRC8_TABLE[crc ^ b]
    return crc


def frame(msg_type, sequence, payload):
    # AA 55, type, length, sequence, payload, CRC-8 of type through payload
    body = bytes([msg_type, len(payload), sequence & 0xFF]) + payload
    return b"\xAA\x55" + body + bytes([crc8(body)])


def send(message):
    # write() returns how many bytes it took, below 0 on an error
    global uart_sent, uart_failed
    if ser.write(message) == len(message):
        uart_sent += 1
    else:
        uart_failed += 1


def hundredths(value, top):
    return max(0, min(int(round(value * 100)), top))


def point_radius(x, y):
    return math.hypot(x - CENTER_X, y - CENTER_Y)


def angle_diff(a, b):
    return abs((a - b + math.pi) % (2 * math.pi) - math.pi)


# A blob as the main loop hands it on: its numbers read out of the camera's
# blob object once, (x, y, w, h, cx, cy, pixels). Asking the object each time
# was ~25 calls a blob every frame
BX, BY, BW, BH, BCX, BCY, BPIXELS = range(7)


def merge_goal_parts(blobs):
    parts = []
    for b in blobs:
        r = point_radius(b[BCX], b[BCY])
        if not (R_MIN <= r <= R_MAX):
            continue
        parts.append((b, r, math.atan2(b[BCY] - CENTER_Y, b[BCX] - CENTER_X)))
    if not parts:
        return None

    main_b, main_r, main_a = max(parts, key=lambda p: p[0][BPIXELS])
    group = [b for b, r, a in parts
             if abs(r - main_r) < 18 and angle_diff(a, main_a) < math.radians(45)]
    if not group:
        group = [main_b]

    # The goal's middle: its pixels' centre, weighted by size both ways. (The
    # middle of its bounding box across pulled a goal seen at a diagonal round
    # towards the box's corner: about 3 deg off far away, 9 deg close up.)
    total = sum(b[BPIXELS] for b in group)
    cx = sum(b[BCX] * b[BPIXELS] for b in group) // total
    cy = sum(b[BCY] * b[BPIXELS] for b in group) // total
    return {"cx": int(cx), "cy": int(cy), "pixels": total, "group": group, "main_a": main_a}


def corner_angles(goal):
    # The goal's angular span from its blobs' bounding-box corners: a little
    # wide, so only the window measure_shape looks in
    main_deg = math.degrees(goal["main_a"])
    rels = []
    for b in goal["group"]:
        for px in (b[BX], b[BX] + b[BW]):
            for py in (b[BY], b[BY] + b[BH]):
                a = math.degrees(math.atan2(py - CENTER_Y, px - CENTER_X))
                rels.append((a - main_deg + 180) % 360 - 180)
    return main_deg + min(rels), main_deg + max(rels)


# For goal_edges: 1 for a byte that passes (white), 0 for one that doesn't
_PASSES = bytes(1 if v > 127 else 0 for v in range(256))


def goal_edges(mask, row, w, h, x0, y0, mid_deg):
    # The goal's two ends, as angles round the mirror centre: (start, end) in
    # degrees, going round the way the angle grows. The act board uses them to
    # know how wide the goal looks, so how far off its middle a kick can be.
    # mask: the goal's box thresholded, 3 bytes a pixel, `row` bytes a row.
    # In each row the goal's leftmost and rightmost pixel are found (the angle
    # only goes one way along a row, so the ends are among those), all at C
    # speed: about 3 us a row. The single farthest pixel each way is left out,
    # so one stray pixel doesn't widen it. None if nothing passes.
    rels = []
    for y in range(h):
        line = mask[y * row:y * row + 3 * w:3].translate(_PASSES)
        first = line.find(1)
        if first < 0:
            continue
        dy = y0 + y - CENTER_Y
        for x in (first, line.rfind(1)):
            a = math.degrees(math.atan2(dy, x0 + x - CENTER_X))
            rels.append((a - mid_deg + 180) % 360 - 180)
    if not rels:
        return None
    rels.sort()
    drop = 1 if len(rels) >= 8 else 0
    return (mid_deg + rels[drop]) % 360, (mid_deg + rels[-1 - drop]) % 360


def measure_shape(img, goal, threshold, detail):
    # A goal shows up as an arc round the mirror centre, so its bounding box
    # and the centre of its pixels are the wrong shape to measure it by: a box
    # corner can sit far inside the arc, and the centre of an arc lies inside
    # it. This reads the goal's own pixels instead, along rays from the mirror
    # centre: its inner and outer edge (the median over SHAPE_RAYS rays across
    # it) and the angles where it starts and ends, along the middle of the band.
    # Returns (start deg, end deg, inner radius, outer radius), None if no ray hits.
    # Only the inner radius goes to the act board, so the rest is left out
    # (None) at detail 0. Detail 1 adds the outer radius (for the printed
    # status), 2 the angles too (for drawing). Each point tested costs ~0.07 ms
    # of Python here, and
    # measuring all of it every frame took ~42 ms, the camera to 19 fps
    # (2026-11-22; main_full_shape.py is that version)
    group = goal["group"]
    x0 = max(min(b[BX] for b in group) - 1, 0)
    y0 = max(min(b[BY] for b in group) - 1, 0)
    x1 = min(max(b[BX] + b[BW] for b in group) + 1, WIDTH)
    y1 = min(max(b[BY] + b[BH] for b in group) + 1, HEIGHT)
    w, h = x1 - x0, y1 - y0
    # The box, white where it passes the threshold, read out once as bytes (3
    # a pixel, R first). A get_pixel call for each pixel instead held this
    # step to ~85 ms a frame, the camera to 10 fps (2026-11-22)
    t = perf_counter()
    mask = bytes(img.crop(x0, y0, w, h).binary([threshold]).to_bytes())
    spent["mask"] += perf_counter() - t
    row = len(mask) // h  # bytes a row
    goal["edges"] = goal_edges(mask, row, w, h, x0, y0, math.degrees(
        math.atan2(goal["cy"] - CENTER_Y, goal["cx"] - CENTER_X)))

    def unit(deg):
        a = math.radians(deg)
        return math.cos(a), math.sin(a)

    def passes(r, c, s):
        x = int(CENTER_X + r * c + 0.5) - x0
        y = int(CENTER_Y + r * s + 0.5) - y0
        return 0 <= x < w and 0 <= y < h and mask[y * row + 3 * x] > 127

    # Only the radii the box spans: from its nearest point to the centre out
    # to its farthest corner. Rays never find the goal outside it
    near = math.hypot(max(x0 - CENTER_X, 0, CENTER_X - x1), max(y0 - CENTER_Y, 0, CENTER_Y - y1))
    far = max(math.hypot(x - CENTER_X, y - CENTER_Y) for x in (x0, x1) for y in (y0, y1))
    r_lo, r_hi = max(R_MIN, int(near)), min(R_MAX, int(far) + 1)

    a_lo, a_hi = corner_angles(goal)
    inner, outer = [], []
    for k in range(SHAPE_RAYS):
        c, s = unit(a_lo + (a_hi - a_lo) * (k + 0.5) / SHAPE_RAYS)
        # Outwards to the first pixel that passes: passes() written out, this
        # loop is where the time goes. A ray through a gap (a robot in front)
        # finds nothing
        for r in range(r_lo, r_hi + 1, RAY_STEP):
            x = int(CENTER_X + r * c + 0.5) - x0
            y = int(CENTER_Y + r * s + 0.5) - y0
            if 0 <= x < w and 0 <= y < h and mask[y * row + 3 * x] > 127:
                while r > r_lo and passes(r - 1, c, s):  # back to where it starts
                    r -= 1
                inner.append(r)
                if detail:  # and back in from the far end to the last one
                    outer.append(next(q for q in range(r_hi, r - 1, -1) if passes(q, c, s)))
                break
    if not inner:
        return None
    inner.sort()
    r_in = inner[len(inner) // 2]
    if not detail:
        return None, None, r_in, None
    outer.sort()
    r_out = outer[len(outer) // 2]
    if detail < 2:
        return None, None, r_in, r_out

    r_mid = (r_in + r_out) / 2
    on_arc = [d for d in (a_lo - 3 + i for i in range(int(a_hi - a_lo) + 7))
              if passes(r_mid, *unit(d))]
    a_start, a_end = (on_arc[0], on_arc[-1]) if on_arc else (a_lo, a_hi)
    return a_start, a_end, r_in, r_out


class Goal:
    # What the camera measured this frame, unsmoothed: the act board filters
    # if it wants to
    def __init__(self, name, color, threshold):
        self.name = name
        self.color = color
        self.threshold = threshold
        self.seen = False
        self.direction = 0.0  # degrees around the camera image
        self.radius = 0.0     # pixels from the mirror centre to the goal's inner
                              # edge (its bottom, nearest the robot), higher = farther
        self.outer = 0.0      # and to its outer edge
        self.pixels = 0
        self.start = 0.0      # its two ends, degrees around the camera image, going
        self.end = 0.0        # round the way the angle grows (goal_edges)
        self.best = None
        self.shape = None     # (start deg, end deg, inner, outer) for drawing

    def update(self, blobs, img, detail):
        # detail 1: also the outer edge, for a frame that's printed. 2: and the
        # outline, for one that's drawn. Otherwise they keep what they had
        self.best = merge_goal_parts(blobs)
        self.seen = self.best is not None
        if self.seen:
            cx, cy = self.best["cx"], self.best["cy"]
            self.direction = math.degrees(math.atan2(cy - CENTER_Y, cx - CENTER_X)) % 360
            shape = measure_shape(img, self.best, self.threshold, detail)
            if shape:
                self.radius = shape[2]
            else:  # shouldn't happen (its blobs are there): fall back on the centre
                self.radius = point_radius(cx, cy)
            if detail:
                self.outer = shape[3] if shape else self.radius
            if detail == 2:
                self.shape = shape
            self.pixels = self.best["pixels"]
            self.start, self.end = self.best.get("edges") or (self.direction, self.direction)

    def span_payload(self):
        # start, end: 4 bytes, little-endian (both 0 while it isn't seen)
        if not self.seen:
            return struct.pack("<HH", 0, 0)
        return struct.pack("<HH", hundredths(self.start, 35999), hundredths(self.end, 35999))

    def payload(self):
        # flags, direction, radius, pixels: 7 bytes, little-endian
        return struct.pack("<BHHH", 1 if self.seen else 0,
                           hundredths(self.direction, 35999),
                           hundredths(self.radius, 0xFFFF),
                           min(self.pixels, 0xFFFF))

    def describe(self):
        if not self.seen:
            return "%s none" % self.name
        return "%s %5.1f deg (%.0f wide) r%3.0f-%3.0f px%d" % (
            self.name, self.direction, (self.end - self.start) % 360, self.radius, self.outer, self.pixels)

    def draw(self, img):
        if not self.best:
            return
        if self.shape:
            draw_sector(img, self.shape, self.color, 2)
        x, y = polar_xy(self.radius, self.direction)  # where the direction meets the inner edge
        img.draw_line(CENTER_X, CENTER_Y, x, y, WHITE, 1)
        for deg in (self.start, self.end):  # its two ends as sent (goal_edges)
            x1, y1 = polar_xy(self.radius - 6, deg)
            x2, y2 = polar_xy(self.radius + 6, deg)
            img.draw_line(x1, y1, x2, y2, WHITE, 1)
        img.draw_cross(x, y, self.color, 8, 2)


def polar_xy(r, deg):
    a = math.radians(deg)
    return int(CENTER_X + r * math.cos(a)), int(CENTER_Y + r * math.sin(a))


def draw_arc(img, r, a_start, a_end, color, thickness=1, step=4):
    a = a_start
    prev = polar_xy(r, a)
    while a < a_end:
        a = min(a + step, a_end)
        cur = polar_xy(r, a)
        img.draw_line(prev[0], prev[1], cur[0], cur[1], color, thickness)
        prev = cur


def draw_sector(img, sector, color, thickness=2):
    a_start, a_end, r_in, r_out = sector
    draw_arc(img, r_in, a_start, a_end, color, thickness)
    draw_arc(img, r_out, a_start, a_end, color, thickness)
    for deg in (a_start, a_end):
        x1, y1 = polar_xy(r_in, deg)
        x2, y2 = polar_xy(r_out, deg)
        img.draw_line(x1, y1, x2, y2, color, thickness)


def show(img):
    # Shapes only, no text (the numbers go to the console). What to check: the
    # green circle sits on the robot's edge and the red one on the mirror's
    # outer edge, the cross on its centre, and each goal's outline hugs it
    if VIEW == "raw":
        disp.show(img)
        return
    if VIEW in ("yellow", "blue"):
        img = img.binary([YELLOW_LAB if VIEW == "yellow" else BLUE_LAB])
    img.draw_circle(CENTER_X, CENTER_Y, R_MIN, GREEN, 1)
    img.draw_circle(CENTER_X, CENTER_Y, R_MAX, RED, 1)
    img.draw_cross(CENTER_X, CENTER_Y, WHITE, 8, 1)
    for g in goals:
        g.draw(img)
    disp.show(img)


yellow = Goal("yellow", image.Color.from_rgb(255, 255, 0), YELLOW_LAB)
blue = Goal("blue", image.Color.from_rgb(0, 128, 255), BLUE_LAB)
goals = [yellow, blue]  # payload order: ball_link::GOAL_YELLOW, GOAL_BLUE

goals_sequence = 0
status_sequence = 0
last_status = time.ticks_ms()
frames = 0
fps = 0.0
# Where each frame's time goes, printed with the fps (ms per frame):
#   wait   cam.read(): waiting for the sensor. About the exposure time when
#          the exposure is what limits the fps
#   blobs  find_blobs
#   mask   cutting each goal's box out of the picture and thresholding it
#   goals  the rest of merging each goal's blobs and measuring its shape (Python)
#   send   the UART message, and the status message and print every STATUS_MS
#   show   drawing and showing the picture (SHOW_EVERY)
STEPS = ("wait", "blobs", "mask", "goals", "send", "show")
spent = dict.fromkeys(STEPS, 0.0)  # seconds in each step since the last status
blob_count = 0                     # blobs find_blobs returned since the last status

while not app.need_exit():
    t0 = perf_counter()
    img = cam.read()
    if img is None:
        continue
    frames += 1
    t1 = perf_counter()

    # both colours in one call; code() says which threshold matched (1 = yellow,
    # 2 = blue). Each colour is still its own scan inside, so the saving is the
    # strides: they set how densely to search for blob seeds. Once a seed is
    # found the blob is filled completely, so pixel counts stay exact; only
    # blobs thinner than the stride can be missed, and a goal is never that thin.
    blobs = img.find_blobs([YELLOW_LAB, BLUE_LAB], roi=ROI, merge=False,
                           x_stride=X_STRIDE, y_stride=Y_STRIDE,
                           area_threshold=MIN_PIXELS, pixels_threshold=MIN_PIXELS)
    yb, bb = [], []
    for b in blobs:
        (yb if b.code() & 1 else bb).append(
            (b.x(), b.y(), b.w(), b.h(), b.cx(), b.cy(), b.pixels()))
    blob_count += len(blobs)
    t2 = perf_counter()
    # More of the shape only for a frame that's drawn or printed: with PRINT on
    # that's a slower frame twice a second
    shown = SHOW_EVERY and (goals_sequence + 1) % SHOW_EVERY == 0
    status_due = time.ticks_ms() - last_status >= STATUS_MS
    detail = 2 if shown else 1 if PRINT and status_due else 0
    mask_before = spent["mask"]
    yellow.update(yb, img, detail)  # before anything is drawn on img
    blue.update(bb, img, detail)
    t3 = perf_counter()

    # straight out after every frame: nothing to ask, nothing to wait for
    send(frame(MSG_GOALS, goals_sequence, b"".join(g.payload() for g in goals)))
    send(frame(MSG_GOAL_SPANS, goals_sequence, b"".join(g.span_payload() for g in goals)))
    goals_sequence += 1

    if status_due:
        now = time.ticks_ms()
        fps = frames * 1000 / (now - last_status)
        timing = "  ".join("%s %.1f" % (k, spent[k] * 1000 / frames) for k in STEPS)
        blobs_per_frame = blob_count / frames
        spent = dict.fromkeys(STEPS, 0.0)
        blob_count = 0
        frames = 0
        last_status = now
        flags = (1 if exposure_locked else 0) | (2 if white_balance_locked else 0)
        status = bytes([CAMERA_PROTOCOL, min(int(round(fps)), 255), flags])
        send(frame(MSG_CAMERA_STATUS, status_sequence, status))
        status_sequence += 1
        if PRINT:
            print("%.0f fps  ms/frame: %s  blobs/frame %.0f  exp %s  wb %s  %s  uart sent %d failed %d" % (
                fps, timing, blobs_per_frame, "locked" if exposure_locked else "AUTO",
                "locked" if white_balance_locked else "auto",
                "  ".join(g.describe() for g in goals), uart_sent, uart_failed))
    t4 = perf_counter()

    if shown:
        show(img)
    t5 = perf_counter()
    spent["wait"] += t1 - t0
    spent["blobs"] += t2 - t1
    spent["goals"] += t3 - t2 - (spent["mask"] - mask_before)
    spent["send"] += t4 - t3
    spent["show"] += t5 - t4
