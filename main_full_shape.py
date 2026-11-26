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


def merge_goal_parts(blobs):
    parts = []
    for b in blobs:
        r = point_radius(b.cx(), b.cy())
        if not (R_MIN <= r <= R_MAX):
            continue
        parts.append((b, r, math.atan2(b.cy() - CENTER_Y, b.cx() - CENTER_X)))
    if not parts:
        return None

    main_b, main_r, main_a = max(parts, key=lambda p: p[0].pixels())
    group = [b for b, r, a in parts
             if abs(r - main_r) < 18 and angle_diff(a, main_a) < math.radians(45)]
    if not group:
        group = [main_b]

    # The goal's middle: its pixels' centre, weighted by size both ways. (The
    # middle of its bounding box across pulled a goal seen at a diagonal round
    # towards the box's corner: about 3 deg off far away, 9 deg close up.)
    total = sum(b.pixels() for b in group)
    cx = sum(b.cx() * b.pixels() for b in group) // total
    cy = sum(b.cy() * b.pixels() for b in group) // total
    return {"cx": int(cx), "cy": int(cy), "pixels": total, "group": group, "main_a": main_a}


def corner_angles(goal):
    # The goal's angular span from its blobs' bounding-box corners: a little
    # wide, so only the window measure_shape looks in
    main_deg = math.degrees(goal["main_a"])
    rels = []
    for b in goal["group"]:
        for px in (b.x(), b.x() + b.w()):
            for py in (b.y(), b.y() + b.h()):
                a = math.degrees(math.atan2(py - CENTER_Y, px - CENTER_X))
                rels.append((a - main_deg + 180) % 360 - 180)
    return main_deg + min(rels), main_deg + max(rels)


def measure_shape(img, goal, threshold):
    # A goal shows up as an arc round the mirror centre, so its bounding box
    # and the centre of its pixels are the wrong shape to measure it by: a box
    # corner can sit far inside the arc, and the centre of an arc lies inside
    # it. This reads the goal's own pixels instead, along rays from the mirror
    # centre: its inner and outer edge (the median over SHAPE_RAYS rays across
    # it) and the angles where it starts and ends, along the middle of the band.
    # Returns (start deg, end deg, inner radius, outer radius), None if no ray hits.
    group = goal["group"]
    x0 = max(min(b.x() for b in group) - 1, 0)
    y0 = max(min(b.y() for b in group) - 1, 0)
    x1 = min(max(b.x() + b.w() for b in group) + 1, img.width())
    y1 = min(max(b.y() + b.h() for b in group) + 1, img.height())
    w, h = x1 - x0, y1 - y0
    # The box, white where it passes the threshold, read out once as bytes (3
    # a pixel, R first). A get_pixel call for each pixel instead held this
    # step to ~85 ms a frame, the camera to 10 fps (2026-11-22)
    mask = bytes(img.crop(x0, y0, w, h).binary([threshold]).to_bytes())
    row = len(mask) // h  # bytes a row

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
    radii = range(max(R_MIN, int(near)), min(R_MAX, int(far) + 1) + 1)

    a_lo, a_hi = corner_angles(goal)
    inner, outer = [], []
    for k in range(SHAPE_RAYS):
        c, s = unit(a_lo + (a_hi - a_lo) * (k + 0.5) / SHAPE_RAYS)
        found = [r for r in radii if passes(r, c, s)]
        if found:  # a ray through a gap (a robot in front) finds nothing
            inner.append(found[0])
            outer.append(found[-1])
    if not inner:
        return None
    inner.sort()
    outer.sort()
    r_in, r_out = inner[len(inner) // 2], outer[len(outer) // 2]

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
        self.best = None
        self.shape = None     # (start deg, end deg, inner, outer) for drawing

    def update(self, blobs, img):
        self.best = merge_goal_parts(blobs)
        self.seen = self.best is not None
        if self.seen:
            cx, cy = self.best["cx"], self.best["cy"]
            self.direction = math.degrees(math.atan2(cy - CENTER_Y, cx - CENTER_X)) % 360
            self.shape = measure_shape(img, self.best, self.threshold)
            if self.shape:
                self.radius, self.outer = self.shape[2], self.shape[3]
            else:  # shouldn't happen (its blobs are there): fall back on the centre
                self.radius = self.outer = point_radius(cx, cy)
            self.pixels = self.best["pixels"]

    def payload(self):
        # flags, direction, radius, pixels: 7 bytes, little-endian
        return struct.pack("<BHHH", 1 if self.seen else 0,
                           hundredths(self.direction, 35999),
                           hundredths(self.radius, 0xFFFF),
                           min(self.pixels, 0xFFFF))

    def describe(self):
        if not self.seen:
            return "%s none" % self.name
        return "%s %5.1f deg r%3.0f-%3.0f px%d" % (self.name, self.direction, self.radius,
                                                  self.outer, self.pixels)

    def draw(self, img):
        if not self.best:
            return
        if self.shape:
            draw_sector(img, self.shape, self.color, 2)
        x, y = polar_xy(self.radius, self.direction)  # where the direction meets the inner edge
        img.draw_line(CENTER_X, CENTER_Y, x, y, WHITE, 1)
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
#   goals  merging each goal's blobs and measuring its shape (Python)
#   send   the UART message, and the status message and print every STATUS_MS
#   show   drawing and showing the picture (SHOW_EVERY)
STEPS = ("wait", "blobs", "goals", "send", "show")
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
        (yb if b.code() & 1 else bb).append(b)
    blob_count += len(blobs)
    t2 = perf_counter()
    yellow.update(yb, img)  # before anything is drawn on img
    blue.update(bb, img)
    t3 = perf_counter()

    # straight out after every frame: nothing to ask, nothing to wait for
    send(frame(MSG_GOALS, goals_sequence, b"".join(g.payload() for g in goals)))
    goals_sequence += 1

    now = time.ticks_ms()
    if now - last_status >= STATUS_MS:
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

    if SHOW_EVERY and goals_sequence % SHOW_EVERY == 0:
        show(img)
    t5 = perf_counter()
    spent["wait"] += t1 - t0
    spent["blobs"] += t2 - t1
    spent["goals"] += t3 - t2
    spent["send"] += t4 - t3
    spent["show"] += t5 - t4
