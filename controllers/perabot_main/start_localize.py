"""Find the robot's orientation and position in the START square at power-on.

The START square sits in a corner of Section 1 (rulebook figure 1), so two arena walls
are always right next to it: the long side wall (arena y = 0) and the end wall
(arena x = 2.44). The officials may put the robot down facing any way, so:

1. Coarse: read the four sonars. Exactly two ADJACENT sides see a close wall; which two
   tells which of the four 90-degree orientations the robot is in. If that is unclear
   (robot put down diagonally), turn 45 degrees and look again.
2. Fine: an HC-SR04 reports the nearest point inside its +/-15 deg cone, so turning in
   place barely changes its reading - useless for skew. Instead the robot drives 10 cm
   straight (gyro hold) away from the wall ahead/behind while the side sonar watches the
   side wall: if it is skewed by a, the side distance changes by 10 cm x sin(a). Done
   twice (the second pass refines), then it squares up and drives back.
3. Position: distance to each wall + where that sonar sits on the robot.
"""

import math

from motion import wrap

WALL_X = 2.434            # inner face of the end wall
WALL_Y = 0.006            # inner face of the side wall
NEAR = 0.20               # a sonar reading below this = a wall right next to the robot
# sonar name -> (direction relative to the body, distance of its face from the axle
# measured along that direction)
SONARS = {"front": (0.0, 0.071), "left": (math.pi / 2, 0.049),
          "rear": (math.pi, 0.071), "right": (-math.pi / 2, 0.049)}
WALL_DIRS = (0.0, -math.pi / 2)   # arena directions pointing from START into the two walls
PROBE_DIST = 0.10         # m driven along the side wall to measure the skew (at most)
PROBE_MIN = 0.04          # shorter than this the skew estimate gets too coarse
PROBE_MARGIN = 0.03       # keep this much free space ahead of the probe
PROBE_STOP = 0.05         # stop the probe if the travel-side sonar reads less
START_SIZE = 0.25         # START square in the corner (kept clear of obstacles)
BODY_HALF = (0.075, 0.0715)   # half length (sonar faces) / half width (wheels)
OVERHANG_FREE = 0.02      # placement tolerance before a candidate pose is penalised
OVERHANG_WEIGHT = 8.0     # per metre of body outside the START square
TOF_SHORT_WEIGHT = 0.25   # a ToF reading SHORTER than the predicted wall may be a cube


def _median_readings(bot, cycles=4):
    vals = {k: [] for k in SONARS}
    for _ in range(cycles):
        bot.wait(0.065)
        for k in SONARS:
            vals[k].append(bot.hal.sonar(k))
    out = {}
    for k, v in vals.items():
        v = sorted(x for x in v if x is not None)
        out[k] = v[len(v) // 2] if v else None
    return out


def _cast(x, y, ang):
    """Distance from (x, y) along ang to the arena's outer walls (Section 1 box)."""
    best = 9.0
    c, s_ = math.cos(ang), math.sin(ang)
    for wall_x in (0.006, WALL_X):
        if abs(c) > 1e-6:
            t = (wall_x - x) / c
            if t > 0:
                best = min(best, t)
    for wall_y in (WALL_Y, 1.214):
        if abs(s_) > 1e-6:
            t = (wall_y - y) / s_
            if t > 0:
                best = min(best, t)
    return best


def _coarse(readings, tofs):
    """Body heading (multiple of 90 deg, arena frame) that best explains the readings.
    Both predicted walls must be seen close; extra close readings may be cubes just
    outside the START square, so ambiguity is settled with the two diagonal ToFs: for
    each candidate their readings are predicted from the walls and compared."""
    near = {k for k, d in readings.items() if d is not None and d < NEAR}
    best = None
    for quarter in range(4):
        th = quarter * math.pi / 2
        expect = {k: w for k, (rel, _) in SONARS.items() for w in WALL_DIRS
                  if abs(wrap(th + rel - w)) < 0.1}
        if len(expect) != 2 or not set(expect) <= near:
            continue
        x = y = None
        for k, w in expect.items():
            reach = readings[k] + SONARS[k][1]
            if abs(w) < 0.1:
                x = WALL_X - reach
            else:
                y = WALL_Y + reach
        err = 0.0
        for name, (ox, oy, rel) in (("left", (0.052, 0.030, math.radians(40))),
                                    ("right", (0.052, -0.030, -math.radians(40)))):
            gx = x + ox * math.cos(th) - oy * math.sin(th)
            gy = y + ox * math.sin(th) + oy * math.cos(th)
            pred = min(1.2, _cast(gx, gy, th + rel))
            meas = 1.2 if tofs[name] is None else min(1.2, tofs[name] / 1000.0)
            # farther than the predicted wall contradicts the candidate; shorter can be a cube
            err += (meas - pred) if meas > pred else TOF_SHORT_WEIGHT * (pred - meas)
        err += 0.5 * len(near - set(expect))           # unexplained close readings
        # the robot is put down inside the START square: a pose that leaves the body
        # well outside it is unlikely (cubes next to START can fake the walls)
        hx, hy = BODY_HALF if quarter % 2 == 0 else BODY_HALF[::-1]
        over = (max(0.0, (WALL_X - START_SIZE) - (x - hx)) + max(0.0, (x + hx) - WALL_X)
                + max(0.0, WALL_Y - (y - hy)) + max(0.0, (y + hy) - (WALL_Y + START_SIZE)))
        err += OVERHANG_WEIGHT * max(0.0, over - OVERHANG_FREE)
        if best is None or err < best[0]:
            best = (err, th)
    return None if best is None else best[1]


def _facing(th):
    """Wall-facing sonars when the body heading is th (a multiple of 90 deg)."""
    return {k: w for k, (rel, _) in SONARS.items() for w in WALL_DIRS if abs(wrap(th + rel - w)) < 0.1}


def _spin_room_ok(bot):
    hal = bot.hal
    son = [hal.sonar(k) for k in SONARS]
    tof = [hal.tof("left"), hal.tof("right")]
    return all(d is None or d > 0.045 for d in son) and all(t is None or t > 60 for t in tof)


def _probe(bot, log, th_sq):
    """Robot squared (per the gyro) at th_sq. Drive along the side wall away from the
    wall ahead/behind, twice, correcting bot.th each time. Returns the first measured
    skew (rad) or None if there is no room / no usable side wall."""
    facing = _facing(th_sq)
    axial = "front" if "front" in facing else "rear" if "rear" in facing else None
    lateral = "left" if "left" in facing else "right" if "right" in facing else None
    if axial is None or lateral is None:
        return None
    away = -1 if axial == "front" else 1                   # away from the axial wall
    travel = "rear" if away < 0 else "front"
    r = _median_readings(bot, cycles=3)
    room = r[travel] if r[travel] is not None else 0.60
    if away > 0:                                           # driving forwards: diagonals too,
        for t in (bot.hal.tof("left"), bot.hal.tof("right")):   # but only hits inside the
            if t is not None:                              # robot's swept width count
                lateral_off = 0.030 + math.sin(math.radians(40)) * t / 1000.0
                if lateral_off < 0.0715 + 0.01:
                    room = min(room, 0.052 + math.cos(math.radians(40)) * t / 1000.0 - 0.071)
    dist = min(PROBE_DIST, room - PROBE_MARGIN)
    if dist < PROBE_MIN:
        log(f"START: only {room * 100:.0f} cm free towards the {travel} - no probe that way")
        return None

    def too_close():
        d = bot.hal.sonar(travel)
        return d is not None and d < PROBE_STOP

    first = None
    for _ in range(2):                                     # second pass refines the first
        d0 = _median_readings(bot, cycles=4)[lateral]
        h = bot.th
        s = bot.drive(away * dist, 0.06, h, until=too_close)   # gyro holds a straight line
        d1 = _median_readings(bot, cycles=4)[lateral]
        if d0 is None or d1 is None or abs(s) < PROBE_MIN * 0.8:
            log(f"START: skew probe stopped early (lateral {d0} -> {d1}, moved {s:.3f} m)")
            bot.turn_to(th_sq)
            bot.drive(-s, 0.06, th_sq)
            return first
        ratio = max(-0.9, min(0.9, (d1 - d0) / s))
        alpha = math.asin(-ratio) if lateral == "left" else math.asin(ratio)
        bot.th = wrap(th_sq + alpha + (bot.th - h))        # true heading at gyro h = th_sq + alpha
        first = alpha if first is None else first
        bot.turn_to(th_sq)
        bot.drive(-s, 0.06, th_sq)                         # back to where it started
    log(f"START: skew probe along the {lateral} wall over {dist * 100:.0f} cm: {math.degrees(first):+.1f} deg")
    return first


def localize_start(bot, log):
    readings = None
    th_coarse = None
    for attempt in range(8):                      # at most a full turn in 45 deg steps
        readings = _median_readings(bot)
        th_coarse = _coarse(readings, {"left": bot.hal.tof("left"), "right": bot.hal.tof("right")})
        if th_coarse is not None:
            break
        bot.turn_by(math.radians(45))
    if th_coarse is None:
        log(f"START: could not recognise the START corner (sonars {readings})")
        return False

    # Skew probe along a side wall. Obstacles may stand right outside the START square, so:
    # the probe length is limited by the free space measured first, the drive stops if
    # anything comes close, and if that direction has no room the robot turns 90 degrees
    # and probes along the OTHER wall instead. No room at all -> coarse orientation only.
    bot.th = th_coarse                                     # provisional: assume square
    skew = _probe(bot, log, th_coarse)
    if skew is None and _spin_room_ok(bot):
        for side in (1, -1):
            th_alt = wrap(th_coarse + side * math.pi / 2)
            bot.turn_to(th_alt)
            skew = _probe(bot, log, th_alt)
            bot.turn_to(th_coarse)
            if skew is not None:
                break
    if skew is None:
        log("START: no free direction for a skew probe - assuming the robot was placed square")
        skew = 0.0

    readings = _median_readings(bot, cycles=5)
    x = y = None
    facing = _facing(th_coarse)
    for k, w in facing.items():
        d = readings.get(k)
        if d is None:
            continue
        reach = d + SONARS[k][1]
        if abs(w) < 0.1:
            x = WALL_X - reach
        else:
            y = WALL_Y + reach
    if x is None or y is None:
        log(f"START: orientation found but no position fix (sonars {readings})")
        return False
    bot.set_pose(x, y, th_coarse)
    log(f"START: facing {math.degrees(th_coarse):.0f} deg (was skewed {math.degrees(skew):+.1f} deg), "
        f"position ({x:.3f}, {y:.3f}) from walls {', '.join(f'{k}={readings[k]}' for k in facing)}")
    return True
