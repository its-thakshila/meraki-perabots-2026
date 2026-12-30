"""Section 3 - The Battle of the Two Guardians.

1. Clues -> piece positions through the Lo Shu magic square (rows/cols/diagonals = 15):
       far row    2 9 4
                  7 5 3
       near row   6 1 8      (seen from the entrance; 1 = middle of the first row,
                              6 = robot's left)
   The winning cell for pieces at a and b is 15 - a - b (all 8 lines of the square are
   exactly the 8 triples of distinct 1..9 summing to 15).
2. Follow the line to the collection point, pick the piece of our side.
3. Plan a route along the grid lines to a standing point next to the winning cell,
   checking that neither the robot nor the carried piece sweeps over another piece
   while turning, place the piece, leave the board and stop on END.

Board geometry comes from the final-round rulebook (40 cm x 30 cm cells, 2 cm lines,
collection points 30 cm either side of the junction).
"""

import heapq
import math

import perabot_hal as hw
from motion import LINE_X, TCS_X, wrap
from perception import classify_color, line_offset

# ---- arena geometry (rulebook figure 1, arena frame) ------------------------------
ENTRY_LINE_X = 2.21                  # line from the maze exit, runs along +y
CORNER_Y = 3.05                      # it turns towards the board here
JUNCTION_X = 1.97                    # T-junction with the two collection points
COLLECT_DY = 0.30
X_LINES = (1.63, 1.23, 0.83, 0.43)   # board lines running along y (constant x)
Y_LINES = (2.60, 2.90, 3.20, 3.50)   # board lines running along x (constant y)
BOARD_ENTRY = (1.63, 3.05)
BOARD_EXIT = (0.43, 3.05)
END_X = 0.131
CELL_X = (1.43, 1.03, 0.63)          # near, middle, far row
CELL_Y = (2.75, 3.05, 3.35)          # robot's left (-y) .. right (+y) when entering
MAGIC = ((6, 1, 8), (7, 5, 3), (2, 9, 4))

PIECE_R = 0.036                      # bounding circle of a 50 mm cube
BODY_R = 0.092                       # robot swept radius below piece height; with the claw at CARRY its low
                                     # parts (paddle, finger tips) lie inside the carried piece's circle
CARRY_X = 0.121                      # piece centre ahead of the axle while carried (carriage up 10 deg)
PLACE_X = 0.110                      # ... once the claw is lowered to release it (paddle face at x 85)
SERVO_LOWER = 18.0                   # place: lower to here slowly, THEN open (else the jaws open mid-air)
RAMP_UP = 40.0                       # deg/s from GRIP to CARRY (a step makes the carriage bounce)
RAMP_DOWN = 25.0                     # deg/s from CARRY to SERVO_LOWER

LINE_SPEED = 0.18
H_E, H_N, H_W, H_S = 0.0, math.pi / 2, math.pi, -math.pi / 2


def cell_xy(pos):
    for r, row in enumerate(MAGIC):
        if pos in row:
            return CELL_X[r], CELL_Y[row.index(pos)]
    raise ValueError(pos)


def solve(clues):
    """clues: dict blue, green, right, left -> plan dict (or reason it failed)."""
    b, g, rt, lt = clues["blue"], clues["green"], clues["right"], clues["left"]
    pieces = {"cylinder_1": b, "cube_1": g, "cylinder_2": rt, "cube_2": lt}
    side = "blue" if b > g else "green"
    plan = {"pieces": pieces, "side": side, "win": None, "ok": False}
    if len(set(pieces.values())) != 4 or not all(1 <= v <= 9 for v in pieces.values()):
        plan["reason"] = "clues do not give 4 distinct positions 1..9 - inspect the board"
        return plan
    a, c = (b, rt) if side == "blue" else (g, lt)
    win = 15 - a - c
    if not (1 <= win <= 9) or win in pieces.values():
        plan["reason"] = f"no winning cell for {side} ({a}+{c})"
        return plan
    plan.update(win=win, ok=True)
    return plan


# ---------------------------------------------------------------------- route planner
XS = (1.63, 1.43, 1.23, 1.03, 0.83, 0.63, 0.43)
YS = (2.60, 2.75, 2.90, 3.05, 3.20, 3.35, 3.50)


def _on_x_line(x):
    return any(abs(x - v) < 1e-6 for v in X_LINES)


def _on_y_line(y):
    return any(abs(y - v) < 1e-6 for v in Y_LINES)


def _nodes():
    return [(x, y) for x in XS for y in YS if _on_x_line(x) or _on_y_line(y)]


def _neighbours(n):
    x, y = n
    i, j = XS.index(x), YS.index(y)
    out = []
    if _on_y_line(y):                      # move along x
        for di in (-1, 1):
            if 0 <= i + di < len(XS):
                out.append(((XS[i + di], y), H_W if XS[i + di] < x else H_E))
    if _on_x_line(x):                      # move along y
        for dj in (-1, 1):
            if 0 <= j + dj < len(YS):
                out.append(((x, YS[j + dj]), H_N if YS[j + dj] > y else H_S))
    return out


def _turn_clear(node, h0, h1, pieces, carrying):
    """True if turning in place at node from h0 to h1 hits no piece."""
    d = wrap(h1 - h0)
    for k in range(13):
        th = h0 + d * k / 12
        for (px, py) in pieces:
            if math.hypot(px - node[0], py - node[1]) < BODY_R + PIECE_R:
                return False
            if carrying:
                cx = node[0] + CARRY_X * math.cos(th)
                cy = node[1] + CARRY_X * math.sin(th)
                if math.hypot(px - cx, py - cy) < 2 * PIECE_R + 0.01:
                    return False
    return True


def plan_route(start, h_start, goal, h_goal, pieces, carrying):
    """Dijkstra over (node, heading). Returns list of (node, heading) waypoints."""
    pq = [(0.0, start, h_start, [(start, h_start)])]
    best = {}
    while pq:
        cost, n, h, path = heapq.heappop(pq)
        key = (n, round(h, 3))
        if key in best:
            continue
        best[key] = cost
        if n == goal:
            if abs(wrap(h - h_goal)) < 1e-3:
                return path
            if _turn_clear(n, h, h_goal, pieces, carrying):
                return path + [(n, h_goal)]
        for m, hm in _neighbours(n):
            turn = abs(wrap(hm - h))
            if turn > 1e-3 and not _turn_clear(n, h, hm, pieces, carrying):
                continue
            c = cost + math.hypot(m[0] - n[0], m[1] - n[1]) + 0.25 * (turn / (math.pi / 2))
            heapq.heappush(pq, (c, m, hm, path + [(m, hm)]))
    return None


def standing_points(pos):
    """(node, heading facing the cell, forward distance to put the piece on the centre)."""
    cx, cy = cell_xy(pos)
    out = []
    for dy, h in ((0.15, H_S), (-0.15, H_N)):
        out.append(((cx, round(cy + dy, 2)), h, 0.15 - PLACE_X))
    for dx, h in ((0.20, H_W), (-0.20, H_E)):
        out.append(((round(cx + dx, 2), cy), h, 0.20 - PLACE_X))
    return out


# ---------------------------------------------------------------------- execution
JUNCTION_BITS = 4        # a 2 cm line lights 2-3 of the 10 mm-pitch sensors; 4+ = corner/crossing
LINE_KP = 22.0           # rad/s of turn per metre of line offset
LOST_LIMIT = 0.05        # metres driven without seeing the line before we stop and search


class Section3:
    """Line-based navigation: every stop and turn is triggered by what the line sensors
    see (corners, crossings, end of line) or by the back-stop switch. Encoder distance
    is only a safety limit and is used for the short final moves (<= 20 cm) that have
    no line event; the pose is snapped to the known line coordinates at each event."""

    def __init__(self, bot, log):
        self.bot = bot
        self.hal = bot.hal
        self.log = log

    # ------------------------------------------------------------ primitives
    def _snap_heading(self, h):
        """Centre sensor on a straight line: slowly remove gyro drift."""
        if abs(wrap(self.bot.th - h)) < math.radians(6):
            self.bot.th = wrap(self.bot.th + 0.05 * wrap(h - self.bot.th))

    def reacquire(self, heading):
        """Rotate a little either way until the line is under the middle of the array."""
        bot, hal = self.bot, self.hal
        if any(hal.line_bits()[1:5]):
            return True
        for sweep in (math.radians(45), -math.radians(45)):
            target = wrap(heading + sweep)
            t_end = hal.time() + 2.0
            while hal.time() < t_end:
                if any(hal.line_bits()[1:5]):
                    bot.stop(0.05)
                    return True
                err = wrap(target - bot.th)
                if abs(err) < math.radians(2):
                    break
                bot.set_vw(0.0, math.copysign(1.3, err))
                bot.tick()
        bot.turn_to(heading)
        self.log(f"S3: WARNING line not found around heading {math.degrees(heading):.0f}")
        return False

    def follow(self, heading, max_dist, speed=LINE_SPEED, ignore=0.06, stop_fn=None):
        """Follow the line. Returns 'junction', 'lost', 'stop' or 'distance'."""
        bot, hal = self.bot, self.hal
        x0, y0 = bot.x, bot.y
        lost_at = None
        seen = 0
        result = "distance"
        while True:
            d = math.hypot(bot.x - x0, bot.y - y0)
            if d >= max_dist:
                break
            if stop_fn and stop_fn():
                result = "stop"
                break
            bits = hal.line_bits()
            if sum(bits) >= JUNCTION_BITS and d > ignore:
                seen += 1
                if seen >= 2:
                    result = "junction"
                    break
            else:
                seen = 0
            off = line_offset(bits)
            if off is None:
                lost_at = d if lost_at is None else lost_at
                if d - lost_at > LOST_LIMIT:
                    result = "lost"
                    break
                w = 3.0 * wrap(heading - bot.th)
            else:
                lost_at = None
                w = LINE_KP * off + 1.0 * wrap(heading - bot.th)
                if abs(off) < 0.008:
                    self._snap_heading(heading)
            v = min(speed, 0.08 + 1.5 * d)
            bot.set_vw(v, w)
            bot.tick()
        bot.stop(0.05)
        return result

    def to_junction(self, heading, max_dist, snap=None, ignore=0.06, count=1):
        """Follow through `count` junctions and stop with the AXLE on the last one.
        snap = ('x' or 'y', coordinate of that junction) resets the pose there."""
        bot = self.bot
        for k in range(count):
            res = self.follow(heading, max_dist, ignore=ignore if k == 0 else 0.10)
            if res != "junction":
                self.log(f"S3: WARNING expected junction, got '{res}' at est. ({bot.x:.2f},{bot.y:.2f})")
                return False
            self.log(f"S3:   junction {k + 1}/{count} at est. ({bot.x:.2f},{bot.y:.2f}) bits {self.hal.line_bits()}")
            if k < count - 1:
                bot.drive(0.04, 0.12, heading)            # step off the crossing line
        bot.drive(LINE_X, 0.10, heading)                  # sensors on the line -> axle on it
        if snap:
            if snap[0] == "x":
                bot.x = snap[1]
            else:
                bot.y = snap[1]
        return True

    def turn_onto(self, heading):
        self.bot.turn_to(heading)
        return self.reacquire(heading)

    # ------------------------------------------------------------ board route
    def go_route(self, route):
        bot = self.bot
        i = 1
        while i < len(route):
            node, h = route[i]
            if node == route[i - 1][0]:                    # pure turn at a node
                bot.turn_to(h)
                i += 1
                continue
            j = i
            while j + 1 < len(route) and route[j + 1][1] == h and route[j + 1][0] != route[j][0]:
                j += 1
            start, end = route[i - 1][0], route[j][0]
            self.turn_onto(h)
            axis = 0 if abs(math.cos(h)) > 0.5 else 1
            lines = X_LINES if axis == 0 else Y_LINES
            lo, hi = sorted((start[axis], end[axis]))
            crossings = sorted((c for c in lines
                                if lo - 0.001 < c < hi + 0.001 and abs(c - start[axis]) > 0.02),
                               key=lambda c: abs(c - start[axis]))
            if crossings:
                ok = self.to_junction(h, abs(crossings[-1] - start[axis]) + 0.12,
                                      snap=("xy"[axis], crossings[-1]), count=len(crossings))
                if not ok:
                    return False
            rest = abs(end[axis] - (bot.x, bot.y)[axis])
            if rest > 0.01:                                 # mid-segment node: short move
                self.follow(h, rest, ignore=1.0)
            if axis == 0:
                bot.y = end[1]
            else:
                bot.x = end[0]
            i = j + 1
        return True

    # ------------------------------------------------------------ claw
    def servo_ramp(self, start, end, deg_per_s):
        """Move the claw servo from start to end at a limited rate (one command per tick)."""
        n = max(1, int(abs(end - start) / deg_per_s / self.hal.dt))
        for i in range(1, n + 1):
            self.hal.servo_write(start + (end - start) * i / n)
            self.bot.tick()

    # ------------------------------------------------------------ pick
    def grab(self, side):
        """Axle on the junction: turn to our piece, lower the open claw, follow the
        collection line until the back-stop micro switch closes, grip, lift."""
        bot, hal = self.bot, self.hal
        h = H_N if side == "blue" else H_S
        self.turn_onto(h)
        hal.servo_write(hw.SERVO_OPEN)
        bot.wait(0.7)
        felt = {"yes": False}

        def touched():                      # latch: a micro switch chatters as the robot settles
            if hal.backstop_pressed():
                felt["yes"] = True
            return felt["yes"]

        res = self.follow(h, COLLECT_DY + 0.05, speed=0.09, ignore=1.0, stop_fn=touched)
        if res != "stop":
            self.log(f"S3: back-stop not reached by line following ({res}), creeping")
            bot.drive(0.05, 0.05, h, until=touched)
        if not felt["yes"]:
            self.log("S3: no piece felt - not gripping")
            return False
        bot.drive(0.01, 0.04, h)            # seat the piece firmly against the back-stop
        hal.servo_write(hw.SERVO_GRIP)
        bot.wait(0.5)
        self.servo_ramp(hw.SERVO_GRIP, hw.SERVO_CARRY, RAMP_UP)
        bot.wait(0.45)
        bot.carrying = True
        self.log(f"S3: picked {side} piece at est. ({bot.x:.3f},{bot.y:.3f})")
        return True

    # ------------------------------------------------------------ mission
    def run(self, clues):
        bot, hal = self.bot, self.hal
        plan = solve(clues)
        self.log(f"S3: clues {clues} -> pieces {plan['pieces']} side={plan['side']} win={plan['win']}")
        hal.set_led("blue", plan["side"] == "blue")
        hal.set_led("green", plan["side"] == "green")
        if not plan["ok"]:
            self.log("S3: " + plan["reason"])
            return False

        # maze exit cell (well localised) -> 30 cm through the door: the line array is
        # then on the white Section 3 floor, over the entry line
        bot.drive(0.30, 0.15, H_N)
        self.reacquire(H_N)
        self.log(f"S3: through the exit door, line bits {hal.line_bits()}")
        if not self.to_junction(H_N, 0.70, snap=("y", CORNER_Y), ignore=0.05):
            return False
        bot.x = ENTRY_LINE_X
        # corner -> collection junction
        self.turn_onto(H_W)
        if not self.to_junction(H_W, 0.40, snap=("x", JUNCTION_X)):
            return False
        bot.y = CORNER_Y
        if not self.grab(plan["side"]):
            return False

        # back to the junction WITHOUT spinning round: with the piece 12 cm ahead the robot
        # is front-heavy and slides while turning in place, so reverse along the collection
        # line (gyro heading hold) until the sensor bar reaches the main line
        face = H_N if plan["side"] == "blue" else H_S
        # (the blue/green collection squares read as "dark" to the IR line sensors, so
        # junction signals are ignored until the sensor bar has backed off the square)
        crossing = lambda: sum(hal.line_bits()) >= JUNCTION_BITS
        x0, y0 = bot.x, bot.y
        past_square = lambda: math.hypot(bot.x - x0, bot.y - y0) > 0.10 and crossing()
        bot.drive(-0.45, 0.10, face, until=past_square)
        if not crossing():
            self.log("S3: WARNING main line not found while reversing")
            return False
        bot.drive(LINE_X, 0.08, face)                     # axle onto the junction
        bot.x, bot.y = JUNCTION_X, CORNER_Y
        self.turn_onto(H_W)
        if not self.to_junction(H_W, 0.50, snap=("x", BOARD_ENTRY[0])):
            return False
        bot.y = BOARD_ENTRY[1]
        self.log(f"S3: at the board entry {BOARD_ENTRY}")

        pieces = [cell_xy(p) for p in plan["pieces"].values()]
        best = None
        for node, h_face, fwd in standing_points(plan["win"]):
            if node not in _nodes():
                continue
            route = plan_route(BOARD_ENTRY, H_W, node, h_face, pieces, True)
            if route:
                length = sum(math.hypot(b[0][0] - a[0][0], b[0][1] - a[0][1]) for a, b in zip(route, route[1:]))
                if best is None or length < best[0]:
                    best = (length, route, fwd)
        if not best:
            self.log("S3: no collision-free route to the winning cell")
            return False
        _, route, fwd = best
        self.log(f"S3: route to place at {plan['win']}: {[(n, round(math.degrees(h))) for n, h in route]}")
        if not self.go_route(route):
            return False

        # place: face the cell, push in, lower+open, back out, fold the claw
        h_face = route[-1][1]
        bot.turn_to(h_face)
        # square up on the line we stand on (it now runs across our path): back up until
        # the array sees it, so the push-in distance is measured from the line itself
        on_line = lambda: sum(hal.line_bits()) >= JUNCTION_BITS
        if not on_line():
            bot.drive(-0.10, 0.05, h_face, until=on_line)
        if on_line():
            fwd += LINE_X
        else:
            self.log("S3: WARNING could not square up on the standing line")
        bot.drive(fwd, 0.08, h_face)
        self.servo_ramp(hw.SERVO_CARRY, SERVO_LOWER, RAMP_DOWN)   # set the piece down with the tendon taut
        bot.wait(0.2)
        hal.servo_write(hw.SERVO_OPEN)
        bot.wait(0.6)
        bot.carrying = False
        px, py = bot.local(PLACE_X, 0)
        self.log(f"S3: released {plan['side']} piece for position {plan['win']} at est. ({px:.3f},{py:.3f}), "
                 f"cell centre {cell_xy(plan['win'])}")
        bot.drive(-(fwd - LINE_X if fwd > LINE_X else fwd), 0.08, h_face)
        hal.servo_write(hw.SERVO_STOW)
        bot.wait(0.6)

        # leave the board along the lines, then follow the END line onto the red zone
        pieces.append(cell_xy(plan["win"]))
        exit_route = plan_route(route[-1][0], h_face, BOARD_EXIT, H_W, pieces, False)
        self.log(f"S3: exit route {[(n, round(math.degrees(h))) for n, h in exit_route] if exit_route else None}")
        if not exit_route or not self.go_route(exit_route):
            self.log("S3: could not leave the board")
            return False
        self.turn_onto(H_W)
        seen = {"red": False}

        def on_red():
            if classify_color(hal.color_raw()) == "RED":
                seen["red"] = True
            return seen["red"]

        self.follow(H_W, 0.45, ignore=0.05, stop_fn=on_red)
        if not seen["red"]:
            bot.drive(0.12, 0.08, H_W, until=on_red)
        if seen["red"]:
            bot.x = 0.256 + TCS_X                         # colour sensor just over the END edge
            bot.drive(bot.x - END_X, 0.10, H_W)           # centre the robot on the END square
        bot.stop()
        self.log(f"S3: stopped on END (red seen: {seen['red']}) at est. x={bot.x:.3f} y={bot.y:.3f} colour {hal.color_raw()} {classify_color(hal.color_raw())}")
        return seen["red"]
