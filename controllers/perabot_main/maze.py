"""Section 2 - Labyrinth of Hidden Signs (execution on the physical robot).

WHAT to do next comes from maze_policy.py - a direct port of the simulation-round
controller's exploration logic (boustrophedon sweep order, frontier debt, column
checkpoints, graph-tour endgame, fixed-end routing). It reproduces the original's
visit order exactly on the simulation maze.

HOW to move is here, written for the real robot, following the original
start_maze_move() rule:
  * next cell straight ahead      -> drive forward
  * next cell directly behind     -> drive in REVERSE (no 180 degree spin; dead ends are
                                     left backwards, which also avoids hitting the walls)
  * next cell to the left/right   -> 90 degree gyro turn, then forward
During every move the side sonars keep the robot centred, and the robot squares up on
the wall at the start and end of the move when there is one.
"""

import copy
import math
from collections import deque

from maze_policy import (DIR_NAMES, ExplorationPolicy, KNOWN_END_CELL, MAZE_COLS, MAZE_ROWS,
                         cardinal_name, inside_maze, neighbor)
from motion import TCS_X
from perception import classify_color

X0, Y0, PITCH = 0.095, 1.33, 0.25
ENTRY, EXIT = (0, 0), KNOWN_END_CELL
ENTRY_DIR, EXIT_DIR = 1, 1                      # enter heading N (+y), leave through the N door
HEAD = (0.0, math.pi / 2, math.pi, -math.pi / 2)

WALL_NEAR = 0.16          # sonar reading below this = wall of this cell
SIDE_TARGET = 0.070       # side sonar reading when centred (cell 23.8 cm clear)
END_TARGET = 0.048        # front/rear sonar reading when centred against a wall
SPEED = 0.34
REVERSE_SPEED = 0.25
DECIDE_AT = 0.06          # decide the next move this far before the cell centre (rolling)
# Rolling corners (arc through the corner without stopping) are OFF: with this robot's
# ~4.7 cm per side in a cell, arriving at cruise speed with TT-motor lag carried it into the
# wall ahead before the arc built up. Stop-turn-go at corners; straight cells still roll.
ROLLING_CORNERS = False
FAR_WALL_OFFSET = 0.292   # front sonar to the NEXT cell's far wall = r + this (r: axle to centre)
TOF_SIDE_WALL_MM = 190    # diagonal ToF reading below this at the centre = side wall of the next cell
CORNER_R = 0.06           # rolling-corner arc radius (= DECIDE_AT, so the arc ends on the new axis)
CORNER_V = 0.15           # m/s through the corner
RED_TILE_EDGE_Y = 1.214   # Section 1 -> 2 red tile starts here
# Wall-slope heading fix: driving along a wall, the side distance changes by sin(true angle) per
# metre; the fitted slope over a cell gives the TRUE heading, compared with the gyro's.
SLOPE_MIN_SPAN = 0.10
SLOPE_MAX_FIX = math.radians(8)
SLOPE_GAIN = 0.5


def center(cell):
    return X0 + PITCH * (cell[0] + 0.5), Y0 + PITCH * (cell[1] + 0.5)


class Maze:
    def __init__(self, bot, log):
        self.bot = bot
        self.hal = bot.hal
        self.log = log
        self.policy = ExplorationPolicy(log=lambda m: log("S2: " + m), entry_cell=ENTRY, entry_dir=ENTRY_DIR)
        self.tiles = {}
        self.cell = ENTRY
        self.dir = ENTRY_DIR          # body heading
        self.moves = self.reverses = self.turns = 0
        self._corr_samples = []
        self._walls_used = False
        self._slope = {"l": [], "r": []}
        self._slope_last = [None, None]
        self.slope_fixes = 0
        self.heading_fixes = 0
        self.passes = 0
        self.corners = 0

    # ------------------------------------------------------------------ sensing
    def sense(self):
        hal, bot = self.hal, self.bot
        bot.stop()
        readings = {"front": [], "left": [], "right": [], "rear": []}
        bot.wait(0.07)
        for _ in range(3):
            bot.wait(0.065)
            for k in readings:
                readings[k].append(hal.sonar(k))
        rel = {"front": 0, "left": 1, "rear": 2, "right": 3}
        for k, vals in readings.items():
            d = (self.dir + rel[k]) % 4
            if not inside_maze(neighbor(self.cell, d)):
                continue
            hits = [v for v in vals if v is not None and v < WALL_NEAR]
            self.policy.set_wall(self.cell, d, len(hits) >= 2)
        colour = classify_color(hal.color_raw())
        if colour in ("BLUE", "GREEN"):
            self.tiles[self.cell] = colour
        f = [v for v in readings["front"] if v is not None]
        if f and self.policy.walls[self.cell][self.dir] is False and                 abs(sorted(f)[len(f) // 2] - FAR_WALL_OFFSET) < 0.06:
            self._peek_ahead(self.cell, self.dir, far_seen=True)
        self.policy.visited.add(self.cell)
        ws = "".join(DIR_NAMES[d] for d in range(4) if self.policy.walls[self.cell][d])
        self.log(f"S2: scan {cardinal_name(self.cell)} walls={ws or '-'} floor={colour} "
                 f"visited={len(self.policy.visited)}/36")

    # ------------------------------------------------------------------ motion
    def _side_steer(self, reverse):
        dl, dr = self.hal.sonar("left"), self.hal.sonar("right")
        dl = dl if dl is not None and dl < 0.13 else None
        dr = dr if dr is not None and dr < 0.13 else None
        if dl is not None or dr is not None:
            self._walls_used = True
        if dl is not None and dr is not None:
            e = (dl - dr) / 2
            k = -2.5 if reverse else 2.5
            corr = max(-0.25, min(0.25, k * e))
            if abs(e) < 0.012:                 # centred between two walls: remember how much
                self._corr_samples.append(corr)  # steering it took (= gyro heading error)
            return corr
        elif dl is not None:
            e = dl - SIDE_TARGET
        elif dr is not None:
            e = SIDE_TARGET - dr
        else:
            return None
        k = -2.5 if reverse else 2.5        # backing up: steer the other way to move sideways
        return max(-0.25, min(0.25, k * e))

    def _slope_sample(self, d, reverse):
        bot = self.bot
        along = bot.x * (1, 0, -1, 0)[d] + bot.y * (0, 1, 0, -1)[d]
        psi = (bot.th + (math.pi if reverse else 0.0) - HEAD[d] + math.pi) % (2 * math.pi) - math.pi
        dl, dr = self.hal.sonar("left"), self.hal.sonar("right")
        tl, tr = (dr, dl) if reverse else (dl, dr)        # travel-frame left / right
        for v, key, idx in ((tl, "l", 0), (tr, "r", 1)):
            if v is not None and v < 0.13 and v != self._slope_last[idx]:
                self._slope[key].append((along, v, psi))
            self._slope_last[idx] = v

    def _slope_fix(self):
        errs = []
        for key, sign in (("l", -1), ("r", 1)):
            v = self._slope[key]
            if len(v) < 5:
                continue
            ss = [q[0] for q in v]
            if max(ss) - min(ss) < SLOPE_MIN_SPAN:
                continue
            ms = sum(ss) / len(v)
            md = sum(q[1] for q in v) / len(v)
            mp = sum(q[2] for q in v) / len(v)
            sxx = sum((q[0] - ms) ** 2 for q in v)
            slope = sum((q[0] - ms) * (q[1] - md) for q in v) / sxx
            if abs(slope) > 0.5:
                continue                                    # not a straight wall
            errs.append(mp - sign * math.asin(slope))
        self._slope = {"l": [], "r": []}
        if not errs:
            return False
        err = sum(errs) / len(errs)
        if abs(err) > SLOPE_MAX_FIX:
            return False
        th = self.bot.th - SLOPE_GAIN * err
        self.bot.th = (th + math.pi) % (2 * math.pi) - math.pi
        self.slope_fixes += 1
        return True

    def _centre_steer(self, d, target):
        """No side wall in range: steer back to the cell's centre line from odometry (same sign
        forwards and in reverse - the offset is measured in the travel frame)."""
        cx, cy = center(target)
        lat = (self.bot.x - cx) * -(0, 1, 0, -1)[d] + (self.bot.y - cy) * (1, 0, -1, 0)[d]
        return max(-0.25, min(0.25, -2.5 * lat))

    def _square_up(self, sensor, sign):
        """Adjust along the travel axis so `sensor` reads END_TARGET (wall present)."""
        d = self.hal.sonar(sensor)
        if d is not None and d < 0.12:
            corr = max(-0.04, min(0.04, d - END_TARGET))
            if abs(corr) > 0.006:
                self.bot.drive(sign * corr, 0.08, HEAD[self.dir])

    def move(self, direction):
        bot = self.bot
        delta = (direction - self.dir) % 4
        reverse = delta == 2
        self._corr_samples = []
        if delta in (1, 3):
            bot.turn_to(HEAD[direction])
            self.dir = direction
            self.turns += 1
        if reverse:
            self.reverses += 1
            # wall ahead of the body (= behind the travel) gives the start position
            dist = PITCH
            if self.policy.walls[self.cell][self.dir] is True:
                f = self.hal.sonar("front")
                if f is not None and f < 0.12:
                    dist -= max(-0.04, min(0.04, f - END_TARGET))
            bot.drive(-dist, REVERSE_SPEED, HEAD[self.dir], steer=lambda: self._side_steer(True))
        else:
            dist = PITCH
            if self.policy.walls[self.cell][(self.dir + 2) % 4] is True:
                r = self.hal.sonar("rear")
                if r is not None and r < 0.12:
                    dist -= max(-0.04, min(0.04, r - END_TARGET))
            bot.drive(dist, SPEED, HEAD[self.dir], steer=lambda: self._side_steer(False))
        self.cell = neighbor(self.cell, direction)
        self.moves += 1
        bot.stop(0.05)
        # Walls as a compass: held centred between two parallel walls, the average steering
        # correction equals the gyro's heading error. Remove it (MPU6050 drift).
        if len(self._corr_samples) >= 8:
            bias = sorted(self._corr_samples)[len(self._corr_samples) // 2]
            bot.th -= 0.6 * bias
            self.heading_fixes += 1
        self._corr_samples = []
        if reverse:
            self._square_up("rear", -1)        # rear wall too far away -> back up
        else:
            self._square_up("front", +1)
        cx, cy = center(self.cell)
        bot.set_pose(cx, cy)                   # cell-based localisation

    def enter(self):
        """From in front of the red tile into the centre of the entry cell."""
        bot, hal = self.bot, self.hal
        seen = {"red": False}
        target = center(ENTRY)
        if bot.y < target[1] - 0.33:                # still in front of the red tile
            bot.drive_to_xy(target[0], target[1] - 0.30, 0.18)
        bot.turn_to(HEAD[ENTRY_DIR])                # (Section 1 may already stop on it)

        def steer():
            if not seen["red"] and classify_color(hal.color_raw()) == "RED":
                seen["red"] = True
                bot.y = RED_TILE_EDGE_Y - TCS_X + 0.005
            return self._side_steer(False)

        bot.drive(target[1] - bot.y, 0.18, HEAD[ENTRY_DIR], steer=steer)
        if target[1] - bot.y > 0.01:
            bot.drive(target[1] - bot.y, 0.10, HEAD[ENTRY_DIR], steer=steer)
        bot.set_pose(*target)
        self.cell, self.dir = ENTRY, ENTRY_DIR
        self.log(f"S2: entered maze (red tile seen: {seen['red']})")

    # ------------------------------------------------------------------ continuous driving
    def _axis_remaining(self, cell, d):
        """Metres the axle still has to go (along direction d) to reach cell's centre."""
        cx, cy = center(cell)
        return (cx - self.bot.x) * (1, 0, -1, 0)[d] + (cy - self.bot.y) * (0, 1, 0, -1)[d]

    def _record_scan(self, cell, d, samples):
        """Rolling-scan result (the original ROLL-SCAN): majority of samples per side."""
        def wall(vals, limit):
            hits = [v for v in vals if v is not None and v < limit]
            return len(hits) * 2 > max(1, len([v for v in vals if v is not None])) if vals else False

        self.policy.set_wall(cell, (d + 1) % 4, wall(samples["left"], WALL_NEAR))
        self.policy.set_wall(cell, (d + 3) % 4, wall(samples["right"], WALL_NEAR))
        if inside_maze(neighbor(cell, d)):
            self.policy.set_wall(cell, d, samples["front_wall"] >= 2)
        colours = samples["colour"]
        colour = max(set(colours), key=colours.count) if colours else "BLACK"
        if colour in ("BLUE", "GREEN") and colours.count(colour) >= 2:
            self.tiles[cell] = colour
        self.policy.visited.add(cell)
        ws = "".join(DIR_NAMES[k] for k in range(4) if self.policy.walls[cell][k])
        self.log(f"S2: roll-scan {cardinal_name(cell)} walls={ws or '-'} floor={colour} "
                 f"visited={len(self.policy.visited)}/36 (side samples {len(samples['left'])})")

    def _peek_ahead(self, cell, d, far_seen=True):
        """From (near) the centre of `cell` facing d: the front sonar has seen the far wall
        of the next cell; the diagonal VL53L0X sensors now hit that cell's side walls
        (~13 cm along the 40 deg rays). Record what they show, so the policy can clear a
        confirmed dead end straight away instead of returning for it later."""
        nb = neighbor(cell, d)
        if not inside_maze(nb):
            return
        if far_seen:
            self.policy.set_wall(nb, d, True)
        tl, tr = self.hal.tof("left"), self.hal.tof("right")
        for reading, side in ((tl, (d + 1) % 4), (tr, (d + 3) % 4)):
            if reading is not None and reading < TOF_SIDE_WALL_MM:
                self.policy.set_wall(nb, side, True)
        dead = self.policy.is_seen_dead_end(nb, d)
        self.log(f"S2: look-ahead into {cardinal_name(nb)}: ToF L/R={tl}/{tr} mm"
                 f"{' -> confirmed dead end, clearing it now' if dead else ''}")

    def cruise(self, action, reverse=False):
        """Drive through consecutive cells without stopping while the policy keeps choosing
        the same travel direction. reverse=True backs up (body heading unchanged) through
        known cells, e.g. out of a dead end. Returns the first action that changes direction."""
        bot, hal = self.bot, self.hal
        _, d, target, kind = action
        heading = HEAD[self.dir]                     # body heading (travel is d)
        ahead = "rear" if reverse else "front"       # sonar looking along the travel
        sign = -1 if reverse else 1
        self._corr_samples = []
        self._walls_used = False
        self._slope = {"l": [], "r": []}
        while True:
            new = target not in self.policy.visited
            scan = new and not reverse
            samples = {"left": [], "right": [], "front_wall": 0, "far_wall": 0, "colour": []}
            braking = False
            last_sonar = None
            decided = None
            peek_wait = False
            sense_wait = False
            while True:
                r = self._axis_remaining(target, d)
                f = hal.sonar(ahead)
                # a wall ahead of the target cell: stop exactly on it, measured by the sonar
                if self.policy.walls[target][d] is True or (scan and samples["front_wall"] >= 2):
                    braking = True
                    if f is not None and f < 0.20:
                        r = f - END_TARGET
                if scan and 0.055 < r < 0.115:
                    stamp = (hal.sonar("left"), hal.sonar("right"), f)
                    if stamp != last_sonar:                     # a fresh sonar cycle
                        last_sonar = stamp
                        samples["left"].append(stamp[0])
                        samples["right"].append(stamp[1])
                        if f is not None and f < r + END_TARGET + 0.06:
                            samples["front_wall"] += 1
                        elif f is not None and abs(f - (r + FAR_WALL_OFFSET)) < 0.06:
                            samples["far_wall"] += 1      # a short pocket straight ahead?
                    samples["colour"].append(classify_color(hal.color_raw()))
                if decided is None and new and reverse and r <= 0.004:
                    bot.stop(0.03)                      # backed into an unseen cell: look
                    self.cell = target
                    self.moves += 1
                    self.sense()
                    decided = self.policy.arrived(target, d, kind, True)
                    break
                if sense_wait and decided is None and r <= 0.004:
                    bot.stop(0.03)                      # no rolling samples: look from the centre
                    self.sense()
                    decided = self.policy.arrived(target, d, kind, True)
                    break
                if decided is None and not peek_wait and not sense_wait and r <= DECIDE_AT and not (new and reverse):
                    if scan and (not samples["left"] or not samples["right"]):
                        # braked so hard (e.g. into a confirmed dead end) that the side sonars never
                        # sampled the cell: no evidence is NOT "no wall" - stop and scan it standing
                        self.log(f"S2: no side samples while rolling into {cardinal_name(target)} - stopping to scan it")
                        self.cell = target
                        self.moves += 1
                        sense_wait = True
                        braking = True
                        continue
                    if scan:
                        self._record_scan(target, d, samples)
                    self.cell = target
                    self.moves += 1
                    if scan and samples["far_wall"] >= 2 and samples["front_wall"] < 2:
                        # a short pocket ahead: does looking into it matter? Ask the policy on a
                        # scratch copy. Straight on anyway -> no need to look, keep rolling.
                        trial = copy.deepcopy(self.policy)
                        trial.log = lambda m: None
                        guess = trial.arrived(target, d, kind, new)
                        if not (guess[0] == "MOVE" and guess[1] == d):
                            peek_wait = True            # it stops here for a turn anyway:
                            braking = True              # look from the centre, then decide
                    if not peek_wait:
                        decided = self.policy.arrived(target, d, kind, new)
                        if decided[0] == "MOVE" and decided[1] == d:
                            break                               # roll on into the next cell
                        braking = True
                if peek_wait and decided is None and r <= 0.0:
                    self._peek_ahead(target, d)
                    decided = self.policy.arrived(target, d, kind, new)
                    if decided[0] == "MOVE" and decided[1] == d:
                        break                                   # into the confirmed pocket
                    braking = True
                if decided is not None and r <= 0.004:
                    break
                v = SPEED if not braking else max(0.04, min(SPEED, 0.05 + 1.8 * max(0.0, r)))
                self._slope_sample(d, reverse)
                corr = self._side_steer(reverse)
                if corr is None:
                    corr = self._centre_steer(d, target)
                err = (heading + corr) - bot.th
                err = (err + math.pi) % (2 * math.pi) - math.pi
                bot.set_vw(sign * (v if not reverse else min(v, REVERSE_SPEED)), 3.0 * err)
                bot.tick()
            # lateral position: snap to the centre line only when the side sonars really centred
            # the robot in this cell (in an open cell keep the odometry - a snap there erased
            # real drift and the robot clipped the next wall end)
            cx, cy = center(target)
            if self._walls_used:
                if d in (0, 2):
                    bot.y = cy
                else:
                    bot.x = cx
            self._walls_used = False
            if self._slope_fix():                            # the direct method wins
                pass
            elif self._corr_samples and len(self._corr_samples) >= 8:
                bias = sorted(self._corr_samples)[len(self._corr_samples) // 2]
                bot.th -= 0.6 * bias
                self.heading_fixes += 1
            self._corr_samples = []
            if decided[0] == "MOVE" and decided[1] == d:
                _, d, target, kind = decided
                self.passes += 1
                if reverse:
                    self.reverses += 1
                continue
            if ROLLING_CORNERS and not reverse and decided[0] == "MOVE" and (decided[1] - d) % 4 in (1, 3):
                # rolling corner (the original begin_rolling_corner): a CORNER_R arc that
                # starts CORNER_R before the corner cell's centre and ends CORNER_R past it
                left = (decided[1] - d) % 4 == 1
                new_heading = HEAD[decided[1]]
                t_end = hal.time() + 2.0
                while hal.time() < t_end:
                    e = (new_heading - bot.th + math.pi) % (2 * math.pi) - math.pi
                    if abs(e) < math.radians(4):
                        break
                    bot.set_vw(CORNER_V, (1 if left else -1) * CORNER_V / CORNER_R)
                    bot.tick()
                _, d, target, kind = decided
                heading = HEAD[d]
                self.dir = d
                self.turns += 1
                self.corners += 1
                bot.set_pose(cx + CORNER_R * (1, 0, -1, 0)[d], cy + CORNER_R * (0, 1, 0, -1)[d])
                continue
            bot.stop(0.03)
            bot.set_pose(cx, cy)
            return decided

    # ------------------------------------------------------------------ clues
    def shortest_turns(self):
        walls = self.policy.walls

        def open_dirs(c):
            return [d for d in range(4) if walls[c][d] is False and inside_maze(neighbor(c, d))]

        dist = {ENTRY: 0}
        q = deque([ENTRY])
        while q:
            c = q.popleft()
            for d in open_dirs(c):
                n = neighbor(c, d)
                if n not in dist:
                    dist[n] = dist[c] + 1
                    q.append(n)
        if EXIT not in dist:
            return None
        results = set()

        def walk(c, heading, left, right):
            if c == EXIT:
                results.add((left, right))
                return
            for d in open_dirs(c):
                n = neighbor(c, d)
                if dist.get(n) == dist[c] + 1:
                    t = (d - heading) % 4
                    walk(n, d, left + (t == 1), right + (t == 3))

        walk(ENTRY, ENTRY_DIR, 0, 0)
        return dist[EXIT] + 1, sorted(results)

    def step(self, action):
        """Execute one policy action the way start_maze_move() did: reverse when the cell
        is directly behind, otherwise (turn 90 degrees if needed and) roll forward."""
        _, direction, target, kind = action
        delta = (direction - self.dir) % 4
        if delta == 2:
            self.reverses += 1
            return self.cruise(action, reverse=True)   # back out, rolling through known cells
        if delta in (1, 3):
            self.bot.turn_to(HEAD[direction])
            self.dir = direction
            self.turns += 1
        return self.cruise(action)

    # ------------------------------------------------------------------ run
    def run(self):
        self.enter()
        self.sense()
        action = self.policy.start()
        while action[0] == "MOVE":
            action = self.step(action)
        self.log(f"S2: exploration {action[0]}: {len(self.policy.visited)} cells, {self.moves} moves "
                 f"({self.reverses} in reverse, {self.turns} quarter turns, {self.passes} rolled through, {self.corners} rolling corners, "
                 f"{self.heading_fixes + self.slope_fixes} wall heading fixes, {self.slope_fixes} of them from wall slopes)")

        blue = sum(1 for v in self.tiles.values() if v == "BLUE")
        green = sum(1 for v in self.tiles.values() if v == "GREEN")
        res = self.shortest_turns()
        if res is None:
            self.log("S2: exit not reachable on the map")
            return None
        length, options = res
        left, right = options[0]
        if len(options) > 1:
            self.log(f"S2: WARNING shortest paths disagree on turns: {options} (using the first)")
        self.log(f"S2: tiles {dict((cardinal_name(c), v) for c, v in self.tiles.items())}")
        self.log(f"S2: blue={blue} green={green}; shortest path {length} cells, left={left} right={right}")
        self.hal.set_led("blue", blue > green)
        self.hal.set_led("green", green > blue)

        action = self.policy.route_to_end()
        while action and action[0] == "MOVE":
            action = self.step(action)
        self.bot.turn_to(HEAD[EXIT_DIR])
        self.dir = EXIT_DIR
        self.log(f"S2: at exit cell {cardinal_name(self.cell)}, facing the exit door "
                 f"({self.moves} moves total)")
        return {"blue": blue, "green": green, "right": right, "left": left}
