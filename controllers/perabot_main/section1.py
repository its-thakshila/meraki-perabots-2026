"""Section 1 - Cross the Fallen Stones: the simulation-round controller's own logic.

This does NOT re-implement Section 1. It loads, at start-up, the original code from
controllers/main_controller/main_controller.py and runs it unchanged:
  * all constants (S1_*, MAX_SENSOR_RANGE, GOAL_DX/GOAL_DY ...),
  * all helper functions (escape choice, sweep risks, M-line, loop detection,
    occupancy map, A* planner, map release, junction scan ...),
  * the Section 1 global state variables,
  * the Section 1 part of the main loop (GOAL_SEEK, WALL_FOLLOW, CLEARANCE_BACKOFF,
    CLEARANCE_PIVOT, S1_SCAN_*, RECOVERY ...), executed once per 16 ms control step.

What is different is only what the original code talks to - a small Webots-style shim
backed by the physical robot's HAL:
  sensors ds_front / ds_front_left / ds_front_right / ds_left / ds_right / ds_rear
      <- HC-SR04 front/left/right/rear and VL53L0X left/right, clipped to the same 0.35 m
         range and converted to the reading that leaves the same body clearance on the
         8 x 5 cm simulation robot (see _to_sim);
  imu yaw <- gyro heading,   encoders <- signed wheel distances / 0.020 m wheel radius,
  floor colour <- TCS34725 classification,
  set_wheels(left, right) [rad/s of the 20 mm simulation wheels]
      -> the same forward speed and turn rate on the physical robot.
Retuning for the physical robot is limited to OVERRIDES (margins a 16.5 cm-wide body
cannot keep in a 25 cm gap) and feeding the map the true sensor geometry.
Section 1 ends exactly where the original ends it: on the red tile near the goal
(state S2_ALIGN_ENTRY).
"""

import heapq
import json
import math
import os
from collections import deque
from functools import lru_cache

import numpy as np

from perception import classify_color

MAP_DUMP = os.path.join(os.path.dirname(os.path.abspath(__file__)), "s1_map.json")
SRC = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "main_controller", "main_controller.py")

SIM_WHEEL_RADIUS = 0.020
SIM_HALF_TRACK = 0.032

WHEEL_OUT = 0.0715            # outer face of the 65 x 15 mm wheels from the centre line

# Reading adapter: each physical reading is converted to the simulation-robot reading that
# leaves the SAME clearance between the robot's body and the obstacle, so the original
# rules keep their meaning on the wider body.
#   front/rear: both sensors sit at the body's front/rear edge     -> unchanged
#   sides:  phys clearance = d - 0.0225 (sensor 4.9 cm, wheel 7.15 cm out)
#           sim  clearance = d' - 0.011 (sensor 2.6 cm, wheel 3.7 cm out)  -> d' = d - 0.0115
#   diagonals: lateral clearance of the hit point beside the wheels
#           phys: 0.030 + d sin40 - 0.0715      sim: 0.018 + d' sin32 - 0.037
#           -> d' = (0.643 d - 0.0225) / 0.530
def _to_sim(name, d):
    if name in ("ds_left", "ds_right"):
        return d - (WHEEL_OUT - 0.049) + 0.011
    if name in ("ds_front_left", "ds_front_right"):
        return (math.sin(math.radians(40)) * d + 0.030 - WHEEL_OUT + 0.019) / math.sin(math.radians(32))
    return d


# Margins the 7.4 cm-wide simulation robot could afford but a 16.5 cm robot cannot in a
# 25 cm gap (4.25 cm per side). Comments give the body-to-obstacle clearance each value
# keeps (original -> now). Everything not listed keeps its original value.
OVERRIDES = {
    # wall-follow holds min(side, diagonal) at S1_SIDE_TARGET; it must stay ABOVE the escape
    # trigger S1_ESCAPE_DIAG (original 0.095 > 0.055) or wall-following sets off recoveries
    "S1_SIDE_TARGET": 0.070,            # wall-follow distance      side 8.4 -> 5.9 cm, diag 3.1 -> 1.8 cm
    "S1_ESCAPE_DIAG": 0.042,            # escape trigger            diag 1.0 -> 0.3 cm (swept path)
    "S1_SWEEP_GOAL_SIDE": 0.040,        # goal-seek side sweep      6.4 -> 2.9 cm
    "S1_SWEEP_WALL_SIDE": 0.045,        # wall-follow corner sweep  8.4 -> 3.4 cm
    "S1_SWEEP_WALL_DIAG": 0.075,        #                           4.2 -> 2.1 cm
    "S1_DIAG_BLOCK": 0.083,             # diagonal "blocked"        3.7 -> 2.5 cm
    "S1_LEAVE_DIAG_CLEAR": 0.100,       # leave the wall when clear 5.8 -> 3.4 cm
    "S1_MAP_RELEASE_SIDE": 0.045,       # map release side check    9.9 -> 3.4 cm
    "S1_MAP_RELEASE_TURN_SIDE": 0.070,
    "S1_SCAN_STAGE_SIDE": 0.040,        # junction scan side room   8.1 -> 2.9 cm
    "S1_SCAN_PATH_SIDE": 0.030,
    "S1_SCAN_STAGE_DIAG": 0.080,
    "S1_SCAN_PATH_DIAG": 0.100,
    # occupancy map: finer grid so 25 cm gaps survive inflation by the real body radius
    "S1_MAP_RES": 0.025,
    "S1_MAP_OBSTACLE_INFLATION": 0.105,  # 9.25 cm body radius + 1.25 cm
}

# Corridor-centring assist during GOAL_SEEK (see Section1._centring_assist)
ASSIST_MARGIN = 0.035        # m of body clearance below which it starts to steer away
ASSIST_GAIN = 30.0           # rad/s of turn per metre of missing clearance
ASSIST_MAX_W = 1.2

# Map-first mode (Section1.run_mapfirst)
MF_GOAL = (0.22, 1.05)        # in front of the Section 1 -> 2 red tile (rulebook geometry)
MF_MAP_RANGE = 0.50           # sonar range used for mapping (reactive limits stay tight)
# Route inflation = HALF-WIDTH for driving through gaps (wheels 7.15 cm out) + margin.
# Turning in place sweeps ~9 cm (sonar corners) - protected by the turn guard instead.
MF_INFLATION_STEPS = (0.085, 0.080)   # +1.35 cm, then +0.85 cm at most (9.5 cm first: worse on the official layout)
MF_COMFORT = 0.17             # extra route cost inside this distance: prefer gap centres
MF_UNKNOWN_COST = 0.6         # unseen cells are cheap: try the short way first
MF_REPLAN = 0.4               # s
# Route commitment (keep the current route unless a new one costs < MF_COMMIT x as much).
# OFF: on 20 held-out layouts it gave 16/20 completions and 23 collisions vs 20/20 and 3
# without it - a committed route keeps hugging obstacles seen after it was planned.
MF_COMMIT = 0
MF_LOOKAHEAD = 0.14           # m along the route
MF_SPEED, MF_SPEED_TIGHT = 0.20, 0.10
MF_TURN_W = 1.6
TURN_CLEAR_SIDE = 0.045       # side sonar sits 4.9 cm out; body sweeps to ~8.9 cm
TURN_CLEAR_DIAG = 0.060       # diagonal ToF reading needed for a free spin
MF_STOP_FRONT = 0.055         # m, front sonar
MF_STOP_SIDE = -0.005         # m of swept-path clearance (side / diagonal)
MF_STALL = 15.0               # s without 4 cm of new progress

# Map evidence per sensor (map-first mode). A cell counts as blocked at log-odds >= 2.
MAP_SONAR_RANGE = 0.42        # HC-SR04: 30 deg cone -> only trust echoes this close
MAP_SONAR_HIT = 1.0           # two fresh sonar echoes needed to block a cell
MAP_TOF_RANGE = 0.60          # VL53L0X: narrow beam
MAP_TOF_HIT = 2.0
MAP_FREE = 0.4                # per fresh ray passing through a cell

# Outer-wall position fixes (map-first mode): a sonar pointing square (within FIX_MAX_ANGLE)
# at a known outer wall that reads what the wall predicts (within FIX_GATE) pulls the position
# along the wall normal by FIX_GAIN x the difference. HC-SR04 = nearest point in its cone.
FIX_MAX_ANGLE = math.radians(12)
FIX_GATE = 0.04
FIX_GAIN = 0.25
FIX_RANGE = 0.40
SONAR_POSE = {"front": (0.071, 0.0, 0.0), "left": (0.0525, 0.049, math.pi / 2),
              "rear": (-0.071, 0.0, math.pi), "right": (0.0525, -0.049, -math.pi / 2)}
# (axis is x, value, normal direction, sign: +1 = wall lies towards +axis)
OUTER_WALLS = ((True, 2.434, 0.0, 1), (True, 0.006, math.pi, -1),
               (False, 0.006, -math.pi / 2, -1), (False, 1.214, math.pi / 2, 1))
# Stuck detection: odometry moved > STUCK_DIST within ~1 s, sonar along travel unchanged
STUCK_DIST = 0.08
STUCK_SAME = 0.01

# Physical sensor poses (x, y, angle) in the order the original passes ranges:
# front, front-left, front-right, left, right, rear
PHYS_GEOMETRY = ((0.071, 0.0, 0.0), (0.052, 0.030, math.radians(40)), (0.052, -0.030, -math.radians(40)),
                 (0.0525, 0.049, math.pi / 2), (0.0525, -0.049, -math.pi / 2), (-0.071, 0.0, math.pi))


def _segment(lines, start_marker, end_marker, dedent=0):
    i = next(k for k, l in enumerate(lines) if l.startswith(start_marker))
    j = next(k for k, l in enumerate(lines) if k > i and l.startswith(end_marker))
    return "\n".join(l[dedent:] if l.strip() else "" for l in lines[i:j])


class _Value:
    def __init__(self):
        self.v = 0.0

    def getValue(self):
        return self.v


class Section1:
    def __init__(self, bot, log):
        self.bot = bot
        self.hal = bot.hal
        self.log = log
        lines = open(SRC, encoding="utf-8").read().splitlines()
        constants = _segment(lines, "TIME_STEP = 32", "# Device initialization")
        helpers = _segment(lines, "# Shared helpers", "def inside_maze(cell):")
        state_vars = _segment(lines, 'state = "STARTUP_CLASSIFY"', "current_cell = None")
        loop_s1 = _segment(lines, '    if state in ("SETTLE", "GOAL_SEEK", "WALL_FOLLOW"',
                           '    elif state == "S2_ALIGN_ENTRY":', dedent=4)

        self.sensors = {n: _Value() for n in ("ds_front", "ds_rear", "ds_left", "ds_right",
                                              "ds_front_left", "ds_front_right")}
        hal = self.hal

        class _Robot:
            @staticmethod
            def getTime():
                return hal.time()

        ns = {"math": math, "heapq": heapq, "deque": deque, "lru_cache": lru_cache,
              "Camera": None, "robot": _Robot(), "sensors": self.sensors,
              "last_cmd_left": 0.0, "last_cmd_right": 0.0,
              "print": lambda *a, **k: self.log("S1: " + " ".join(str(x) for x in a).strip())}
        exec(compile(constants, "main_controller.py:constants", "exec"), ns)
        ns.update(OVERRIDES)
        ns["S1_MAP_WIDTH"] = int(math.ceil((ns["S1_MAP_XMAX"] - ns["S1_MAP_XMIN"]) / ns["S1_MAP_RES"]))
        ns["S1_MAP_HEIGHT"] = int(math.ceil((ns["S1_MAP_YMAX"] - ns["S1_MAP_YMIN"]) / ns["S1_MAP_RES"]))
        exec(compile(helpers, "main_controller.py:helpers", "exec"), ns)
        exec(compile(state_vars, "main_controller.py:state", "exec"), ns)
        ns["set_wheels"] = self._set_wheels
        # the map must place obstacles where they really are: physical sensor poses and
        # raw distances (the original s1_map_update logic, fed the true geometry)
        orig_update = ns["s1_map_update"]
        ns["S1_SENSOR_GEOMETRY"] = PHYS_GEOMETRY
        ns["s1_map_update"] = lambda x, y, yaw, ranges: orig_update(x, y, yaw, self.raw_ranges)
        self.raw_ranges = (0.35,) * 6
        self.ns = ns
        self.loop_code = compile(loop_s1, "main_controller.py:section1-loop", "exec")

    # ---------------------------------------------------------------- shim
    def _set_wheels(self, left, right):
        ns = self.ns
        m = ns["MAX_WHEEL_SPEED"]
        left = max(-m, min(m, left))
        right = max(-m, min(m, right))
        ns["last_cmd_left"], ns["last_cmd_right"] = left, right
        v = SIM_WHEEL_RADIUS * (left + right) / 2.0
        w = SIM_WHEEL_RADIUS * (right - left) / (2.0 * SIM_HALF_TRACK)
        if ns.get("state") == "GOAL_SEEK" and v > 0.02:
            w += self._centring_assist()
        self.bot.set_vw(v, w)

    def _centring_assist(self):
        """Corridor-centring assist (not in the original - the 7.4 cm robot never needed it):
        steer away from anything within ASSIST_MARGIN of the 16.5 cm body's sides."""
        f, fl, fr, l, r, b = self.raw_ranges
        k40 = math.sin(math.radians(40))
        left_margin = min(l + 0.049 - WHEEL_OUT, 0.030 + k40 * fl - WHEEL_OUT)
        right_margin = min(r + 0.049 - WHEEL_OUT, 0.030 + k40 * fr - WHEEL_OUT)
        w = 0.0
        if left_margin < ASSIST_MARGIN:
            w -= ASSIST_GAIN * (ASSIST_MARGIN - left_margin)     # push right
        if right_margin < ASSIST_MARGIN:
            w += ASSIST_GAIN * (ASSIST_MARGIN - right_margin)    # push left
        return max(-ASSIST_MAX_W, min(ASSIST_MAX_W, w))

    def _sonar_hold(self, name):
        """HC-SR04 blind zone: when something gets closer than ~2.5 cm the sensor often
        returns no echo, which looks like "nothing there". If the last valid reading was
        already close, keep trusting it for a short while instead of seeing open space."""
        hal = self.hal
        d = hal.sonar(name)
        held = getattr(self, "_held", {})
        self._held = held
        if d is not None:
            held[name] = (d, hal.time())
            return d
        last = held.get(name)
        if last and last[0] < 0.06 and hal.time() - last[1] < 0.5:
            return 0.02
        return None

    def _read(self):
        hal, ns = self.hal, self.ns
        rng = ns["MAX_SENSOR_RANGE"]
        raw = {"ds_front": self._sonar_hold("front"), "ds_rear": self._sonar_hold("rear"),
               "ds_left": self._sonar_hold("left"), "ds_right": self._sonar_hold("right"),
               "ds_front_left": None if hal.tof("left") is None else hal.tof("left") / 1000.0,
               "ds_front_right": None if hal.tof("right") is None else hal.tof("right") / 1000.0}
        for name, d in raw.items():
            v = rng if d is None else min(rng, max(0.0, _to_sim(name, d)))
            self.sensors[name].v = v
        self.raw_ranges = tuple(rng if raw[n] is None else min(rng, raw[n]) for n in
                                ("ds_front", "ds_front_left", "ds_front_right", "ds_left", "ds_right", "ds_rear"))
        return [self.sensors[n].v for n in
                ("ds_front_left", "ds_front", "ds_front_right", "ds_left", "ds_right", "ds_rear")]

    def _dump_map(self, x0, y0, est_path):
        ns = self.ns
        res, xmin, ymin = ns["S1_MAP_RES"], ns["S1_MAP_XMIN"], ns["S1_MAP_YMIN"]
        occ = [(round(x0 + xmin + (c + 0.5) * res, 3), round(y0 + ymin + (r + 0.5) * res, 3))
               for (c, r), odd in ns["s1_map_odds"].items() if odd >= 2.0]
        route = [(round(x0 + xmin + (c + 0.5) * res, 3), round(y0 + ymin + (r + 0.5) * res, 3))
                 for (c, r) in ns["s1_map_route"]]
        with open(MAP_DUMP, "w") as f:
            json.dump({"t": round(self.hal.time(), 2), "occupied": occ, "route": route,
                       "est_path": est_path, "res": res}, f)

    # ---------------------------------------------------------------- run
    def run(self, timeout=300.0):
        bot, hal, ns = self.bot, self.hal, self.ns
        x0, y0 = bot.x, bot.y                     # original frame: relative to START
        ns["state"] = "GOAL_SEEK"                 # what STARTUP_CLASSIFY picks at START
        ns["progress_ref_time"] = hal.time()
        t_end = hal.time() + timeout
        next_dump = 0.0
        est_path = []
        while hal.time() < t_end:
            if hal.time() >= next_dump:          # robot's own map + path, for tools/plot_run.py
                next_dump = hal.time() + 1.0
                est_path.append((round(bot.x, 3), round(bot.y, 3)))
                self._dump_map(x0, y0, est_path)
            d_fl, d_f, d_fr, d_l, d_r, d_b = self._read()
            ns.update(now=hal.time(), previous_control_state=ns["state"],
                      d_fl=d_fl, d_f=d_f, d_fr=d_fr, d_l=d_l, d_r=d_r, d_b=d_b,
                      roll=0.0, pitch=0.0, yaw=bot.th,
                      enc_l=bot.sl / SIM_WHEEL_RADIUS, enc_r=bot.sr / SIM_WHEEL_RADIUS,
                      floor=classify_color(hal.color_raw()))
            exec(self.loop_code, ns)
            if ns["state"] == "S2_ALIGN_ENTRY":
                break
            bot.tick()
        bot.stop(0.1)
        ok = ns["state"] == "S2_ALIGN_ENTRY"
        self.log(f"S1: finished state={ns['state']} odom=({ns['s1_x']:+.2f},{ns['s1_y']:+.2f}) "
                 f"est=({bot.x:.2f},{bot.y:.2f}) path={ns['s1_path_distance']:.2f} m")
        return ok

    # ================================================================ map-first mode
    # The robot builds the map with the original s1_map_update (log-odds grid, physical
    # sensor poses) and FOLLOWS A PLANNED ROUTE through it. Nothing about the obstacle
    # layout is known in advance - only the rulebook's outer walls, START and the exit.
    # The reactive original states are not used; a hard safety stop replaces them.

    def _grid_arrays(self):
        ns = self.ns
        w, h = ns["S1_MAP_WIDTH"], ns["S1_MAP_HEIGHT"]
        occ = np.zeros((w, h), bool)
        known = np.zeros((w, h), bool)
        for (c, r), odd in ns["s1_map_odds"].items():
            if 0 <= c < w and 0 <= r < h:
                known[c, r] = True
                if odd >= 2.0:
                    occ[c, r] = True
        occ |= self.static
        return occ, known

    @staticmethod
    def _dilate(mask, radius_cells):
        out = mask.copy()
        rc = int(math.ceil(radius_cells))
        w, h = mask.shape
        for dx in range(-rc, rc + 1):
            for dy in range(-rc, rc + 1):
                if dx * dx + dy * dy > radius_cells * radius_cells or (dx == 0 and dy == 0):
                    continue
                xs, xd = (slice(0, w - dx), slice(dx, w)) if dx >= 0 else (slice(-dx, w), slice(0, w + dx))
                ys, yd = (slice(0, h - dy), slice(dy, h)) if dy >= 0 else (slice(-dy, h), slice(0, h + dy))
                out[xd, yd] |= mask[xs, ys]
        return out

    def _plan(self, sx, sy, gx, gy):
        """Plan with the normal inflation; if the map has no route, accept tighter squeezes
        down to the bare body radius before giving up."""
        for inflation in MF_INFLATION_STEPS:
            route = self._plan_once(sx, sy, gx, gy, inflation)
            if route is not None:
                if inflation != MF_INFLATION_STEPS[0]:
                    self.log(f"S1: route only with {inflation * 100:.1f} cm inflation (tight squeeze)")
                return route
        return None

    def _plan_once(self, sx, sy, gx, gy, inflation):
        ns = self.ns
        res = ns["S1_MAP_RES"]
        cell = ns["s1_map_cell"]
        s, g = cell(sx, sy), cell(gx, gy)
        if s is None or g is None:
            return None
        occ, known = self._grid_arrays()
        blocked = self._dilate(occ, inflation / res)
        near = self._dilate(occ, MF_COMFORT / res) & ~blocked
        nearer = self._dilate(occ, (inflation + 0.03) / res) & ~blocked
        cost = 1.0 + MF_UNKNOWN_COST * (~known) + 0.8 * near + 1.6 * nearer
        # let the robot leave a spot that the inflation swallowed (it is already there)
        si, sj = s
        rr = int(0.09 / res)
        blocked[max(0, si - rr):si + rr + 1, max(0, sj - rr):sj + rr + 1] &= occ[max(0, si - rr):si + rr + 1,
                                                                                 max(0, sj - rr):sj + rr + 1]
        blocked[g] = False
        w, h = occ.shape
        bl = blocked.tolist()
        co = cost.tolist()
        dist = {s: 0.0}
        prev = {}
        heap = [(0.0, 0.0, s)]
        moves = ((1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
                 (1, 1, 1.4142), (1, -1, 1.4142), (-1, 1, 1.4142), (-1, -1, 1.4142))
        while heap:
            _, d, u = heapq.heappop(heap)
            if u == g:
                break
            if d > dist[u] + 1e-9:
                continue
            for dx, dy, step in moves:
                v = (u[0] + dx, u[1] + dy)
                if not (0 <= v[0] < w and 0 <= v[1] < h) or bl[v[0]][v[1]]:
                    continue
                if dx and dy and (bl[u[0] + dx][u[1]] or bl[u[0]][u[1] + dy]):
                    continue
                nd = d + step * co[v[0]][v[1]]
                if nd < dist.get(v, 1e18):
                    dist[v] = nd
                    prev[v] = u
                    heapq.heappush(heap, (nd + math.hypot(g[0] - v[0], g[1] - v[1]), nd, v))
        self._last_grid = (bl, co)                 # for re-costing the current route
        if g not in dist:
            return None
        self._last_route_cost = dist[g]
        route = [g]
        while route[-1] != s:
            route.append(prev[route[-1]])
        route.reverse()
        return route

    def _route_cost(self, route):
        """Cost of following `route` on the map the planner just used (inf if blocked)."""
        bl, co = self._last_grid
        total = 0.0
        for a, b in zip(route, route[1:]):
            if bl[b[0]][b[1]]:
                return float("inf")
            total += math.hypot(b[0] - a[0], b[1] - a[1]) * co[b[0]][b[1]]
        return total

    def _mark_static(self, x0, y0):
        """Outer walls from the rulebook (2.44 x 1.22 m, exit opening at x 0.101-0.339)."""
        ns = self.ns
        w, h, res = ns["S1_MAP_WIDTH"], ns["S1_MAP_HEIGHT"], ns["S1_MAP_RES"]
        self.static = np.zeros((w, h), bool)
        for c in range(w):
            for r in range(h):
                x, y = ns["s1_map_xy"]((c, r))
                ax, ay = x + x0, y + y0
                outside = ax < 0.006 or ax > 2.434 or ay < 0.006 or ay > 1.4
                top = 1.208 < ay < 1.25 and not (0.101 < ax < 0.339)
                self.static[c, r] = outside or top

    def _swept_margins(self):
        f, fl, fr, l, r, b = self.raw_ranges
        k40 = math.sin(math.radians(40))
        return (min(l + 0.049 - WHEEL_OUT, 0.030 + k40 * fl - WHEEL_OUT),
                min(r + 0.049 - WHEEL_OUT, 0.030 + k40 * fr - WHEEL_OUT), f)

    def _turn_space_ok(self):
        """Spinning in place sweeps the body out to ~8.9 cm from the axle: every sensor
        must see at least that much room (minus where it is mounted)."""
        f, fl, fr, l, r, b = self.raw_ranges
        return (f > 0.025 and b > 0.025 and l > TURN_CLEAR_SIDE and r > TURN_CLEAR_SIDE
                and fl > TURN_CLEAR_DIAG and fr > TURN_CLEAR_DIAG)

    def _make_turn_space(self):
        bot = self.bot
        f, fl, fr, l, r, b = self.raw_ranges
        bot.stop(0.05)
        if b > 0.08:
            bot.drive(-0.04, 0.08)
        elif f > 0.08 and fl > TURN_CLEAR_DIAG and fr > TURN_CLEAR_DIAG:
            bot.drive(0.03, 0.06)
        elif l < r:
            bot.turn_by(-math.radians(10))
        else:
            bot.turn_by(math.radians(10))
        self.turn_guards += 1

    def _map_fresh(self, x, y, yaw):
        """Map building for the real sensors (the original s1_map_update logic, per sensor):
        each sensor reading is used ONCE (sonar 60 ms cycle, ToF 33 ms - not every 16 ms
        tick), wide-cone sonar echoes count less and only out to MAP_SONAR_RANGE, narrow ToF
        echoes count fully out to MAP_TOF_RANGE."""
        ns = self.ns
        odds, cell, trace = ns["s1_map_odds"], ns["s1_map_cell"], ns["s1_map_trace"]
        pose = cell(x, y)
        if pose is None:
            return
        ns["s1_map_visits"][pose] = min(50, ns["s1_map_visits"].get(pose, 0) + 1)
        raw = self.raw_ranges
        last = getattr(self, "_last_raw", (None,) * 6)
        co, si = math.cos(yaw), math.sin(yaw)
        for k, ((sx, sy, da), d) in enumerate(zip(PHYS_GEOMETRY, raw)):
            if d == last[k]:
                continue                                   # same reading as last tick
            sonar = k in (0, 3, 4, 5)
            reach = MAP_SONAR_RANGE if sonar else MAP_TOF_RANGE
            hit_w = MAP_SONAR_HIT if sonar else MAP_TOF_HIT
            ox, oy = x + co * sx - si * sy, y + si * sx + co * sy
            origin = cell(ox, oy)
            if origin is None:
                continue
            hit = d < reach
            dist = min(d, reach)
            a = yaw + da
            end = cell(ox + dist * math.cos(a), oy + dist * math.sin(a))
            if end is None:
                continue
            cells = list(trace(origin, end))
            for c in (cells[:-1] if hit else cells):
                odds[c] = max(-6.0, odds.get(c, 0.0) - MAP_FREE)
            if hit and dist > 0.025:
                odds[end] = min(8.0, odds.get(end, 0.0) + hit_w)
        odds[pose] = min(-3.0, odds.get(pose, 0.0))
        self._last_raw = raw

    def _wall_fix(self):
        bot, hal = self.bot, self.hal
        last = self.__dict__.setdefault("_fix_last", {})
        co, si = math.cos(bot.th), math.sin(bot.th)
        for name, (px, py, rel) in SONAR_POSE.items():
            d = hal.sonar(name)
            if d is None or d > FIX_RANGE or d == last.get(name):
                continue                                   # fresh echoes only
            last[name] = d
            sx, sy = bot.x + co * px - si * py, bot.y + si * px + co * py
            a = bot.th + rel
            for is_x, value, normal, sign in OUTER_WALLS:
                phi = (a - normal + math.pi) % (2 * math.pi) - math.pi
                if abs(phi) > FIX_MAX_ANGLE:
                    continue
                perp = sign * (value - (sx if is_x else sy))
                if perp <= 0:
                    continue
                along = (sy if is_x else sx) + perp * math.tan(phi)
                if is_x and not 0.03 <= along <= 1.19:
                    continue
                if not is_x and (not 0.03 <= along <= 2.41 or (value > 1 and 0.06 < along < 0.38)):
                    continue
                resid = d - perp
                if abs(resid) > FIX_GATE:
                    continue
                corr = -sign * resid * FIX_GAIN
                if is_x:
                    bot.x += corr
                else:
                    bot.y += corr
                self.wall_fixes += 1
                self.fix_sum += abs(corr)

    def _stuck_check(self):
        bot, hal = self.bot, self.hal
        now = hal.time()
        snaps = self._snaps
        if snaps and now - snaps[-1][0] < 0.25:
            return False
        tof = [None if hal.tof(k) is None else hal.tof(k) / 1000.0 for k in ("left", "right")]
        snaps.append((now, bot.dist_total, bot.x, bot.y,
                      [hal.sonar("front"), hal.sonar("left"), hal.sonar("rear"), hal.sonar("right")] + tof))
        if len(snaps) > 5:
            snaps.pop(0)
        if len(snaps) < 5 or abs(bot.v_cmd) < 0.04:
            return False
        o, s = snaps[0], snaps[-1]
        if s[1] - o[1] < STUCK_DIST:
            return False
        # pinned = EVERY sensor with an echo unchanged (passing a cube keeps one cone's
        # nearest point the same, but never all of them)
        pairs = [(a, b) for a, b in zip(o[4], s[4]) if a is not None and b is not None]
        if len(pairs) < 2 or any(abs(b - a) >= STUCK_SAME for a, b in pairs):
            return False
        # side readings alone stay constant when driving parallel to walls: the sonar along the
        # travel (front or rear) must have an echo that did not change either
        if not any(o[4][i] is not None and s[4][i] is not None for i in (0, 2)):
            return False
        self.stucks += 1
        self.log(f"S1: STUCK - odometry moved {s[1] - o[1]:.2f} m in {s[0] - o[0]:.1f} s but all {len(pairs)} "
                 f"sensors with an echo stayed the same; undoing it and backing off")
        bot.x, bot.y = o[2], o[3]
        v = bot.v_cmd
        bot.stop(0.05)
        bot.drive(-0.06 if v > 0 else 0.06, 0.10)
        f, fl, fr, l, r, b = self.raw_ranges
        bot.turn_by(math.radians(-25 if l < r else 25))
        snaps.clear()
        return True

    def run_mapfirst(self, timeout=240.0):
        bot, hal, ns = self.bot, self.hal, self.ns
        ns["MAX_SENSOR_RANGE"] = MF_MAP_RANGE       # map with the sonars' real reach
        x0, y0 = bot.x, bot.y
        goal = (MF_GOAL[0] - x0, MF_GOAL[1] - y0)
        self._mark_static(x0, y0)
        route, last_plan, last_best_t = None, -10.0, hal.time()
        best = 1e9
        safety_stops = replans = 0
        self.turn_guards = 0
        self.wall_fixes, self.fix_sum, self.stucks, self._snaps = 0, 0.0, 0, []
        est_path, next_dump = [], 0.0
        t_end = hal.time() + timeout
        while hal.time() < t_end:
            now = hal.time()
            self._read()
            self._wall_fix()
            if self._stuck_check():
                route, last_plan = None, -10.0
                continue
            x, y = bot.x - x0, bot.y - y0
            self._map_fresh(x, y, bot.th)
            if now >= next_dump:
                next_dump = now + 1.0
                est_path.append((round(bot.x, 3), round(bot.y, 3)))
                self._dump_map(x0, y0, est_path)
            dgoal = math.hypot(goal[0] - x, goal[1] - y)
            if dgoal < 0.04:
                break
            if dgoal < best - 0.04:
                best, last_best_t = dgoal, now
            if now - last_best_t > MF_STALL:
                self.log(f"S1: no progress for {MF_STALL:.0f} s - backing off and re-planning")
                bot.drive(-0.06, 0.10)
                bot.turn_by(math.radians(45))
                last_best_t, route = now, None
                continue

            lm, rm, f = self._swept_margins()
            if f < MF_STOP_FRONT or lm < MF_STOP_SIDE or rm < MF_STOP_SIDE:
                safety_stops += 1
                bot.stop(0.05)
                bot.drive(-0.05, 0.10)
                if lm < rm:
                    bot.turn_by(-math.radians(20))
                elif rm < lm:
                    bot.turn_by(math.radians(20))
                route, last_plan = None, -10.0
                continue

            if route is None or now - last_plan > MF_REPLAN:
                new_route = self._plan(x, y, *goal)
                # route commitment: keep following the current route unless the new one is
                # clearly better (or the current one became blocked) - stops flip-flopping
                # between two near-equal options when one extra echo tips the balance
                if MF_COMMIT and new_route is not None and route and len(route) > 3:
                    keep = self._route_cost(route)
                    if keep < float("inf") and self._last_route_cost > MF_COMMIT * keep:
                        new_route = route
                route = new_route
                last_plan = now
                replans += 1
                ns["s1_map_route"] = route or []
                if route is None:
                    self.log("S1: no route even at body radius - forgetting weak single echoes")
                    for k, odd in list(ns["s1_map_odds"].items()):
                        if 0 < odd < 4.0:
                            ns["s1_map_odds"][k] = 0.0
                    bot.drive(-0.05, 0.10)
                    continue

            res = ns["S1_MAP_RES"]
            here = ns["s1_map_cell"](x, y)
            k = min(range(min(len(route), 20)), key=lambda i: math.hypot(route[i][0] - here[0], route[i][1] - here[1]))
            route = route[k:]
            look = min(len(route) - 1, int(MF_LOOKAHEAD / res))
            tx, ty = ns["s1_map_xy"](route[look]) if route else goal
            err = math.atan2(ty - y, tx - x) - bot.th
            err = (err + math.pi) % (2 * math.pi) - math.pi
            if abs(err) > math.radians(55):
                if not self._turn_space_ok():
                    self._make_turn_space()
                    route, last_plan = None, -10.0
                    continue
                bot.set_vw(0.0, math.copysign(MF_TURN_W, err))
            else:
                tight = min(lm, rm, f - 0.04)
                speed = MF_SPEED if tight > 0.06 else MF_SPEED_TIGHT
                bot.set_vw(speed * max(0.35, math.cos(err)), 3.0 * err + self._centring_assist())
            bot.tick()
        bot.stop(0.1)
        ok = math.hypot(goal[0] - (bot.x - x0), goal[1] - (bot.y - y0)) < 0.06
        # re-measure x on the arena's left wall before the narrow chamber
        bot.turn_to(math.pi / 2)
        bot.wait(0.15)
        dl = hal.sonar("left")
        if ok and dl is not None and dl < 0.45:
            x_meas = 0.006 + dl + 0.049
            if abs(x_meas - bot.x) < 0.10:
                self.log(f"S1: left-wall fix x {bot.x:.3f} -> {x_meas:.3f}")
                bot.x = x_meas
        self.log(f"S1: map-first {'reached' if ok else 'did NOT reach'} the exit at est. ({bot.x:.2f},{bot.y:.2f}); "
                 f"travelled {bot.dist_total:.2f} m, {replans} plans, {safety_stops} safety stops, "
                 f"{self.turn_guards} turn guards")
        self.log(f"S1: {self.wall_fixes} outer-wall position fixes ({self.fix_sum:.2f} m of correction in total), "
                 f"{self.stucks} stuck recoveries")
        return ok
