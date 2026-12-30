"""Simulation-only judge (supervisor). The robot never talks to it.

Writes judge.log (next to this file):
  * the robot's TRUE pose once a second,
  * every new contact between the robot and something that is not the floor, with the
    contact height and position (what the real judges record as collisions; contacts in
    front of the robot's back-stop are listed as claw contacts),
  * the final position of every game piece and which board cell it is in.
Add it to a world as:  Robot { name "judge" supervisor TRUE controller "arena_judge" }
"""

import math
import os
import sys

from controller import Supervisor

sup = Supervisor()
dt = int(sup.getBasicTimeStep())
log_f = open(os.path.join(os.environ.get("PERABOT_RUN_DIR") or os.path.dirname(os.path.abspath(__file__)),
                          "judge.log"), "w")

CELL_X = (1.43, 1.03, 0.63)
CELL_Y = (2.75, 3.05, 3.35)
MAGIC = ((6, 1, 8), (7, 5, 3), (2, 9, 4))


def log(msg):
    log_f.write(f"[{sup.getTime():7.2f}s] {msg}\n")
    log_f.flush()


def board_cell(x, y):
    for r, cx in enumerate(CELL_X):
        for c, cy in enumerate(CELL_Y):
            if abs(x - cx) < 0.19 and abs(y - cy) < 0.14:
                return MAGIC[r][c], math.hypot(x - cx, y - cy)
    return None, None


root = sup.getRoot().getField("children")
robot = None
pieces = {}
for i in range(root.getCount()):
    n = root.getMFNode(i)
    if n.getTypeName() == "PeraBotPhysical":
        robot = n
    d = n.getDef()
    if d and (d.startswith("BOARD_") or d.startswith("COLLECT_")):
        pieces[d] = n

start_pos = {k: n.getPosition()[:2] for k, n in pieces.items()}
log(f"judge ready: robot={'found' if robot else 'MISSING'}, {len(pieces)} pieces")

QUIT_WHEN_DONE = "quit" in sys.argv[1:]     # test worlds only: end the simulation after the attempt
# Test runs only ("quit"): abort a Section 1 attempt that is clearly failing, instead of
# letting it wander for minutes. This layout never requires going back towards START.
S1_EXIT = (0.22, 1.10)
ABORT_REGRESS = 0             # 0 = off; m worse than the best true distance (only gross wandering: for a wide
                              # robot a legitimate detour can lead away from the exit first)
ABORT_STALL = float(os.environ.get("JUDGE_STALL", 30.0))   # s without 5 cm of new best progress
ABORT_COLLISIONS = 5           # incidents
s1_best, s1_best_t = None, 0.0
trace = []
done_at = None
touching = set()
n_collisions = 0
last_collision_t = -10.0
t_next = 0.0
last_report = -10.0
while sup.step(dt) != -1:
    t = sup.getTime()
    if robot is None:
        continue
    p = robot.getPosition()
    R = robot.getOrientation()
    yaw = math.atan2(R[3], R[0])
    if t >= t_next:
        # pitch/roll (from the rotation matrix) and height show a robot lifted off its wheels
        pitch = math.degrees(math.asin(max(-1.0, min(1.0, -R[6]))))
        roll = math.degrees(math.atan2(R[7], R[8]))
        cyl = pieces.get("COLLECT_CYLINDER")
        cz = f" cylinder_z={cyl.getPosition()[2]:.4f}" if cyl else ""
        log(f"robot true pose x={p[0]:.3f} y={p[1]:.3f} yaw={math.degrees(yaw):+.1f} "
            f"z={p[2]:.4f} pitch={pitch:+.1f} roll={roll:+.1f}{cz}")
        t_next = t + 1.0
    if int(t * 1000) % 200 < dt:
        trace.append((round(t, 2), round(p[0], 3), round(p[1], 3)))
    if QUIT_WHEN_DONE and done_at is None and p[1] < 1.20:          # still in Section 1
        dist = math.hypot(p[0] - S1_EXIT[0], p[1] - S1_EXIT[1])
        if s1_best is None or dist < s1_best - 0.05:
            s1_best, s1_best_t = dist, t
        reason = None
        if ABORT_REGRESS and dist > s1_best + ABORT_REGRESS:
            reason = f"went {dist - s1_best:.2f} m back from its best ({s1_best:.2f} m to the exit)"
        elif t - s1_best_t > ABORT_STALL:
            reason = f"no progress for {ABORT_STALL:.0f} s (best {s1_best:.2f} m to the exit)"
        elif n_collisions >= ABORT_COLLISIONS:
            reason = f"{n_collisions} collisions"
        if reason:
            log(f"ABORT: Section 1 attempt stopped - {reason}; true pose x={p[0]:.3f} y={p[1]:.3f}")
            log_f.write("TRACE " + " ".join(f"{a},{b},{c}" for a, b, c in trace) + "\n")
            log_f.flush()
            sup.simulationQuit(0)
    now = set()
    for cp in robot.getContactPoints(True):
        x, y, z = cp.getPoint()
        if z < 0.004:                      # wheels and casters on the floor
            continue
        fx = (x - p[0]) * math.cos(yaw) + (y - p[1]) * math.sin(yaw)
        key = (round(x, 2), round(y, 2))
        now.add(key)
        if key not in touching and not any(abs(key[0] - a) <= 0.02 and abs(key[1] - b) <= 0.02 for a, b in touching):
            kind = "claw contact" if fx > 0.07 else "COLLISION"
            if kind == "COLLISION":
                if t - last_collision_t > 1.0:        # one scrape = one collision incident
                    n_collisions += 1
                last_collision_t = t
            part = "?"
            try:
                pn = sup.getFromId(cp.getNodeId())
                if pn is not None:
                    f = pn.getField("name")
                    part = f.getSFString() if f is not None else pn.getTypeName()
            except Exception:
                pass
            fy = -(x - p[0]) * math.sin(yaw) + (y - p[1]) * math.cos(yaw)
            log(f"{kind} at ({x:.3f},{y:.3f}) height {z * 100:.1f} cm, robot frame "
                f"({fx * 100:+.1f},{fy * 100:+.1f}) cm, part={part}")
    touching = now
    if done_at is None and robot.getField("customData").getSFString() == "done":
        done_at = t
        last_report = -10.0
    if t - last_report >= 5.0 or (done_at is not None and t - done_at > 1.0):
        last_report = t
        moved = []
        for k, n in pieces.items():
            x, y = n.getPosition()[:2]
            if math.hypot(x - start_pos[k][0], y - start_pos[k][1]) > 0.01:
                cell, err = board_cell(x, y)
                where = f"cell {cell}, {err * 100:.1f} cm from centre" if cell else "off the board grid"
                tilt = math.degrees(math.acos(max(-1.0, min(1.0, n.getOrientation()[8]))))   # 0 = upright
                moved.append(f"{k} at ({x:.3f},{y:.3f}) {where}, tilt {tilt:.0f} deg")
        log(f"collisions so far {n_collisions}; moved pieces: {moved if moved else 'none'}")
        if done_at is not None and t - done_at > 1.0:
            log(f"FINAL: {n_collisions} collision(s); robot true pose x={p[0]:.3f} y={p[1]:.3f} "
                f"yaw={math.degrees(yaw):+.1f}")
            if QUIT_WHEN_DONE:
                log_f.write("TRACE " + " ".join(f"{a},{b},{c}" for a, b, c in trace) + "\n")
                log_f.flush()
                sup.simulationQuit(0)
            done_at = float("inf")
