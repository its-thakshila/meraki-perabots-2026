"""PeraBots 2026 final round - mission controller for the physical robot's digital twin.

Runs on PeraBotPhysical through perabot_hal.py, so it only uses what the real robot has.
Structure (one module per trial, mirrors the planned ESP32 firmware):

    motion.py      odometry (encoders + gyro) and drive/turn primitives
    perception.py  colour classification, line position
    section1.py    Trial 1 - obstacle field (occupancy grid + A*)
    maze.py        Trial 2 - maze exploration, tile counts, shortest-path turn counting
    board.py       Trial 3 - magic square, pick, route on grid lines, place, END

controllerArgs (optional) choose where the attempt starts, like a judge-ordered restart:
    []                        full run from START
    ["s2"]                    start at the maze entrance (in front of the red tile)
    ["s3"]                    start in the maze exit cell, clues read from clues.json
    ["s3", B, G, R, L]        start in the maze exit cell with these clues
Clues found in the maze are saved to clues.json (on the ESP32: NVS flash), so a
restart at Trial 3 still knows them.
"""

import json
import math
import os
import sys

from controller import Robot

import perabot_hal as hw
from motion import Bot

HERE = os.path.dirname(os.path.abspath(__file__))
CLUES_FILE = os.path.join(HERE, "clues.json")

START_POSE = (2.315, 0.125, math.pi / 2)        # fallback only: start_localize finds the real one
MAZE_ENTRY_POSE = (0.22, 1.05, math.pi / 2)     # in front of the Section 1 -> 2 tile
MAZE_EXIT_POSE = (2.21, 2.205, math.pi / 2)     # centre of the maze exit cell

robot = Robot()
_seed = next((int(a[5:]) for a in sys.argv[1:] if a.startswith("seed=")), None)   # repeatable runs
sys.argv = [a for a in sys.argv if not a.startswith("seed=")]
hal = hw.PeraBotHAL(robot, timestep_ms=16, seed=_seed)
_log = open(os.path.join(HERE, "run.log"), "w")


def log(msg):
    line = f"[{hal.time():7.2f}s] {msg}"
    print(line, flush=True)
    _log.write(line + "\n")
    _log.flush()


def main():
    args = sys.argv[1:]
    start = args[0] if args else "s1"
    bot = Bot(hal, log)
    hal.servo_write(hw.SERVO_STOW)
    bot.calibrate_gyro(1.0)
    log(f"start={start} gyro bias {math.degrees(bot.gyro_bias):+.2f} deg/s battery {hal.battery_voltage()} V")
    t0 = hal.time()

    clues = None
    if start == "s1":
        import section1
        import start_localize
        if not start_localize.localize_start(bot, log):    # any orientation in START
            log("START: falling back to the default START pose (facing +y)")
            bot.set_pose(*START_POSE)
        if "startonly" in args:                            # test mode: localisation only
            log(f"START-ONLY: estimate x={bot.x:.3f} y={bot.y:.3f} heading={math.degrees(bot.th):+.1f}")
            return
        s1 = section1.Section1(bot, log)
        ok = s1.run() if "s1orig" in args else s1.run_mapfirst()
        log(f"Trial 1 {'done' if ok else 'FAILED'} in {hal.time() - t0:.1f}s, travelled {bot.dist_total:.2f} m")
        if not ok or "s1only" in args:
            return
        start = "s2"
    elif start == "s2":
        bot.set_pose(*MAZE_ENTRY_POSE)

    if start == "s2":
        import maze
        t1 = hal.time()
        clues = maze.Maze(bot, log).run()
        log(f"Trial 2 {'done' if clues else 'FAILED'} in {hal.time() - t1:.1f}s")
        if not clues:
            return
        with open(CLUES_FILE, "w") as f:
            json.dump(clues, f)
        start = "s3"
    elif start == "s3":
        bot.set_pose(*MAZE_EXIT_POSE)
        if len(args) == 5:
            clues = dict(zip(("blue", "green", "right", "left"), map(int, args[1:])))
        else:
            with open(CLUES_FILE) as f:
                clues = json.load(f)

    import board
    t2 = hal.time()
    ok = board.Section3(bot, log).run(clues)
    log(f"Trial 3 {'done' if ok else 'FAILED'} in {hal.time() - t2:.1f}s")
    log(f"MISSION {'COMPLETE' if ok else 'INCOMPLETE'}: total {hal.time() - t0:.1f}s, "
        f"distance {bot.dist_total:.2f} m")


try:
    main()
except SystemExit:
    pass
robot.setCustomData("done")       # lets the simulation judge know the attempt is over
bot_idle = True
while hal.step():
    hal.set_motors(0, 0)
