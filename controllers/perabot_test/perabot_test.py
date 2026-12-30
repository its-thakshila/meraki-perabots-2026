"""Device test for PeraBotPhysical, written the way the real firmware has to work.

Uses only perabot_hal.py (encoders without direction, gyro with bias, slow sonar...).
Modes (controllerArgs of the robot node):
  demo  (default) stow claw, calibrate gyro, print sensors, drive 40 cm, turn 90 deg,
                  cycle the claw.
  grip            claw down, creep forward until the back-stop switch, grip, lift,
                  reverse, put the piece down, stow. Place the robot ~15 cm in front of a piece.
  line            follow the black line for 8 s and print the 6 line bits.
"""

import math
import os
import sys

from controller import Robot

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "perabot_main"))
import perabot_hal as hw  # noqa: E402

robot = Robot()
hal = hw.PeraBotHAL(robot, timestep_ms=16, seed=1)
mode = sys.argv[1] if len(sys.argv) > 1 else "demo"


_logfile = open("perabot_test.log", "w")


def log(*args):
    line = f"[{hal.time():6.2f}s] " + " ".join(str(a) for a in args)
    print(line, flush=True)
    _logfile.write(line + "\n")
    _logfile.flush()


# ------------------------------------------------------------------ helpers the firmware will need
heading = 0.0
gyro_offset = 0.0


def calibrate_gyro(seconds=1.0):
    global gyro_offset
    samples = []
    end = hal.time() + seconds
    while hal.time() < end and hal.step():
        samples.append(hal.gyro_z())
    gyro_offset = sum(samples) / len(samples)
    log(f"gyro offset {math.degrees(gyro_offset):+.3f} deg/s from {len(samples)} samples")


def tick():
    """One control step: integrate heading from the calibrated gyro."""
    global heading
    ok = hal.step()
    heading += (hal.gyro_z() - gyro_offset) * hal.dt
    return ok


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def drive_straight(distance_m, duty=0.45, forward=True):
    """Encoder distance (direction from our own command) + gyro heading hold."""
    target_heading = heading
    l0, r0 = hal.encoder_counts()
    sign = 1 if forward else -1
    while tick():
        l, r = hal.encoder_counts()
        dist = ((l - l0) + (r - r0)) / 2 * hw.MM_PER_EDGE / 1000
        if dist >= distance_m:
            break
        corr = 1.2 * wrap(target_heading - heading)
        # never ramp below ~2 V at the motor: TT motors do not turn under ~1.2 V (dead band)
        ramp = min(1.0, 0.65 + dist / 0.08) * min(1.0, 0.65 + (distance_m - dist) / 0.10)
        hal.set_motors(sign * duty * ramp - corr, sign * duty * ramp + corr)
    hal.set_motors(0, 0)
    for _ in range(15):
        tick()
    l, r = hal.encoder_counts()
    return ((l - l0) + (r - r0)) / 2 * hw.MM_PER_EDGE / 1000, (l - l0, r - r0)


def turn(angle_deg, duty=0.40):
    target = heading + math.radians(angle_deg)
    while tick():
        err = wrap(target - heading)
        rate = abs(hal.gyro_z() - gyro_offset)
        if abs(err) < max(math.radians(1.0), rate * 0.05):   # stop early: the robot coasts
            break
        cmd = max(0.30, min(duty, 1.0 * abs(err))) * (1 if err > 0 else -1)
        hal.set_motors(-cmd, cmd)
    hal.set_motors(0, 0)
    for _ in range(20):
        tick()
    return math.degrees(wrap(heading - target))


def snapshot():
    log("sonar  F/B/L/R (m):", hal.sonar("front"), hal.sonar("rear"), hal.sonar("left"), hal.sonar("right"))
    log("tof    L/R (mm):  ", hal.tof("left"), hal.tof("right"))
    log("line bits / raw:  ", hal.line_bits(), hal.line_raw())
    log("colour r,g,b,c:   ", hal.color_raw())
    log("encoders:         ", hal.encoder_counts(), " battery:", hal.battery_voltage(), "V")


def claw(angle, settle=0.6, label=""):
    hal.servo_write(angle)
    end = hal.time() + settle
    while hal.time() < end and tick():
        pass
    s = hal.claw_state()
    log(f"claw {label:6s} servo={hal.servo_angle():5.1f}  carriage={s['carriage_deg']:6.1f} deg  "
        f"jaw={s['jaw_deg']:5.1f} deg  blocked={s['jaw_blocked']}  backstop={hal.backstop_pressed()}")


# ------------------------------------------------------------------ modes
log(f"mode={mode}")
if mode == "raw":
    for _ in range(12):
        hal.step()
        log("accel", [round(a, 2) for a in hal.accel()], "carriage", round(hal.claw_state()["carriage_deg"], 1))
claw(hw.SERVO_STOW, 0.5, "stow")
calibrate_gyro()

if mode == "demo":
    hal.wait(0.2)
    snapshot()
    d, counts = drive_straight(0.40)
    log(f"drove {d:.3f} m (encoders say), counts L/R {counts}, heading drift {math.degrees(heading):+.2f} deg")
    err = turn(90)
    log(f"turned 90 deg left: gyro heading {math.degrees(heading):+.2f} deg, error {err:+.2f} deg")
    snapshot()
    for a, n in ((hw.SERVO_OPEN, "open"), (hw.SERVO_GRIP, "grip"), (hw.SERVO_CARRY, "carry"),
                 (hw.SERVO_OPEN, "open"), (hw.SERVO_STOW, "stow")):
        claw(a, 0.8, n)
    log("demo done")

elif mode == "grip":
    claw(hw.SERVO_OPEN, 1.0, "open")
    l0, r0 = hal.encoder_counts()
    while tick() and not hal.backstop_pressed():
        l, r = hal.encoder_counts()
        if ((l - l0) + (r - r0)) / 2 * hw.MM_PER_EDGE > 300:
            log("no piece found within 30 cm")
            break
        hal.set_motors(0.30, 0.30)
    hal.set_motors(0, 0)
    log("back-stop pressed:", hal.backstop_pressed())
    claw(hw.SERVO_GRIP, 0.6, "grip")
    claw(hw.SERVO_CARRY, 0.8, "carry")
    d, _ = drive_straight(0.15, duty=0.40, forward=False)
    st = hal.claw_state()
    log(f"reversed {d:.3f} m; jaw={st['jaw_deg']:.1f} deg blocked={st['jaw_blocked']} "
        f"({'piece still held' if st['jaw_blocked'] else 'piece LOST'})")
    claw(hw.SERVO_OPEN, 1.0, "place")
    drive_straight(0.08, duty=0.35, forward=False)
    claw(hw.SERVO_STOW, 1.0, "stow")
    log("grip test done")

elif mode == "raw":
    names = ["sonar_front", "sonar_rear", "sonar_left", "sonar_right", "tof_left", "tof_right"] + \
            [f"line_{i}" for i in range(5)]
    for _ in range(3):
        hal.wait(0.3)
        log({n: round(robot.getDevice(n).getValue(), 4) for n in names})
        log("accel", [round(a, 2) for a in hal.accel()], "colour", hal.color_raw())

elif mode == "line":
    end = hal.time() + 8.0
    last = None
    while tick() and hal.time() < end:
        bits = hal.line_bits()
        weights = [-2, -1, 0, 1, 2]
        n = sum(bits)
        if n:
            pos = sum(w * b for w, b in zip(weights, bits)) / n
            last = pos
        else:
            pos = last if last is not None else 0
        corr = 0.12 * pos
        hal.set_motors(0.38 + corr, 0.38 - corr)
        if int(hal.time() * 1000) % 500 < 16:
            log("line", bits, hal.line_raw())
    hal.set_motors(0, 0)
    log("line test done")

while tick():
    pass
