"""Odometry and motion primitives - the layer the ESP32 firmware needs first.

Everything here only uses what the real robot has (see perabot_hal.py):
encoders without direction, a gyro with bias, PWM duty for the motors.

Pose is kept in the ARENA frame (metres, radians, x along the arena's long side,
y across, theta = 0 facing +x). The start pose is known from the rulebook
(robot placed in the START square), and each section re-anchors the pose on
features whose position the rulebook fixes (red transition tiles, maze cell
grid, board lines).
"""

import math

import perabot_hal as hw

# ---- firmware calibration guesses (measure these on the real robot) --------------
WHEEL_R = 0.0325
TRACK = 0.117                 # custom decks (wheel centres 117 mm apart)
M_PER_EDGE = hw.MM_PER_EDGE / 1000.0
MOTOR_DEAD_V = 1.25          # volts before a TT motor starts turning
MOTOR_K = 4.0                # wheel rad/s per volt above the dead band
MIN_TURN_DUTY = 0.30         # smallest duty that reliably spins the robot in place
TURN_MAX_W = 4.5             # rad/s in-place spin (empty claw)
TURN_DECEL = 14.0            # rad/s^2 used to start braking a spin in time
TURN_SETTLE = 0.03           # s pause after a spin
STOP_TICKS = 5               # 5 x 16 ms with no encoder edge = wheel stopped

LINE_POS = (0.025, 0.015, 0.005, -0.005, -0.015, -0.025)   # y offset of line_0..line_5 (line_0 = left), 10 mm pitch
LINE_X = 0.076               # Raykha sensor row ahead of the axle
TCS_X = 0.002                # colour sensor chip, just ahead of the axle


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class Bot:
    """Pose estimate + closed-loop (v, w) drive + blocking motion helpers."""

    def __init__(self, hal, log):
        self.hal = hal
        self.log = log
        self.x = self.y = self.th = 0.0
        self.gyro_bias = 0.0
        self.v_cmd = self.w_cmd = 0.0
        self._dir = {"left": 1, "right": 1}
        self._still = {"left": 0, "right": 0}
        self._want = {"left": 0, "right": 0}
        self._last_counts = hal.encoder_counts()
        self._duty = [0.0, 0.0]
        self.v_meas = 0.0
        self.w_meas = 0.0
        self._vi = 0.0
        self._wi = 0.0
        self.dist_total = 0.0
        self.sl = self.sr = 0.0       # signed distance rolled by each wheel (m)
        self.carrying = False

    # ------------------------------------------------------------------ core
    def set_pose(self, x, y, th=None):
        self.x, self.y = x, y
        if th is not None:
            self.th = th

    def calibrate_gyro(self, seconds=1.0):
        self.stop()
        samples = []
        end = self.hal.time() + seconds
        while self.hal.time() < end and self.hal.step():
            samples.append(self.hal.gyro_z())
        self.gyro_bias = sum(samples) / len(samples)
        self._last_counts = self.hal.encoder_counts()

    def tick(self):
        """One 16 ms control period: actuate, step, update odometry. False = sim ended."""
        self._drive_update()
        if not self.hal.step():
            raise SystemExit
        self._odometry()
        return True

    def wait(self, seconds):
        end = self.hal.time() + seconds
        while self.hal.time() < end:
            self.tick()

    def stop(self, settle=0.0):
        self.v_cmd = self.w_cmd = 0.0
        self._vi = self._wi = 0.0
        self.hal.set_motors(0, 0)
        if settle:
            self.wait(settle)

    def set_vw(self, v, w):
        self.v_cmd, self.w_cmd = v, w

    def _drive_update(self):
        dt = self.hal.dt
        if self.v_cmd == 0 and self.w_cmd == 0:
            self._vi = self._wi = 0.0
            self.hal.set_motors(0, 0)
            self._duty = [0.0, 0.0]
            return
        # slow integrators absorb motor mismatch, battery level and floor friction.
        # Not during a pure spin: a one-channel encoder can't tell a wheel that just
        # reversed from one still coasting, so "measured speed" is unreliable there and the
        # integrator would push the robot backwards/forwards while it turns.
        if self.v_cmd == 0:
            self._vi = 0.0
        else:
            self._vi += 1.2 * (self.v_cmd - self.v_meas) * dt
        self._wi += 2.0 * (self.w_cmd - self.w_meas) * dt
        self._vi = max(-0.15, min(0.15, self._vi))
        self._wi = max(-1.5, min(1.5, self._wi))
        v = self.v_cmd + self._vi
        w = self.w_cmd + self._wi
        vb = max(6.0, self.hal.battery_voltage())
        duties = []
        for wheel_v in (v - w * TRACK / 2, v + w * TRACK / 2):
            omega = wheel_v / WHEEL_R
            if abs(omega) < 0.3:
                duties.append(0.0)
                continue
            volts = MOTOR_DEAD_V + abs(omega) / MOTOR_K
            duties.append(math.copysign(min(1.0, volts / vb), omega))
        # Stop before reversing: a one-channel encoder can't see direction, so a wheel that
        # must change direction is first braked (duty 0) until its pulses stop. Every pulse
        # is then counted with the right sign (see _odometry).
        for i, side in enumerate(("left", "right")):
            want = 1 if duties[i] > 0 else -1 if duties[i] < 0 else 0
            self._want[side] = want
            if want and want != self._dir[side] and self._still[side] < STOP_TICKS:
                duties[i] = 0.0
        self._duty = duties
        self.hal.set_motors(*duties)

    def _odometry(self):
        l, r = self.hal.encoder_counts()
        dl_c, dr_c = l - self._last_counts[0], r - self._last_counts[1]
        self._last_counts = (l, r)
        signs = []
        for side, d_c, duty in (("left", dl_c, self._duty[0]), ("right", dr_c, self._duty[1])):
            # one-channel encoder: direction = commanded direction, but only switch
            # after the wheel has been seen stopped (it coasts while braking)
            self._still[side] = self._still[side] + 1 if d_c == 0 else 0
            # direction only flips once the wheel has been seen stopped (stop-before-reverse
            # in _drive_update guarantees that happens before it is driven the other way)
            want = self._want[side]
            if want and want != self._dir[side] and self._still[side] >= STOP_TICKS:
                self._dir[side] = want
            signs.append(self._dir[side])
        dl = dl_c * M_PER_EDGE * signs[0]
        dr = dr_c * M_PER_EDGE * signs[1]
        self.sl += dl
        self.sr += dr
        d = (dl + dr) / 2.0
        dt = self.hal.dt
        w = self.hal.gyro_z() - self.gyro_bias
        th_mid = self.th + w * dt / 2
        self.th = wrap(self.th + w * dt)
        self.x += d * math.cos(th_mid)
        self.y += d * math.sin(th_mid)
        self.dist_total += abs(d)
        a = 0.35
        self.v_meas += a * (d / dt - self.v_meas)
        self.w_meas += a * (w - self.w_meas)

    # ------------------------------------------------------------------ helpers
    def local(self, fx, fy):
        """Arena coordinates of a point given in the robot frame."""
        c, s = math.cos(self.th), math.sin(self.th)
        return self.x + fx * c - fy * s, self.y + fx * s + fy * c

    def turn_to(self, target, tol_deg=1.0, max_w=None):
        """Rotate in place to an absolute heading (gyro). Slower when carrying a piece:
        the claw load moves weight off the wheels and they slip."""
        if max_w is None:
            max_w = 1.5 if self.carrying else TURN_MAX_W
        t_end = self.hal.time() + 6.0
        while self.hal.time() < t_end:
            err = wrap(target - self.th)
            if abs(err) < math.radians(tol_deg) and abs(self.w_meas) < 0.3:
                break
            # fast, but decelerate early enough to stop on the target (sqrt profile)
            w = min(max_w, 5.0 * abs(err), math.sqrt(2.0 * TURN_DECEL * abs(err)))
            if w < 1.2:
                w = 1.2 if abs(err) > math.radians(tol_deg) else 0.0
            self.set_vw(0.0, math.copysign(w, err))
            self.tick()
        self.stop(TURN_SETTLE)

    def turn_by(self, angle):
        self.turn_to(wrap(self.th + angle))

    def drive(self, dist, speed=0.22, heading=None, until=None, steer=None, timeout=None):
        """Straight drive with gyro heading hold. dist < 0 drives backwards.

        until(): return True to stop early.  steer(): return a heading correction (rad)
        or None.  Returns distance actually travelled (signed)."""
        if heading is None:
            heading = self.th
        sign = 1 if dist >= 0 else -1
        x0, y0 = self.x, self.y
        t_end = self.hal.time() + (timeout if timeout else abs(dist) / max(0.05, speed) * 2.5 + 2.0)
        travelled = 0.0
        while self.hal.time() < t_end:
            travelled = math.hypot(self.x - x0, self.y - y0)
            remaining = abs(dist) - travelled
            if remaining <= 0.002 or (until and until()):
                break
            v = min(speed, 0.07 + 1.6 * remaining, 0.08 + 2.0 * travelled + 0.02)
            corr = steer() if steer else None
            target = heading + (corr if corr else 0.0)
            err = wrap(target - self.th)
            self.set_vw(sign * v, 3.0 * err)
            self.tick()
        self.stop(0.06)
        return sign * travelled

    def drive_to_xy(self, x, y, speed=0.22, until=None, reverse=False):
        """Turn towards a point then drive to it, re-aiming continuously."""
        heading = math.atan2(y - self.y, x - self.x)
        if reverse:
            heading = wrap(heading + math.pi)
        self.turn_to(heading)
        d = math.hypot(x - self.x, y - self.y)

        def steer():
            h = math.atan2(y - self.y, x - self.x)
            if reverse:
                h = wrap(h + math.pi)
            return wrap(h - heading) if math.hypot(x - self.x, y - self.y) > 0.05 else 0.0

        return self.drive(-d if reverse else d, speed, heading, until=until, steer=steer)
