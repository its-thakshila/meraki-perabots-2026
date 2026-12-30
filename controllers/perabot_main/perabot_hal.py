"""Hardware-model layer (HAL) for the PeraBotPhysical robot in Webots.

Your controller talks to this class the way the ESP32 firmware will talk to the real
parts, NOT to perfect Webots devices. Each method mirrors one real component and adds
its known imperfections:

  set_motors(l, r)    TB6612 PWM duty -1..1 -> TT motor model: battery voltage, ~1 V
                      dead band, left/right speed mismatch, 60 ms response lag.
  encoder_counts()    LM393 + 20-slot disc: 40 edges per wheel turn, NO direction,
                      occasional extra edge (comparator chatter).
  sonar(name)         HC-SR04: fired in opposite-facing pairs every 30 ms, so each
                      reading is up to 60 ms old; None = no echo (timeout / angled wall).
  tof(name)           VL53L0X: ~33 ms per reading, millimetres, None when out of range.
  line_bits()         6 x TCRT5000 (Raykha S8 D1-D6): digital 1 = dark under the sensor.
  color_raw()         TCS34725: (r, g, b, clear) counts, 24 ms integration.
  gyro_z(), accel()   MPU6050: per-boot bias, bias random walk, noise, 16-bit steps.
  servo_write(deg)    MG90S + tendon claw: one angle drives close->lift / lower->open.
  battery_voltage()   2S Li-ion with load sag, read through a divider + ADC noise.
  button(key)         'start' = S key, 'calibrate' = C key (click the 3D view first).
  set_led(name, on)   'blue', 'green', 'red'.

Tune the CONSTANTS below to match measurements from your real robot.
"""

import math
import random

from controller import Keyboard

# ----------------------------------------------------------------------------- constants
WHEEL_DIAMETER = 0.065
ENCODER_EDGES_PER_REV = 40               # 20 slots, both edges counted
MM_PER_EDGE = math.pi * WHEEL_DIAMETER * 1000 / ENCODER_EDGES_PER_REV   # ~5.1 mm
TRACK_WIDTH = 0.117                      # wheel centre to wheel centre (custom decks)

# TT motor (1:48, rated 3-6 V, ~200 rpm @ 6 V no load)
MOTOR_RAD_S_PER_VOLT = 21.0 / 5.0        # speed per volt above the dead band
MOTOR_DEADBAND_V = 1.0
MOTOR_TAU = 0.06                         # s, first-order response
MOTOR_GAIN = {"left": 1.00, "right": 0.94}   # the two motors are never identical
DRIVER_DROP_V = 0.15                     # TB6612 MOSFET drop

ENCODER_GLITCH_PROB = 0.002              # chance an edge is double-counted

SONAR_PAIRS = (("sonar_front", "sonar_rear"), ("sonar_left", "sonar_right"))
SONAR_PAIR_PERIOD = 0.030                # fire one pair every 30 ms -> 60 ms full cycle
SONAR_MAX_RANGE = 0.60                   # echo timeout set in firmware
SONAR_MIN_RANGE = 0.025                  # HC-SR04 blind zone (datasheet 2 cm, ringing up to ~2.5)
SONAR_DROPOUT_PROB = 0.02

TOF_PERIOD = 0.033
TOF_MAX_MM = 1200
TOF_MIN_MM = 30                          # VL53L0X blind zone: closer reads as ~30 mm

TCS_PERIOD = 0.024
TCS_COUNTS_PER_LEVEL = 30.0              # raw count scale (gain 4x, 24 ms)

GYRO_BIAS_MAX = math.radians(2.0)        # uncalibrated offset at power-on
GYRO_BIAS_WALK = math.radians(0.004)     # rad/s per sqrt(s)
GYRO_NOISE = math.radians(0.05)          # rad/s rms per sample
GYRO_LSB = math.radians(1.0 / 65.5)      # +/-500 deg/s range
ACCEL_BIAS_MAX = 0.08
ACCEL_NOISE = 0.03
ACCEL_LSB = 9.81 / 8192.0                # +/-4 g range

LINE_THRESHOLD = 150                     # comparator trip point (the module's potentiometer)
LINE_N = 6                               # Raykha S8, middle six channels (D1-D6)

# Claw: MG90S + tendon. Angles in degrees for the servo, radians for the joints.
SERVO_SPEED = math.radians(600)          # 0.1 s / 60 deg
HORN_RADIUS = 0.007                      # tendon spool pitch radius on the horn (P7)
JAW_OPEN = math.radians(-11)             # jaw closure angle (positive = closing)
JAW_CLOSED = math.radians(8)
TENDON_FOR_JAWS = 0.00365                # 11.0 mm effective jaw lever x 19 deg, open -> fully closed
LIFT_RADIUS = 0.006                      # drum pitch radius on the carriage hinge
CARRIAGE_DOWN = 0.960                    # rad, arm 55 deg down, resting on the bracket ledges
CARRIAGE_STOW = -1.600                   # rad, folded upright (146.7 deg swing)

SERVO_OPEN = 0.0                         # released: carriage down, jaws open
SERVO_GRIP = 21.0                        # jaws squeeze a 50 mm piece (carriage lifts < 3 deg)
SERVO_CARRY = 33.0                       # carriage up 10-17 deg (27 left ~1 mm spare tendon: piece slipped to the floor)
SERVO_STOW = 156.0                       # folded up for sections 1 and 2

BATTERY_FULL = 8.2
BATTERY_EMPTY_AFTER_S = 3600.0           # rough: ~1 h of driving per charge
BATTERY_SAG_PER_DUTY = 0.35              # V lost at full motor load


class PeraBotHAL:
    def __init__(self, robot, timestep_ms=16, seed=None):
        self.robot = robot
        self.dt_ms = int(timestep_ms)
        self.dt = self.dt_ms / 1000.0
        self.rng = random.Random(seed)
        dev = robot.getDevice

        # drive
        self._motor = {"left": dev("left_motor"), "right": dev("right_motor")}
        for m in self._motor.values():
            m.setPosition(float("inf"))
            m.setVelocity(0.0)
        self._enc = {"left": dev("left_encoder"), "right": dev("right_encoder")}
        for e in self._enc.values():
            e.enable(self.dt_ms)
        self._duty = {"left": 0.0, "right": 0.0}
        self._omega = {"left": 0.0, "right": 0.0}
        self._enc_last = {"left": None, "right": None}
        self._enc_count = {"left": 0, "right": 0}

        # sensors
        self._sonar_dev = {n: dev(n) for pair in SONAR_PAIRS for n in pair}
        self._tof_dev = {n: dev(n) for n in ("tof_left", "tof_right")}
        self._line_dev = [dev(f"line_{i}") for i in range(LINE_N)]
        for d in list(self._sonar_dev.values()) + list(self._tof_dev.values()) + self._line_dev:
            d.enable(self.dt_ms)
        self._cam = dev("tcs34725")
        self._cam.enable(max(self.dt_ms, 16))
        self._gyro = dev("mpu6050_gyro")
        self._gyro.enable(self.dt_ms)
        self._accel = dev("mpu6050_accel")
        self._accel.enable(self.dt_ms)
        self._backstop = dev("backstop_ir")   # HW-201 looking down at the piece top (Rev D)
        self._backstop.enable(self.dt_ms)

        self._sonar = {n: None for n in self._sonar_dev}
        self._sonar_next_pair = 0
        self._sonar_next_t = 0.0
        self._tof = {n: None for n in self._tof_dev}
        self._tof_next_t = 0.0
        self._tcs = (0, 0, 0, 0)
        self._tcs_next_t = 0.0

        self._gyro_bias = [self.rng.uniform(-GYRO_BIAS_MAX, GYRO_BIAS_MAX) for _ in range(3)]
        self._accel_bias = [self.rng.uniform(-ACCEL_BIAS_MAX, ACCEL_BIAS_MAX) for _ in range(3)]

        # claw
        self._carriage = dev("claw_carriage_motor")
        self._carriage_pos = dev("claw_carriage_sensor")
        self._carriage_pos.enable(self.dt_ms)
        self._jaw_m = {"left": dev("jaw_left_motor"), "right": dev("jaw_right_motor")}
        self._jaw_s = {"left": dev("jaw_left_sensor"), "right": dev("jaw_right_sensor")}
        for s in self._jaw_s.values():
            s.enable(self.dt_ms)
        self._servo_target = math.radians(SERVO_STOW)
        self._servo_angle = math.radians(SERVO_STOW)
        self._jaw_blocked = False

        self._leds = {c: dev(f"led_{c}") for c in ("blue", "green", "red")}

        self._kb = robot.getKeyboard()
        self._kb.enable(self.dt_ms)
        self._keys = set()

        self._t0 = robot.getTime()
        self._load = 0.0

    # ------------------------------------------------------------------ main loop
    def step(self):
        """Advance one control period. Returns False when the simulation ends."""
        self._update_actuators()
        if self.robot.step(self.dt_ms) == -1:
            return False
        self._update_sensors()
        return True

    def wait(self, seconds):
        end = self.time() + seconds
        while self.time() < end:
            if not self.step():
                return False
        return True

    def time(self):
        return self.robot.getTime() - self._t0

    # ------------------------------------------------------------------ drive
    def set_motors(self, left_duty, right_duty):
        """PWM duty for each wheel, -1..1 (sign = direction pins)."""
        self._duty["left"] = max(-1.0, min(1.0, float(left_duty)))
        self._duty["right"] = max(-1.0, min(1.0, float(right_duty)))

    def encoder_counts(self):
        """(left, right) edge counts since boot. Always increasing: no direction info."""
        return self._enc_count["left"], self._enc_count["right"]

    # ------------------------------------------------------------------ sensors
    def sonar(self, name):
        """Latest HC-SR04 distance in metres, or None (no echo). name: front/rear/left/right."""
        return self._sonar["sonar_" + name]

    def tof(self, name):
        """Latest VL53L0X distance in mm, or None (out of range). name: left/right."""
        return self._tof["tof_" + name]

    def line_bits(self):
        """6 digital line-sensor outputs, left to right; 1 = dark (black line) underneath."""
        return [1 if self._line_raw(i) < LINE_THRESHOLD else 0 for i in range(LINE_N)]

    def line_raw(self):
        """Analog values before the comparator (for tuning LINE_THRESHOLD only)."""
        return [round(self._line_raw(i)) for i in range(LINE_N)]

    def color_raw(self):
        """TCS34725 (red, green, blue, clear) raw counts."""
        return self._tcs

    def gyro_z(self):
        """MPU6050 yaw rate in rad/s (positive = turning left)."""
        return self._gyro_reading()[2]

    def gyro(self):
        return self._gyro_reading()

    def accel(self):
        raw = self._accel.getValues()
        out = []
        for i in range(3):
            v = raw[i] + self._accel_bias[i] + self.rng.gauss(0, ACCEL_NOISE)
            out.append(round(v / ACCEL_LSB) * ACCEL_LSB)
        return out

    def backstop_pressed(self):
        return self._backstop.getValue() > 0.5

    def battery_voltage(self):
        v = BATTERY_FULL - 1.0 * min(1.0, self.time() / BATTERY_EMPTY_AFTER_S) - BATTERY_SAG_PER_DUTY * self._load
        return round(v + self.rng.gauss(0, 0.02), 2)

    def button(self, which):
        key = {"start": ord("S"), "calibrate": ord("C")}[which]
        return key in self._keys

    def set_led(self, colour, on):
        self._leds[colour].set(1 if on else 0)

    # ------------------------------------------------------------------ claw
    def servo_write(self, degrees):
        """Command the claw servo (0..180). Use SERVO_OPEN/GRIP/CARRY/STOW."""
        self._servo_target = math.radians(max(0.0, min(180.0, degrees)))

    def servo_angle(self):
        return math.degrees(self._servo_angle)

    def claw_state(self):
        """Ground-truth joint angles, for debugging the model only (the real robot can't read these)."""
        jl, jr = self._jaw_s["left"].getValue(), self._jaw_s["right"].getValue()
        return {"carriage_deg": math.degrees(self._carriage_pos.getValue()),
                "jaw_deg": math.degrees((-jl + jr) / 2.0),
                "jaw_blocked": self._jaw_blocked}

    # ------------------------------------------------------------------ internals
    def _update_actuators(self):
        v_batt = self.battery_voltage()
        self._load = (abs(self._duty["left"]) + abs(self._duty["right"])) / 2.0
        for side in ("left", "right"):
            v = self._duty[side] * v_batt
            mag = max(0.0, abs(v) - DRIVER_DROP_V - MOTOR_DEADBAND_V)
            target = math.copysign(mag * MOTOR_RAD_S_PER_VOLT * MOTOR_GAIN[side], v)
            self._omega[side] += (target - self._omega[side]) * min(1.0, self.dt / MOTOR_TAU)
            m = self._motor[side]
            m.setVelocity(max(-m.getMaxVelocity(), min(m.getMaxVelocity(), self._omega[side])))
        self._update_claw()

    def _update_claw(self):
        err = self._servo_target - self._servo_angle
        step = SERVO_SPEED * self.dt
        self._servo_angle += max(-step, min(step, err))

        pull = HORN_RADIUS * self._servo_angle
        span = JAW_CLOSED - JAW_OPEN
        jaw_cmd = JAW_OPEN + span * min(1.0, pull / TENDON_FOR_JAWS)
        jaw_act = (-self._jaw_s["left"].getValue() + self._jaw_s["right"].getValue()) / 2.0
        gap = jaw_cmd - jaw_act
        if gap > math.radians(2.0):
            self._jaw_blocked = True
        elif gap < math.radians(0.8):
            self._jaw_blocked = False
        if self._jaw_blocked:
            used = TENDON_FOR_JAWS * max(0.0, min(1.0, (jaw_act - JAW_OPEN) / span))
        else:
            used = min(pull, TENDON_FOR_JAWS)
        lift = max(0.0, pull - used) / LIFT_RADIUS
        self._carriage.setPosition(max(CARRIAGE_STOW, CARRIAGE_DOWN - lift))
        self._jaw_m["left"].setPosition(-jaw_cmd)
        self._jaw_m["right"].setPosition(jaw_cmd)

    def _update_sensors(self):
        t = self.time()
        for side in ("left", "right"):
            pos = self._enc[side].getValue()
            if math.isnan(pos):
                continue
            q = round(pos / (2 * math.pi / ENCODER_EDGES_PER_REV))
            last = self._enc_last[side]
            if last is not None and q != last:
                edges = abs(q - last)
                edges += sum(1 for _ in range(edges) if self.rng.random() < ENCODER_GLITCH_PROB)
                self._enc_count[side] += edges
            self._enc_last[side] = q

        if t >= self._sonar_next_t:
            for name in SONAR_PAIRS[self._sonar_next_pair]:
                d = self._sonar_dev[name].getValue()
                if d < SONAR_MIN_RANGE and self.rng.random() < 0.5:
                    # HC-SR04 blind zone: closer than ~2 cm the echo returns while the
                    # transmitter is still ringing - often no valid echo at all
                    self._sonar[name] = None
                elif d >= SONAR_MAX_RANGE or self.rng.random() < SONAR_DROPOUT_PROB:
                    self._sonar[name] = None
                else:
                    self._sonar[name] = round(d, 3)
            self._sonar_next_pair = 1 - self._sonar_next_pair
            self._sonar_next_t = t + SONAR_PAIR_PERIOD

        if t >= self._tof_next_t:
            for name, d in self._tof_dev.items():
                mm = d.getValue()
                # VL53L0X blind zone: closer than ~30 mm it still reports a small (inaccurate)
                # number, it does NOT report "out of range"
                self._tof[name] = None if mm > TOF_MAX_MM else max(TOF_MIN_MM, int(mm))
            self._tof_next_t = t + TOF_PERIOD

        if t >= self._tcs_next_t:
            img = self._cam.getImage()
            if img:
                w, h = self._cam.getWidth(), self._cam.getHeight()
                r = g = b = 0
                for y in range(h):
                    for x in range(w):
                        r += self._cam.imageGetRed(img, w, x, y)
                        g += self._cam.imageGetGreen(img, w, x, y)
                        b += self._cam.imageGetBlue(img, w, x, y)
                n = w * h
                k = TCS_COUNTS_PER_LEVEL
                rr, gg, bb = (int(max(0, c / n * k * self.rng.gauss(1, 0.01))) for c in (r, g, b))
                self._tcs = (rr, gg, bb, rr + gg + bb)
            self._tcs_next_t = t + TCS_PERIOD

        dt = self.dt
        for i in range(3):
            self._gyro_bias[i] += self.rng.gauss(0, GYRO_BIAS_WALK * math.sqrt(dt))

        self._keys.clear()
        k = self._kb.getKey()
        while k != -1:
            self._keys.add(k & Keyboard.KEY)
            k = self._kb.getKey()

    def _gyro_reading(self):
        raw = self._gyro.getValues()
        out = []
        for i in range(3):
            v = raw[i] + self._gyro_bias[i] + self.rng.gauss(0, GYRO_NOISE)
            out.append(round(v / GYRO_LSB) * GYRO_LSB)
        return out

    def _line_raw(self, i):
        return self._line_dev[i].getValue()
