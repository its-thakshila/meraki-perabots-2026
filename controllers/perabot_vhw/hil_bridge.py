"""Hardware-in-the-loop bridge: the REAL ESP32 (firmware built with `pio run -e hil`) drives the
Webots robot over its USB serial port. Used by perabot_vhw.py when PERABOT_HIL_PORT is set
(tools/run_hil.py sets it).

The ESP32 runs the whole firmware at its own speed; only hw.cpp is replaced (hw_hil.cpp). So this
side turns Webots physics into what each hw:: driver would return (sonar metres, ToF mm, line
bits, TCS34725 counts, gyro deg/s with bias, encoder edges, buttons, battery volts), and turns the
ESP32's motor duty / servo pulse / LEDs back into Webots motion. The device maths copy
sim/vhw/vhw_devices.cpp so a HIL run and a virtual-electronics run see the same sensors.

Webots must run in real time (the ESP32 can't be paused): the loop also sleeps to keep simulated
time on the wall clock and logs when the PC falls behind.
"""
import math
import os
import random
import struct
import time

import serial

import perabot_hal as hm

H_FMT = "<4sI4f2hBB4HfIIf4bBB"         # firmware/src/hw_hil.cpp HFrame
A_FMT = "<4sI2f2BBBfIIB"               # HAct
H_SIZE, A_SIZE = struct.calcsize(H_FMT), struct.calcsize(A_FMT)
EDGES_PER_REV = 40                     # 20-slot disc, both edges
LINE_THRESHOLD = 150                   # netlist.json line.threshold (raw < threshold = dark)


def cell_ocv(s):
    S = [0.0, 0.1, 0.3, 0.5, 0.7, 0.9, 1.0]
    V = [3.00, 3.55, 3.70, 3.80, 3.92, 4.08, 4.20]
    s = min(1.0, max(0.0, s))
    for i in range(6):
        if s <= S[i + 1]:
            return V[i] + (V[i + 1] - V[i]) * (s - S[i]) / (S[i + 1] - S[i])
    return 4.2


class HilBridge:
    def __init__(self, base):
        self.b = base                       # the perabot_vhw.Bridge (Webots robot, HAL, logs, button script)
        self.rng = random.Random(base.seed)
        self.port = os.environ["PERABOT_HIL_PORT"]
        self.sonar = [-1.0] * 4
        self.tof = [-1] * 2
        self.gbias = self.rng.uniform(-2.0, 2.0)          # deg/s, like the vhw MPU6050
        self.edges = [0, 0]
        self.q_last = [None, None]
        self.soc = base.soc
        self.i_batt = 0.3
        self.vbat = 2 * cell_ocv(self.soc)
        self.act = None
        self.rx = b""
        self.text = b""
        self.n_act = 0
        self.stat_t = 0.0
        self.gap_max = 0
        self.heap_min = 1 << 30
        self.lag_max = 0.0
        self.esp_t0 = None
        self.tick = 0
        self.act_tick = 0
        self.lat_sum = self.lat_n = 0

    # ------------------------------------------------------------------ serial
    def open(self):
        s = serial.Serial()
        s.port, s.baudrate, s.timeout, s.write_timeout = self.port, 921600, 0, 0.05
        s.dtr = False
        s.rts = False
        s.open()
        s.rts = True                         # pulse EN: the ESP32 boots fresh for every run
        time.sleep(0.12)
        s.rts = False
        self.ser = s
        self.b.note(f"HIL: real ESP32 on {self.port} reset; waiting for it to boot")

    def pump(self):
        """Read everything waiting: HAct frames apply, the rest is firmware log text."""
        try:
            data = self.ser.read(self.ser.in_waiting or 0)
        except serial.SerialException as e:
            self.b.note(f"HIL: serial error {e}")
            return
        self.rx += data
        while True:
            i = self.rx.find(b"HILA")
            if i < 0:
                keep = 3 if self.rx[-3:] and b"HILA".startswith(self.rx[-3:]) else 0
                cut = len(self.rx) - keep
                self.text += self.rx[:cut]
                self.rx = self.rx[cut:]
                break
            if len(self.rx) - i < A_SIZE:
                self.text += self.rx[:i]
                self.rx = self.rx[i:]
                break
            frame = self.rx[i:i + A_SIZE]
            if sum(frame[:-1]) & 0xFF == frame[-1]:
                self.text += self.rx[:i]
                self.rx = self.rx[i + A_SIZE:]
                self.on_act(struct.unpack(A_FMT, frame))
            else:                            # "HILA" inside text, or a damaged frame
                self.text += self.rx[:i + 1]
                self.rx = self.rx[i + 1:]
        while b"\n" in self.text:
            line, self.text = self.text.split(b"\n", 1)
            line = bytes(c for c in line if 32 <= c < 127 or c == 9).decode("ascii").strip()
            if line:
                self.b.fw_line(line)

    def on_act(self, a):
        _, tick, dl, dr, ml, mr, leds, _pad, servo_us, gap, heap, _chk = a
        if self.esp_t0 is None:
            self.esp_t0 = self.b.robot.getTime()
            self.b.boot_t = self.esp_t0              # scripted button presses count from here
            self.b.note("HIL: ESP32 is answering")
        self.act = (dl, dr, ml, mr, leds, servo_us)
        self.act_tick = tick
        self.n_act += 1
        self.gap_max = max(self.gap_max, gap)
        self.heap_min = min(self.heap_min, heap)

    # ------------------------------------------------------------------ physics -> driver values
    def frame(self, tick, nvs_cmd, clues):
        h, rng = self.b.hal, self.rng
        if tick % 2 == 0:                    # a sonar pair fires every 30 ms (front+rear, then left+right)
            for k in ((0, 1) if tick % 4 == 0 else (2, 3)):
                d = h._sonar_dev["sonar_" + ("front", "rear", "left", "right")[k]].getValue()
                none = d >= 4.0 or rng.random() < 0.02 or (d < 0.025 and rng.random() < 0.5)
                if not none:
                    d = max(d, 0.02) + rng.gauss(0, 3e-6 * 343 / 2)
                self.sonar[k] = -1.0 if none or d > 0.60 else d    # firmware: 3.5 ms echo timeout
            for k, n in enumerate(("tof_left", "tof_right")):     # ~33 ms ranging budget
                mm = h._tof_dev[n].getValue()
                self.tof[k] = -1 if (mm > 1200 or mm <= 0) else int(max(30.0, mm * (1 + rng.gauss(0, 0.015)) + rng.gauss(0, 2)))
        line = 0
        for k in range(6):
            if h._line_raw(k) < LINE_THRESHOLD:
                line |= 1 << k
        cam = [0.0, 0.0, 0.0]
        img = h._cam.getImage()
        if img:
            w, hh = h._cam.getWidth(), h._cam.getHeight()
            for y in range(hh):
                for x in range(w):
                    cam[0] += h._cam.imageGetRed(img, w, x, y)
                    cam[1] += h._cam.imageGetGreen(img, w, x, y)
                    cam[2] += h._cam.imageGetBlue(img, w, x, y)
            cam = [c / (w * hh) for c in cam]
        rgb = [int(max(0.0, min(10240.0, c * 30.0 * (1 + rng.gauss(0, 0.01))))) for c in cam]   # 24 ms, 4x
        rgbc = rgb + [min(10240, sum(rgb))]
        self.gbias += rng.gauss(0, 0.004 * math.sqrt(self.b.dt))
        gz = math.degrees(h._gyro.getValues()[2]) + self.gbias + rng.gauss(0, 0.05)
        gz = max(-500.0, min(500.0, round(gz * 65.5) / 65.5))            # +-500 deg/s range, 16-bit
        step = 2 * math.pi / EDGES_PER_REV
        for i, side in enumerate(("left", "right")):
            a = h._enc[side].getValue()
            q = 0 if math.isnan(a) else math.floor(a / step)
            if self.q_last[i] is not None:
                self.edges[i] += abs(q - self.q_last[i])
            self.q_last[i] = q
        keys = self.b.keys_now()
        keys = (1 if keys[0] else 0) | (2 if keys[1] else 0) | (4 if h._backstop.getValue() > 0.5 else 0)
        f = struct.pack(H_FMT[:-1], b"HILS", tick, *self.sonar, *self.tof, line, keys, *rgbc, gz,
                        self.edges[0] & 0xFFFFFFFF, self.edges[1] & 0xFFFFFFFF, self.vbat, *clues, nvs_cmd)
        return f + bytes([sum(f) & 0xFF])

    # ------------------------------------------------------------------ driver commands -> physics
    def apply(self):
        h = self.b.hal
        dl, dr, ml, mr, leds, servo_us = self.act if self.act else (0.0, 0.0, 0, 0, 0, 0.0)
        if self.act:                         # how old the sensor frame behind this command is
            self.lat_sum += self.tick - self.act_tick
            self.lat_n += 1
        i_m = 0.0
        for side, duty, mode in (("left", dl, ml), ("right", dr, mr)):
            V = math.copysign(max(0.0, abs(duty) * self.vbat - 0.15), duty) if mode == 1 else 0.0
            i_m += abs(duty) * max(0.0, (abs(V) - 0.238 * abs(h._omega[side])) / 7.5 + 0.10) if mode == 1 else 0.0
            if mode == 1:
                mag = max(0.0, abs(V) - hm.MOTOR_DEADBAND_V)
                target, tau = math.copysign(mag * hm.MOTOR_RAD_S_PER_VOLT * hm.MOTOR_GAIN[side], V), hm.MOTOR_TAU
            elif mode == 2:
                target, tau = 0.0, 0.02
            else:
                target, tau = 0.0, 0.35
            h._omega[side] += (target - h._omega[side]) * min(1.0, self.b.dt / tau)
            m = h._motor[side]
            m.setVelocity(max(-m.getMaxVelocity(), min(m.getMaxVelocity(), h._omega[side])))
        if servo_us > 0:
            h._servo_target = math.radians(max(0.0, min(180.0, (servo_us - 500.0) / 1900.0 * 180.0)))
        h._update_claw()
        h.set_led("blue", leds & 1)
        h.set_led("green", leds & 2)
        h.set_led("red", leds & 4)
        # battery: 2S Li-ion, 0.17 ohm, 2500 mAh; ESP32 + sensors + servo ~0.35 A on top of the motors
        self.i_batt = 0.35 + i_m + self.b.servo_load()
        self.soc -= self.i_batt * self.b.dt / (2.5 * 3600)
        self.vbat = max(0.0, 2 * cell_ocv(self.soc) - self.i_batt * 0.17)

    # ------------------------------------------------------------------ main loop
    def run(self, nvs_cmd, clues):
        b = self.b
        self.open()
        b.robot.step(16)
        tick = 0
        wall0, sim0 = time.perf_counter(), b.robot.getTime()
        while True:
            self.pump()
            self.apply()
            if b.robot.step(16) == -1:
                break
            tick += 1
            self.tick = tick
            try:
                self.ser.write(self.frame(tick, nvs_cmd if tick < 50 else 0, clues))
            except serial.SerialTimeoutException:
                pass
            # keep simulated time on the wall clock (the ESP32 runs in real time)
            ahead = (b.robot.getTime() - sim0) - (time.perf_counter() - wall0)
            if ahead > 0:
                time.sleep(ahead)
            else:
                self.lag_max = max(self.lag_max, -ahead)
            now = b.robot.getTime()
            if now - self.stat_t >= 10.0:
                self.stat_t = now
                lat = self.lat_sum / max(1, self.lat_n)
                self.lat_sum = self.lat_n = 0
                b.note(f"HIL: {self.n_act} ESP32 packets in 10 s, commands based on sensor frames {lat:.2f} frames old, "
                       f"longest control-loop gap "
                       f"{self.gap_max / 1000:.1f} ms, lowest free heap {self.heap_min} B, simulation behind the wall clock by up to "
                       f"{self.lag_max * 1000:.0f} ms, battery {self.vbat:.2f} V")
                self.n_act, self.gap_max, self.heap_min, self.lag_max = 0, 0, 1 << 30, 0.0
        self.ser.close()
