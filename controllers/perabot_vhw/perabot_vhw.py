"""Webots bridge: runs the robot FIRMWARE (perabot_fw.exe = firmware/ + sim/vhw virtual
electronics) and exchanges raw physics with it every 16 ms.

Webots -> firmware: raw distances, line reflectance, camera colour, gyro/accel, wheel angles,
                    button keys (S = start, C = calibrate), back-stop contact, servo load
firmware -> Webots: TB6612 motor terminal voltage + mode, servo pulse width, LEDs, rail voltages

controllerArgs (all optional):
  autostart          press START 2 s after boot (as if a person pressed the button)
  buttons=C@2,C@2.5,S@3.5   scripted presses (S start, C calibrate, @ seconds after boot, 0.12 s each;
                     C@2+2 holds for 2 s)
  clues=B,G,R,L      pre-load maze clues into the robot's flash (to test a trial-3 restart)
  seed=N             noise seed
  soc=0.9            battery state of charge at power-on
  netlist=PATH       wiring file (default hardware/electronics/netlist.json)

Logs: vhw_run.log (firmware Serial + virtual-electronics diagnostics), vhw_power.csv.

Hardware in the loop: with PERABOT_HIL_PORT=COM8 in the environment (tools/run_hil.py) the REAL ESP32
on that port runs the firmware instead of perabot_fw.exe - see hil_bridge.py.
"""
import math
import os
import struct
import subprocess
import sys
import threading

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, os.path.join(ROOT, "controllers", "perabot_main"))
sys.path.insert(0, os.path.join(ROOT, "sim", "vhw"))

from controller import Keyboard, Robot   # noqa: E402

import netlist as netlist_mod            # noqa: E402
import perabot_hal as hm                 # noqa: E402

S_FMT = "<II4f2f6f3f3f3f2d2ffBBBB"
A_FMT = "<II2f2BBBf4fffB3x"
S_SIZE, A_SIZE = struct.calcsize(S_FMT), struct.calcsize(A_FMT)
MAGIC_S, MAGIC_A = 0x53574856, 0x41574856
EXIT_TEXT = {3: "esp_restart()", 4: "BROWNOUT reset", 5: "BOOT FAILED (strapping pin)", 6: "FUSE BLOWN"}



class Bridge:
    def __init__(self):
        self.robot = Robot()
        args = dict(a.split("=", 1) if "=" in a else (a, "1") for a in sys.argv[1:])
        self.autostart = "autostart" in args
        self.presses = []
        for item in filter(None, args.get("buttons", "").split(",")):
            key, at = item.split("@")
            hold = 0.12
            if "+" in at:
                at, hold = at.split("+")
            self.presses.append((key.upper(), float(at), float(hold)))
        if self.autostart:
            self.presses.append(("S", 2.0, 0.12))
        self.seed = int(args.get("seed", 1))
        self.soc = float(args.get("soc", 0.9))
        self.hal = hm.PeraBotHAL(self.robot, 16, seed=self.seed)
        self.dt = self.hal.dt
        # PERABOT_RUN_DIR (set by tools/run_vhw.py --run-dir) keeps parallel runs apart
        self.run_dir = os.environ.get("PERABOT_RUN_DIR") or HERE
        os.makedirs(self.run_dir, exist_ok=True)
        self.log = open(os.path.join(self.run_dir, "vhw_run.log"), "w", encoding="utf8")
        self.csv = open(os.path.join(self.run_dir, "vhw_power.csv"), "w", encoding="utf8")
        self.csv.write("t,vbat,v5,v3v3,vservo,i_batt,soc,motorL_V,motorR_V,servo_us,leds\n")
        src = args.get("netlist", os.path.join(ROOT, "hardware", "electronics", "netlist.json"))
        self.netlist = netlist_mod.to_flat(src, os.path.join(self.run_dir, "netlist.flat.txt"))
        self.nvs = os.path.join(self.run_dir, "nvs.txt")
        self.clues = [int(v) for v in args["clues"].split(",")] if "clues" in args else None
        if "clues" in args:
            b, g, r, l = (int(v) for v in args["clues"].split(","))
            kept = []
            if os.path.exists(self.nvs):
                kept = [ln for ln in open(self.nvs, encoding="utf8") if not ln.startswith("run/clues ")]
            with open(self.nvs, "w", encoding="utf8") as f:
                f.writelines(kept)
                f.write("run/clues " + struct.pack("<4i", b, g, r, l).hex() + "\n")
        self.exe = os.path.join(HERE, "perabot_fw.exe")
        self.proc = None
        self.dead = False
        self.wheel_last = [None, None]
        self.boots = 0
        self.boot_t = None

    # ------------------------------------------------------------------ firmware process
    def start_fw(self):
        self.boots += 1
        cmd = [self.exe, "--netlist", self.netlist, "--nvs", self.nvs, "--seed", str(self.seed + self.boots),
               "--soc", str(self.soc)]
        self.proc = subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                                     bufsize=0, cwd=self.run_dir)
        self.boot_t = self.robot.getTime()
        threading.Thread(target=self._pump_stderr, args=(self.proc,), daemon=True).start()
        self.proc.stdin.write(self.sensor_frame(0))

    def _pump_stderr(self, proc):
        for raw in proc.stderr:
            line = raw.decode("utf8", "replace").rstrip()
            parts = line.split(" ", 2)
            text = parts[2] if len(parts) == 3 else line
            self.fw_line(text, "FW " if parts[0] == "SER" else "ELEC")

    def fw_line(self, text, tag="FW "):
        msg = f"[{self.robot.getTime():8.3f}s] {tag} {text}"
        print(msg)
        self.log.write(msg + "\n")
        self.log.flush()
        if "MISSION " in text:
            self.robot.setCustomData("done")        # lets the simulation judge finish the run

    def note(self, text):
        msg = f"[{self.robot.getTime():8.3f}s] SIM  {text}"
        print(msg)
        self.log.write(msg + "\n")
        self.log.flush()

    # ------------------------------------------------------------------ frames
    def sensor_frame(self, tick):
        h = self.hal
        sonar = [h._sonar_dev["sonar_" + n].getValue() for n in ("front", "rear", "left", "right")]
        tof = [h._tof_dev["tof_left"].getValue(), h._tof_dev["tof_right"].getValue()]
        line = [h._line_raw(i) for i in range(6)]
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
        gyro = list(h._gyro.getValues())
        accel = list(h._accel.getValues())
        wheel, omega = [], []
        for i, side in enumerate(("left", "right")):
            a = h._enc[side].getValue()
            a = 0.0 if math.isnan(a) else a
            last = self.wheel_last[i]
            omega.append(0.0 if last is None else (a - last) / self.dt)
            self.wheel_last[i] = a
            wheel.append(a)
        start, cal = self.keys_now()
        backstop = h._backstop.getValue() > 0.5
        return struct.pack(S_FMT, MAGIC_S, tick, *sonar, *tof, *line, *cam, *gyro, *accel, *wheel, *omega,
                           self.servo_load(), int(backstop), int(start), int(cal), 0)

    def keys_now(self):
        """(START, CALIBRATE) pressed now: Webots keyboard S / C, or the scripted presses."""
        h = self.hal
        keys = set()
        k = h._kb.getKey()
        while k != -1:
            keys.add(k & Keyboard.KEY)
            k = h._kb.getKey()
        if self.boot_t is None:
            return False, False
        t_boot = self.robot.getTime() - self.boot_t
        pressed = {k for k, at, hold in self.presses if self.boots == 1 and at <= t_boot < at + hold}
        return ord("S") in keys or "S" in pressed, ord("C") in keys or "C" in pressed

    def servo_load(self):
        h = self.hal
        if abs(h._servo_target - h._servo_angle) > math.radians(1):
            return 0.35                                  # moving
        if h._servo_angle > math.radians(60):
            return 0.12                                  # holding the folded claw against the band
        return 0.25 if h._jaw_blocked else 0.04          # gripping a piece / idle

    # ------------------------------------------------------------------ actuators
    def apply(self, a):
        _, tick, vl, vr, ml, mr, leds, servo_pw, servo_us, vb, v5, v33, vs, ib, soc, status = a
        h = self.hal
        for side, v, mode in (("left", vl, ml), ("right", vr, mr)):
            if mode == 1:
                mag = max(0.0, abs(v) - hm.MOTOR_DEADBAND_V)
                target, tau = math.copysign(mag * hm.MOTOR_RAD_S_PER_VOLT * hm.MOTOR_GAIN[side], v), hm.MOTOR_TAU
            elif mode == 2:
                target, tau = 0.0, 0.02                  # short brake
            else:
                target, tau = 0.0, 0.35                  # coast
            h._omega[side] += (target - h._omega[side]) * min(1.0, self.dt / tau)
            m = h._motor[side]
            m.setVelocity(max(-m.getMaxVelocity(), min(m.getMaxVelocity(), h._omega[side])))
        if servo_pw and servo_us > 0:
            h._servo_target = math.radians(max(0.0, min(180.0, (servo_us - 500.0) / 1900.0 * 180.0)))
        elif not servo_pw:
            h._servo_target = 0.0                        # unpowered servo: the band pulls the claw down
        h._update_claw()
        h.set_led("blue", leds & 1)
        h.set_led("green", leds & 2)
        h.set_led("red", leds & 4)
        if tick % 8 == 0:
            self.csv.write(f"{self.robot.getTime():.3f},{vb:.3f},{v5:.3f},{v33:.3f},{vs:.3f},{ib:.3f},{soc:.4f},"
                           f"{vl:.2f},{vr:.2f},{servo_us:.0f},{leds}\n")

    def stop_motors(self):
        for side in ("left", "right"):
            self.hal._omega[side] = 0.0
            self.hal._motor[side].setVelocity(0.0)

    # ------------------------------------------------------------------ main loop
    def run(self):
        if os.environ.get("PERABOT_HIL_PORT"):
            import hil_bridge
            self.boots = 1
            keep = os.environ.get("PERABOT_HIL_KEEP_NVS")
            hil_bridge.HilBridge(self).run(1 if self.clues else (0 if keep else 2), self.clues or [0, 0, 0, 0])
            return
        if not os.path.exists(self.exe):
            self.note("perabot_fw.exe missing - run: python tools/build_vhw.py")
            return
        self.robot.step(16)
        self.start_fw()
        tick = 0
        while True:
            if not self.dead:
                data = self.proc.stdout.read(A_SIZE)
                if len(data) < A_SIZE:
                    code = self.proc.wait()
                    self.note(f"firmware stopped: {EXIT_TEXT.get(code, f'exit {code}')}")
                    if code in (3, 4):
                        self.note("ESP32 reboots - everything in RAM (maze clues, map) is lost")
                        self.start_fw()
                        continue
                    self.dead = True
                    self.stop_motors()
                else:
                    self.apply(struct.unpack(A_FMT, data))
            if self.robot.step(16) == -1:
                break
            tick += 1
            if not self.dead:
                try:
                    self.proc.stdin.write(self.sensor_frame(tick))
                except (BrokenPipeError, OSError):
                    pass
        if self.proc and self.proc.poll() is None:
            self.proc.kill()


Bridge().run()
