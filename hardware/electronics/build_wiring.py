"""Builds wiring.html: power tree, signal wiring, detail circuits, pin maps and the
minor-parts shopping list for the PeraBot final-round robot.

    python build_wiring.py

Pin map and parts follow the decisions of 9-17 Nov 2026 (ESP32-WROOM-32, PCF8574,
4x HC-SR04, 2x VL53L0X, TCS34725, MPU6050, 2x MD0369, TB6612FNG, MG90S,
MP1584 logic rail, LM2596 servo rail, 2S 18650)."""

import html
import pathlib

HERE = pathlib.Path(__file__).parent


def esc(s):
    return html.escape(str(s), quote=True)


# ============================================================================ SVG helpers
class Svg:
    def __init__(self, w, h, label):
        self.w, self.h, self.label = w, h, label
        self.parts = []

    def add(self, s):
        self.parts.append(s)

    def line(self, pts, cls, dot_end=False):
        d = "M" + " L".join(f"{x:.1f} {y:.1f}" for x, y in pts)
        self.add(f'<path d="{d}" class="w {cls}"/>')

    def dot(self, x, y, cls):
        self.add(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="3.6" class="dot {cls}"/>')

    def text(self, x, y, s, cls="t", anchor="start", size=None):
        st = f' font-size="{size}"' if size else ""
        self.add(f'<text x="{x:.1f}" y="{y:.1f}" class="{cls}" text-anchor="{anchor}"{st}>{esc(s)}</text>')

    def rect(self, x, y, w, h, cls="box", rx=6):
        self.add(f'<rect x="{x:.1f}" y="{y:.1f}" width="{w:.1f}" height="{h:.1f}" rx="{rx}" class="{cls}"/>')

    def badge(self, x, y, s, cls):
        w = 7.2 * len(s) + 12
        self.add(f'<rect x="{x:.1f}" y="{y - 12:.1f}" width="{w:.1f}" height="17" rx="8.5" class="badge {cls}"/>')
        self.text(x + w / 2, y + 0.5, s, "bt", "middle")
        return w

    def svg(self):
        return (f'<svg viewBox="0 0 {self.w} {self.h}" role="img" aria-label="{esc(self.label)}" '
                f'xmlns="http://www.w3.org/2000/svg">' + "".join(self.parts) + "</svg>")


RAIL_CLS = {"VBAT": "vbat", "5V": "v5", "5V5": "v55", "3V3": "v33"}


def module(svg, x, y, w, title, sub, pins, side, rail=None, notes=(), right_pins=()):
    """Draw a module box. pins: list of labels on `side` ('L' or 'R'); right_pins on the
    opposite side. Returns dict label -> (x, y) of pin endpoints."""
    head = 38
    n = max(len(pins), len(right_pins))
    h = head + n * 24 + len(notes) * 16 + (10 if notes else 4)
    svg.rect(x, y, w, h)
    svg.text(x + 12, y + 22, title, "mt")
    if sub:
        svg.text(x + 12, y + 35, sub, "ms")
    if rail:
        svg.badge(x + w - 7.2 * len(rail) - 22, y + 20, rail, RAIL_CLS[rail])
    out = {}
    for i, p in enumerate(pins):
        py = y + head + 14 + i * 24
        px = x if side == "L" else x + w
        svg.add(f'<line x1="{px - 8 if side == "L" else px}" y1="{py}" x2="{px if side == "L" else px + 8}" y2="{py}" class="stub"/>')
        if side == "L":
            svg.text(x + 10, py + 4, p, "pin")
        else:
            svg.text(x + w - 10, py + 4, p, "pin", "end")
        out[p] = (px - 8 if side == "L" else px + 8, py)
    for i, p in enumerate(right_pins):
        py = y + head + 14 + i * 24
        px = x + w if side == "L" else x
        svg.add(f'<line x1="{px if side == "L" else px - 8}" y1="{py}" x2="{px + 8 if side == "L" else px}" y2="{py}" class="stub"/>')
        if side == "L":
            svg.text(x + w - 10, py + 4, p, "pin", "end")
        else:
            svg.text(x + 10, py + 4, p, "pin")
        out["R:" + p] = (px + 8 if side == "L" else px - 8, py)
    ny = y + head + n * 24 + 8
    for i, t in enumerate(notes):
        svg.text(x + 12, ny + i * 16 + 4, t, "note")
    return out, y + h


# ============================================================================ 1. power tree
def power_svg():
    s = Svg(1500, 720, "Power distribution: 2S 18650 pack through fuse and switch to VBAT, then MP1584 5 V logic, ESP32 3.3 V, LM2596 servo rail and TB6612 motor supply")
    chain = [("2S 18650 pack", "2 cells in series", "7.4 V · 6.4–8.4 V"), ("XT30", "keyed plug", "swap packs fast"),
             ("Fuse T3A", "5×20 mm, slow-blow", "inline holder"), ("Power switch", "SPST rocker ≥ 3 A", "")]
    x, y = 30, 50
    for i, (t, a, b) in enumerate(chain):
        s.rect(x, y, 150, 82)
        s.text(x + 12, y + 26, t, "mt")
        s.text(x + 12, y + 46, a, "ms")
        if b:
            s.text(x + 12, y + 64, b, "ms")
        if i < len(chain) - 1:
            s.line([(x + 150, y + 41), (x + 175, y + 41)], "vbat")
        x += 175
    bus_x = x + 30
    s.line([(x - 25, y + 41), (bus_x, y + 41)], "vbat")
    s.line([(bus_x, y + 41), (bus_x, 600)], "vbat")
    s.text(bus_x + 10, y + 30, "VBAT  6.4–8.4 V", "rl vbat-t")
    BX, LANE, LW = bus_x + 60, 100, 300

    def branch(by, title, sub, cap, out_rail, out_label):
        s.dot(bus_x, by, "vbat")
        s.line([(bus_x, by), (BX, by)], "vbat")
        s.rect(BX, by - 34, 210, 68)
        s.text(BX + 12, by - 10, title, "mt")
        s.text(BX + 12, by + 8, sub, "ms")
        s.text(BX + 12, by + 25, cap, "ms")
        s.line([(BX + 210, by), (BX + 210 + LANE, by)], out_rail)
        s.text(BX + 216, by - 8, out_label, "rl " + out_rail + "-t")
        return BX + 210 + LANE

    def load(lx, by, title, lines, h=68):
        s.rect(lx, by - 34, LW, h)
        s.text(lx + 12, by - 10, title, "mt")
        for i, t in enumerate(lines):
            s.text(lx + 12, by + 8 + i * 17, t, "ms")

    lx = branch(210, "TB6612FNG  VM", "motor power, PWM ≤ 70 %", "470 µF at VM", "vbat", "VBAT")
    load(lx, 210, "2 × TT motors", ["100 nF across each motor's terminals", "AO1/AO2 left · BO1/BO2 right"])
    lx = branch(320, "MP1584EN buck", "set to 5.0 V before connecting", "100 µF on output", "v5", "5 V LOGIC")
    load(lx, 320, "ESP32 VIN (5V pin) · 4 × HC-SR04", ["≈ 0.35 A, peaks 0.45 A", "ESP32 makes 3V3 for the sensors"])
    rx = lx + LW
    s.line([(rx, 320), (rx + 30, 320), (rx + 30, 445), (rx, 445)], "v33")
    load(lx, 445, "3V3 loads, from the ESP32 regulator", ["MPU6050 · TCS34725 · PCF8574 · 2 × VL53L0X",
         "line array · 2 × MD0369 encoders", "TB6612 VCC + STBY · ≈ 0.15 A"], h=86)
    lx = branch(590, "LM2596 buck", "set to 5.5 V before connecting", "1000 µF at the servo", "v55", "5.5 V SERVO")
    load(lx, 590, "MG90S (red +, brown −)", ["hold ≈ 0.1 A · move 0.3 A", "stall ≈ 0.8 A · start surge ≈ 1.2 A (ms)"])
    # battery sense
    s.dot(bus_x, 150, "vbat")
    s.line([(bus_x, 150), (bus_x - 110, 150), (bus_x - 110, 230)], "vbat")
    s.rect(bus_x - 270, 230, 240, 74)
    s.text(bus_x - 258, 254, "Battery sense → GPIO25", "mt")
    s.text(bus_x - 258, 272, "VBAT–10 kΩ–mid–3.3 kΩ–GND", "ms")
    s.text(bus_x - 258, 289, "8.4 V reads 2.08 V at mid", "ms")
    s.line([(30, 685), (1470, 685)], "gnd")
    s.text(30, 675, "GND: one common ground. Pack −, both bucks, ESP32, TB6612, sensors and servo all join here.", "rl gnd-t")
    return s.svg()


# ============================================================================ 2. signal wiring
def signal_svg():
    s = Svg(1500, 1230, "Signal wiring between the ESP32 and every module, with GPIO numbers")
    EX0, EX1 = 600, 790                 # ESP32 box
    LX, LW = 70, 250                    # left modules
    RX, RW = 1010, 230                  # right modules
    KX, KW = 1310, 170                  # PCF8574 children
    left_wires, right_wires = [], []    # (gpio, (x, y), cls, label)

    # ---------------- left column
    y = 40
    p, y2 = module(s, LX, y, LW, "TB6612FNG", "dual motor driver", ["AIN1", "AIN2", "PWMA", "BIN1", "BIN2", "PWMB"], "R",
                   "5V", ["VM ← VBAT · VCC, STBY ← 5 V", "AO1/AO2 → left motor", "BO1/BO2 → right motor"])
    for g, k in ((19, "AIN1"), (18, "AIN2"), (5, "PWMA"), (21, "BIN1"), (22, "BIN2"), (23, "PWMB")):
        left_wires.append((g, p[k], "sig", k))
    y = y2 + 22
    for name, g in (("Encoder left", 27), ("Encoder right", 26)):
        p, y2 = module(s, LX, y, LW, name, "MD0369 IR slot sensor", ["DO"], "R", "3V3", ["AO not used"])
        left_wires.append((g, p["DO"], "enc", "DO"))
        y = y2 + 16
    for name, g in (("Start button", 15), ("Calibrate button", 2)):
        p, y2 = module(s, LX, y, LW, name, "12 mm tactile", ["leg 1"], "R", None, ["leg 2 → GND · internal pull-up"])
        left_wires.append((g, p["leg 1"], "btn", ""))
        y = y2 + 16
    for name, g, r in (("LED blue (blue side)", 4, "100 Ω"), ("LED green (green side)", 16, "100 Ω")):
        p, y2 = module(s, LX, y, LW, name, "5 mm high-brightness", ["anode via " + r], "R", None, ["cathode → GND"])
        left_wires.append((g, p["anode via " + r], "led", ""))
        y = y2 + 16
    p, y2 = module(s, LX, y, LW, "Battery sense divider", "", ["midpoint"], "R", None,
                   ["VBAT – 10 kΩ – mid – 3.3 kΩ – GND", "100 nF mid → GND"])
    left_wires.append((25, p["midpoint"], "vbat", ""))
    left_bottom = y2

    # ---------------- right column
    y = 40
    sonar = {}
    for name in ("front", "rear", "left", "right"):
        p, y2 = module(s, RX, y, RW, f"HC-SR04 {name}", "ultrasonic", ["TRIG", "ECHO"], "L", "5V",
                       ["ECHO via 1 kΩ / 2.2 kΩ divider"])
        sonar[name] = p
        y = y2 + 14
    right_wires.append((33, sonar["front"]["TRIG"], "trig", ""))
    right_wires.append((35, sonar["front"]["ECHO"], "echo", ""))
    right_wires.append((34, sonar["rear"]["ECHO"], "echo", ""))
    right_wires.append((32, sonar["left"]["TRIG"], "trig", ""))
    right_wires.append((39, sonar["left"]["ECHO"], "echo", "VN"))
    right_wires.append((36, sonar["right"]["ECHO"], "echo", "VP"))
    y += 10
    i2c = []
    p, y2 = module(s, RX, y, RW, "MPU6050", "IMU · 0x68", ["SDA", "SCL"], "L", "3V3", ["AD0 → GND · INT open"]); i2c.append(p); y = y2 + 12
    p, y2 = module(s, RX, y, RW, "TCS34725", "colour · 0x29", ["SDA", "SCL"], "L", "3V3", ["LED pin open (LED on) · INT open"]); i2c.append(p); y = y2 + 12
    tof = []
    for name, addr, xs in (("VL53L0X diag-left", "0x29 → 0x30", False), ("VL53L0X diag-right", "0x29 → 0x31", True)):
        p, y2 = module(s, RX, y, RW, name, "ToF · " + addr, ["SDA", "SCL"], "L", "3V3",
                       ["GPIO1 open"] if xs else ["GPIO1 open · XSHUT open (always on)"], right_pins=["XSHUT"] if xs else [])
        i2c.append(p); tof.append(p); y = y2 + 12
    pcf, y2 = module(s, RX, y, RW, "PCF8574", "I/O expander · 0x20", ["SDA", "SCL"], "L", "3V3",
                     ["A0–A2 → GND (0x20)", "INT open"], right_pins=["P0", "P2", "P3", "P4", "P5", "P6", "P7", "P1"])
    i2c.append(pcf); y = y2 + 22
    servo, y2 = module(s, RX, y, RW, "MG90S servo", "gripper", ["signal"], "L", "5V5", ["+ / − from the servo rail"]); y = y2 + 14
    right_wires.append((17, servo["signal"], "pwm", ""))
    sw, y2 = module(s, RX, y, RW, "Back-stop switch", "BU0113 micro switch", ["NO"], "L", None,
                    ["COM → GND · internal pull-up"]); y = y2
    right_wires.append((12, sw["NO"], "btn", ""))
    right_bottom = y

    # ---------------- ESP32 box
    ys = [w[1][1] for w in left_wires + right_wires] + [i2c[0]["SDA"][1], i2c[0]["SCL"][1]]
    top, bot = min(ys) - 60, max(ys) + 50
    s.rect(EX0, top, EX1 - EX0, bot - top, "box esp")
    s.text((EX0 + EX1) / 2, top + 28, "ESP32-WROOM-32", "mt", "middle")
    s.text((EX0 + EX1) / 2, top + 46, "DevKit · logical pin order", "ms", "middle")
    s.text((EX0 + EX1) / 2, bot - 30, "VIN ← 5 V logic", "ms", "middle")
    s.text((EX0 + EX1) / 2, bot - 13, "3V3 → sensor rail · GND", "ms", "middle")

    def esp_pin(side, gpio, py, extra=""):
        if side == "L":
            s.add(f'<line x1="{EX0 - 8}" y1="{py}" x2="{EX0}" y2="{py}" class="stub"/>')
            s.text(EX0 + 8, py + 4, f"GPIO{gpio}{(' ' + extra) if extra else ''}", "gp")
            return (EX0 - 8, py)
        s.add(f'<line x1="{EX1}" y1="{py}" x2="{EX1 + 8}" y2="{py}" class="stub"/>')
        s.text(EX1 - 8, py + 4, f"{(extra + ' ') if extra else ''}GPIO{gpio}", "gp", "end")
        return (EX1 + 8, py)

    for g, (mx, my), cls, _ in left_wires:
        ex, ey = esp_pin("L", g, my)
        s.line([(ex, ey), (mx, my)], cls)
    for g, (mx, my), cls, extra in right_wires:
        ex, ey = esp_pin("R", g, my, extra)
        s.line([(ex, ey), (mx, my)], cls)
    # trigger branches: front+rear share GPIO33, left+right share GPIO32
    for a, b, lane in (("front", "rear", 860), ("left", "right", 880)):
        ya, (xb, yb) = sonar[a]["TRIG"][1], sonar[b]["TRIG"]
        s.dot(lane, ya, "trig")
        s.line([(lane, ya), (lane, yb), (xb, yb)], "trig")
    # I2C bus
    sda_y, scl_y = i2c[0]["SDA"][1], i2c[0]["SCL"][1]
    BX_SDA, BX_SCL = 915, 945
    esp_pin("R", 21, sda_y, "SDA"); esp_pin("R", 22, scl_y, "SCL")
    s.line([(EX1 + 8, sda_y), (i2c[0]["SDA"][0], sda_y)], "sda")
    s.line([(EX1 + 8, scl_y), (i2c[0]["SCL"][0], scl_y)], "scl")
    last = i2c[-1]
    s.line([(BX_SDA, sda_y), (BX_SDA, last["SDA"][1])], "sda")
    s.line([(BX_SCL, scl_y), (BX_SCL, last["SCL"][1])], "scl")
    s.dot(BX_SDA, sda_y, "sda"); s.dot(BX_SCL, scl_y, "scl")
    for dev in i2c[1:]:
        for pin, bx, cls in (("SDA", BX_SDA, "sda"), ("SCL", BX_SCL, "scl")):
            px, py = dev[pin]
            s.dot(bx, py, cls)
            s.line([(bx, py), (px, py)], cls)
    s.text(BX_SDA - 4, sda_y - 10, "I²C SDA", "rl sda-t", "end")
    s.text(BX_SCL + 6, scl_y + 18, "SCL", "rl scl-t")
    # PCF8574 children
    px, py = pcf["R:P0"]
    tx, ty = tof[1]["R:XSHUT"]
    s.line([(px, py), (1282, py), (1282, ty), (tx, ty)], "xs")
    ky = pcf["R:P2"][1] - 44
    s.rect(KX, ky, KW, 44 + 5 * 24 + 10)
    s.text(KX + 12, ky + 22, "Line array", "mt")
    s.text(KX + 12, ky + 37, "Raykha S8 · D1–D6 · 5 V", "ms")
    for i in range(6):
        px, py = pcf[f"R:P{i + 2}"]
        s.line([(px, py), (KX - 8, py)], "line")
        s.add(f'<line x1="{KX - 8}" y1="{py}" x2="{KX}" y2="{py}" class="stub"/>')
        s.text(KX + 10, py + 4, f"D{i + 1} · 2.2 kΩ", "pin")
    px, py = pcf["R:P1"]
    s.rect(KX, py - 4, KW, 48)
    s.text(KX + 12, py + 12, "LED red (status)", "mt")
    s.text(KX + 12, py + 30, "3V3 – 220 Ω – LED – P1", "ms")
    s.line([(px, py), (KX - 8, py)], "led")
    s.text(KX - 4, pcf["R:P0"][1] - 10, "XSHUT", "rl xs-t", "end")
    s.h = max(left_bottom, right_bottom, bot) + 30
    return s.svg()


# ============================================================================ 3. detail circuits
def details_svg():
    s = Svg(1500, 300, "Detail circuits: echo divider, battery divider, button, LED and back-stop switch")

    def res(x, y, vertical, label):
        if vertical:
            s.rect(x - 7, y, 14, 34, "res", 2)
            s.text(x + 14, y + 22, label, "ms")
        else:
            s.rect(x, y - 7, 34, 14, "res", 2)
            s.text(x + 17, y - 12, label, "ms", "middle")

    def gnd(x, y):
        s.add(f'<path d="M{x - 11} {y} L{x + 11} {y} M{x - 7} {y + 5} L{x + 7} {y + 5} M{x - 3} {y + 10} L{x + 3} {y + 10}" class="w gnd"/>')

    def cap(x, y, label):
        s.add(f'<path d="M{x - 10} {y} L{x + 10} {y} M{x - 10} {y + 6} L{x + 10} {y + 6}" class="w gnd"/>')
        s.text(x + 14, y + 7, label, "ms")

    def panel(x, title):
        s.rect(x, 20, 280, 262, "panel", 8)
        s.text(x + 14, 46, title, "mt")

    # echo divider
    x = 20; panel(x, "HC-SR04 ECHO divider ×4")
    s.text(x + 16, 92, "ECHO (5 V)", "pin")
    s.line([(x + 30, 100), (x + 30, 120)], "echo"); res(x + 30, 120, True, "1 kΩ")
    s.line([(x + 30, 154), (x + 30, 176)], "echo"); s.dot(x + 30, 176, "echo")
    s.line([(x + 30, 176), (x + 160, 176)], "echo"); s.text(x + 166, 180, "GPIO 34/35/36/39", "pin")
    s.text(x + 166, 196, "max 3.33 V", "ms")
    res(x + 30, 186, True, "2.2 kΩ"); s.line([(x + 30, 176), (x + 30, 186)], "echo")
    s.line([(x + 30, 220), (x + 30, 238)], "gnd"); gnd(x + 30, 238)
    s.text(x + 16, 270, "1 k / 2.2 k: 3.4 V at the ESP32 pin.", "note")

    # battery divider
    x = 320; panel(x, "Battery sense")
    s.text(x + 16, 82, "VBAT (≤ 8.4 V)", "pin")
    s.line([(x + 30, 90), (x + 30, 106)], "vbat"); res(x + 30, 106, True, "10 kΩ")
    s.line([(x + 30, 140), (x + 30, 160)], "vbat"); s.dot(x + 30, 160, "vbat")
    s.line([(x + 30, 160), (x + 150, 160)], "vbat"); s.text(x + 156, 164, "GPIO25", "pin")
    s.text(x + 156, 180, "≤ 2.08 V", "ms")
    res(x + 30, 170, True, "3.3 kΩ"); s.line([(x + 30, 160), (x + 30, 170)], "vbat")
    s.line([(x + 30, 204), (x + 30, 228)], "gnd"); gnd(x + 30, 228)
    s.line([(x + 110, 160), (x + 110, 196)], "vbat"); cap(x + 110, 196, "100 nF")
    s.line([(x + 110, 202), (x + 110, 228)], "gnd"); gnd(x + 110, 228)
    s.text(x + 16, 270, "< 6.8 V: red LED blinks, swap the pack", "note")

    # button
    x = 620; panel(x, "Start / calibrate button")
    s.text(x + 16, 92, "GPIO15 / GPIO2", "pin")
    s.line([(x + 40, 100), (x + 40, 140)], "btn")
    s.add(f'<path d="M{x + 40} 140 L{x + 70} 128 M{x + 40} 162 L{x + 40} 150" class="w btn"/>')
    s.add(f'<circle cx="{x + 40}" cy="140" r="3" class="dot btn"/><circle cx="{x + 40}" cy="152" r="3" class="dot btn"/>')
    s.line([(x + 40, 162), (x + 40, 200)], "gnd"); gnd(x + 40, 200)
    s.text(x + 90, 140, "internal pull-up", "ms")
    s.text(x + 90, 156, "pressed = LOW", "ms")
    s.text(x + 16, 254, "Strapping pins: no external pull-ups.", "note")
    s.text(x + 16, 270, "Pull-ups are switched on after boot.", "note")

    # LED
    x = 920; panel(x, "Status LED")
    s.text(x + 16, 92, "GPIO4 / GPIO16", "pin")
    s.line([(x + 40, 100), (x + 40, 112)], "led"); res(x + 40, 112, True, "100 Ω blue/green")
    s.line([(x + 40, 146), (x + 40, 160)], "led")
    s.add(f'<path d="M{x + 28} 160 L{x + 52} 160 L{x + 40} 180 Z" class="diode"/><path d="M{x + 28} 181 L{x + 52} 181" class="w led"/>')
    s.line([(x + 40, 181), (x + 40, 210)], "gnd"); gnd(x + 40, 210)
    s.text(x + 16, 254, "Red on PCF8574 P1: 3V3 – 220 Ω", "note")
    s.text(x + 16, 270, "– LED – P1 (P1 LOW = on)", "note")

    # back-stop
    x = 1220; panel(x, "Back-stop switch")
    s.text(x + 16, 120, "internal pull-up (INPUT_PULLUP)", "ms")
    s.line([(x + 30, 140), (x + 30, 160)], "btn"); s.dot(x + 30, 160, "btn")
    s.line([(x + 30, 160), (x + 140, 160)], "btn"); s.text(x + 146, 164, "GPIO12", "pin")
    s.line([(x + 30, 160), (x + 30, 176)], "btn"); s.text(x + 40, 188, "NO", "ms")
    s.add(f'<path d="M{x + 30} 176 L{x + 52} 196 M{x + 30} 206 L{x + 30} 198" class="w btn"/>')
    s.text(x + 40, 214, "COM", "ms")
    s.line([(x + 30, 206), (x + 30, 228)], "gnd"); gnd(x + 30, 228)
    s.line([(x + 110, 160), (x + 110, 196)], "btn"); cap(x + 110, 196, "100 nF")
    s.line([(x + 110, 202), (x + 110, 228)], "gnd"); gnd(x + 110, 228)
    s.text(x + 16, 270, "Wire crosses the hinge: leave slack", "note")
    return s.svg()


# ============================================================================ tables
GPIO = [   # main board v3 (single-sided PCB, 2026-11-25) - must match firmware/src/pins.h
    ("2", "Calibrate button", "in, pull-up", "strapping pin; button open at boot"),
    ("4", "LED blue (blue side)", "out", ""),
    ("5", "TB6612 PWMA (left speed)", "PWM", "strapping pin; TB6612 input pull-down is weak, fine"),
    ("12", "Back-stop switch", "in, pull-up", "strapping: LOW or open at boot only, never an external pull-up"),
    ("13 / 14", "I²C SCL / SDA", "I²C", "100–400 kHz"),
    ("15", "Start button", "in, pull-up", "strapping pin; button open at boot"),
    ("16", "LED green (green side)", "out", ""),
    ("17", "MG90S signal", "PWM 50 Hz", "500–2400 µs"),
    ("18 / 19", "TB6612 AIN2 / AIN1", "out", "left motor direction"),
    ("21 / 22", "TB6612 BIN1 / BIN2", "out", "right motor direction"),
    ("23", "TB6612 PWMB (right speed)", "PWM", ""),
    ("25", "Battery sense", "ADC2", "11 dB attenuation; ADC2 is fine, Wi-Fi is never started"),
    ("26 / 27", "Encoder right / left DO", "interrupt (CHANGE)", "500 µs glitch filter in firmware, stop-before-reverse"),
    ("32 / 33", "TRIG left+right / front+rear sonar", "out", "one pin drives two sonars"),
    ("35 / 34", "ECHO front / rear", "input-only", "via divider"),
    ("39 (VN) / 36 (VP)", "ECHO left / right", "input-only", "via divider"),
]
PCF = [("P0", "VL53L0X diag-right XSHUT (the left one has none, always on)", "output"), ("P1", "Red status LED (sink)", "output, LOW = on"),
       ("P2–P7", "Line array D1–D6 (each through 2.2 kΩ: the array runs on 5 V)", "input (write 1 first)")]
I2C = [("0x20", "PCF8574", "A0–A2 to GND (check your module's jumpers)"), ("0x29", "TCS34725", "fixed"),
       ("0x30 / 0x31", "VL53L0X left / right", "set at every boot: right held off by XSHUT, left re-addressed, then right; new address first, then init()"),
       ("0x68", "MPU6050", "AD0 to GND")]
RAILS = [("VBAT 6.4–8.4 V", "2S pack via fuse and switch", "TB6612 motors, both bucks, battery sense", "0.5–1 A driving, ~2.5 A worst stall"),
         ("5 V logic", "MP1584EN set 5.0 V", "ESP32 VIN, 4 × HC-SR04, line array (Raykha S8)", "≈ 0.42 A, peaks 0.5 A"),
         ("3V3", "ESP32 onboard regulator", "MPU6050, TCS34725, 2 × VL53L0X, PCF8574, 2 encoders, TB6612 VCC", "≈ 0.09 A"),
         ("5.5 V servo", "LM2596 set 5.5 V (needs VBAT ≥ 7.1 V to hold it)", "MG90S", "0.1–0.35 A moving/holding, ~1.2 A start surge for a few ms")]

BOM = [
    ("Resistors (¼ W)", [
        ("1 kΩ", 4, 6, "Echo dividers, top (sonar side)"),
        ("2.2 kΩ", 10, 12, "Echo dividers to GND (4) + line array D1–D6 → PCF8574 (6)"),
        ("10 kΩ", 1, 5, "Battery divider top (back-stop uses the internal pull-up)"),
        ("3.3 kΩ", 1, 5, "Battery divider bottom"),
        ("100 Ω", 2, 5, "Blue and green LEDs (3.3 V drive)"),
        ("220 Ω", 1, 5, "Red LED on PCF8574 P1"),
        ("4.7 kΩ", 0, 4, "Spare I²C pull-ups, only if the bus misbehaves"),
    ]),
    ("Capacitors", [
        ("1000 µF 16 V electrolytic", 1, 2, "Servo rail, across the LM2596 OUT pads on the bottom deck (keeps the servo-start dip to ~0.2 V instead of ~1 V)"),
        ("470 µF 16 V electrolytic", 1, 2, "TB6612 VM"),
        ("100 µF 16 V electrolytic", 1, 3, "5 V logic rail, across the MP1584 OUT pads (halves its dips)"),
        ("100 nF ceramic (104)", 6, 15, "2 motors, battery sense, back-stop, 2 sensor headers"),
    ]),
    ("LEDs, buttons, switches", [
        ("5 mm LED blue, high-brightness", 1, 2, "Blue side indicator"),
        ("5 mm LED green, high-brightness", 1, 2, "Green side indicator"),
        ("5 mm LED red", 1, 2, "Status; blinks in the start menu when the pack is below 6.8 V"),
        ("12 mm tactile button + cap", 2, 3, "Start, calibrate"),
        ("SPST rocker switch, ≥ 3 A", 1, 2, "Main power"),
        ("BU0113 micro switch (10T85)", 1, 2, "Gripper back-stop"),
    ]),
    ("Protection and power wiring", [
        ("Inline 5×20 fuse holder", 1, 1, "Battery lead"),
        ("Fuse T3A 5×20 mm (slow-blow)", 1, 4, "Spares for the event"),
        ("XT30 pair (male + female)", 1, 3, "One male per battery pack"),
        ("2 × 18650 series holder", 1, 2, "One per spare pack, or wired packs"),
        ("(no screw terminals: power wires are soldered into the main board from below)", "", "", ""),
    ]),
    ("Board, connectors, wire", [
        ("5 × 7 cm double-sided perfboard", 1, 2, "Main board (+ a 17 × 8-hole piece for the buttons and LEDs)"),
        ("Female header strip, 2.54 mm", 2, 4, "Socket the ESP32 (match its pin count)"),
        ("Male header strip, 2.54 mm", 2, 4, "Module connectors"),
        ("JST-XH 2.54 kit (2/3/4-pin) or Dupont leads", 1, 1, "Sensor cables, unpluggable"),
        ("22 AWG silicone wire, red + black", "1 m each", "", "Battery, motors, servo power"),
        ("26 AWG wire or ribbon, several colours", "3 m", "", "Signals"),
        ("Heat-shrink assortment, zip ties", 1, 1, ""),
        ("USB data cable for the DevKit (micro-USB or USB-C, check yours)", 1, 1, "Flashing and the serial log; charge-only cables do not work"),
    ]),
    ("Optional", [
        ("2S BMS, 5 A", 0, 1, "Charge protection if packs stay assembled"),
        ("2S Li-ion charger", 0, 1, "If you do not charge cells singly"),
    ]),
]

NOTES = [
    ("Set both buck outputs before connecting anything.", "Power each module from the pack, turn its potentiometer until the multimeter reads 5.0 V (MP1584) and 5.5 V (LM2596), then lock the pot with glue. They often ship at maximum output."),
    ("One ground.", "Pack −, both bucks, ESP32, TB6612, every sensor and the servo share GND. Run motor and servo grounds back to the pack separately from the sensor ground, joined at one point."),
    ("Strapping pins.", "GPIO12 must be LOW at boot, so give it no external pull-up: only the back-stop switch (to GND) is on it. GPIO2, 5 and 15 are fine as wired."),
    ("I²C start-up order.", "The TCS34725 answers at 0x29 whenever it has power, the same address a VL53L0X wakes up at. Only the right VL53L0X has an XSHUT line: hold it LOW, give the left one its new address (0x30) with one write (after an ESP32-only reset it already has it, and the write is harmless), run its init(); then release the right one and do the same at 0x31. Running init() at 0x29 corrupts every read (the virtual electronics caught this)."),
    ("ECHO lines only through the divider.", "The HC-SR04 runs on 5 V and its ECHO is 5 V. GPIO34–39 have no internal pull-ups, which is fine because the sensor drives the line."),
    ("Wire across the gripper hinge.", "The back-stop switch rides on the carriage. Use thin silicone wire with a slack loop and a zip-tie strain relief on both sides of the hinge, so the 147° fold doesn't fatigue it."),
    ("Capacitors close to their loads.", "The transient power simulation (2 µs steps, regulator response, capacitor ESR, servo start surge) shows why each one is there: without the 1000 µF the servo rail dips to ~4.5 V on every servo move, and to ~3.8 V on a flat pack, below what an MG90S tolerates; with it the dip is ~0.2 V. The 100 µF halves the 5 V dips the sonars see. The ESP32's 3.3 V never came close to brownout in any case. Fit the 1000 µF across the LM2596 output pads (short, thick wires on to the main board) and the 470 µF at the TB6612 VM pin."),
    ("Swap packs at 6.8 V.", "The LM2596 needs about 1.6 V of headroom, so below ~7.1 V the servo rail drops under 5.5 V (4.7 V at 6.3 V). Everything still works, but the firmware blinks the red LED in the start menu below 6.8 V: put in a charged pack before the run."),
    ("Noise.", "Solder a 100 nF ceramic across each motor's terminals, and keep motor wires twisted and away from encoder and I²C wires."),
    ("USB and battery together.", "Most ESP32 DevKits have a diode on USB 5 V, so plugging USB in while the pack is on is fine. Check yours before relying on it."),
]


def table(headers, rows, cls=""):
    h = "".join(f"<th>{esc(x)}</th>" for x in headers)
    b = "".join("<tr>" + "".join(f"<td>{esc(c)}</td>" for c in r) + "</tr>" for r in rows)
    return f'<div class="tw"><table class="{cls}"><thead><tr>{h}</tr></thead><tbody>{b}</tbody></table></div>'


def bom_html():
    rows = ""
    for group, items in BOM:
        rows += f"<tr class='grp'><td colspan='4'>{esc(group)}</td></tr>"
        for name, need, buy, use in items:
            rows += (f"<tr><td>{esc(name)}</td><td class='n'>{esc(need)}</td><td class='n'><b>{esc(buy)}</b></td>"
                     f"<td>{esc(use)}</td></tr>")
    return ("<div class='tw'><table class='bom'><colgroup><col style='width:34%'><col style='width:9%'><col style='width:9%'><col></colgroup>"
            "<thead><tr><th>Part</th><th>Used</th><th>Buy</th><th>Where it goes</th></tr></thead>"
            f"<tbody>{rows}</tbody></table></div>"), 0


# ============================================================================ page
def page():
    bom, nparts = bom_html()
    css = (HERE / "wiring.css").read_text(encoding="utf8")
    return f"""<title>PeraBot Wiring Diagram</title>
<meta name="claude:viewport-fit-sides" content="cover">
<link rel="stylesheet" href="https://fonts.googleapis.com/css2?family=IBM+Plex+Sans:wght@400;500;600&family=IBM+Plex+Sans+Condensed:wght@600&family=IBM+Plex+Mono:wght@400;500&display=swap">
<style>
{css}
</style>
<main class="wrap">
<header>
  <p class="eyebrow">PeraBots 2026 · final-round robot · electronics rev A</p>
  <h1>PeraBot Wiring Diagram</h1>
  <p class="lede">Every connection on the robot, the power rails, and the small parts to buy. The ESP32 drives the motors, sonars, servo, buttons and LEDs directly; the I²C bus carries the IMU, colour sensor, two ToF sensors and a PCF8574 that reads the line array.</p>
  <ul class="legend">
    <li><span class="sw vbat"></span>VBAT 6.4–8.4 V</li><li><span class="sw v5"></span>5 V logic</li>
    <li><span class="sw v55"></span>5.5 V servo</li><li><span class="sw v33"></span>3V3</li><li><span class="sw gnd"></span>GND</li>
    <li><span class="sw sda"></span>I²C SDA</li><li><span class="sw scl"></span>I²C SCL</li><li><span class="sw sig"></span>motor control</li>
    <li><span class="sw trig"></span>sonar TRIG</li><li><span class="sw echo"></span>sonar ECHO</li><li><span class="sw enc"></span>encoder</li>
    <li><span class="sw pwm"></span>servo signal</li><li><span class="sw xs"></span>XSHUT</li><li><span class="sw line"></span>line sensor</li>
  </ul>
</header>

<section>
  <h2>1 · Power</h2>
  <p class="cap">The pack feeds three things directly: the motor driver, the 5 V logic buck and the servo buck. Separate bucks keep a servo stall or motor start from browning out the ESP32 and losing the maze clues.</p>
  <div class="fig">{power_svg()}</div>
  {table(["Rail", "Source", "Loads", "Current"], RAILS)}
</section>

<section>
  <h2>2 · Signal wiring</h2>
  <p class="cap">ESP32 pins are drawn in logical order, not their physical order on the board. A dot is a junction; lines that cross without a dot are not connected. The badge on each module is its supply rail.</p>
  <div class="fig wide">{signal_svg()}</div>
</section>

<section>
  <h2>3 · Detail circuits</h2>
  <p class="cap">The five places where you add parts between a pin and a module.</p>
  <div class="fig wide">{details_svg()}</div>
</section>

<section class="cols">
  <div>
    <h2>4 · ESP32 pin map</h2>
    {table(["GPIO", "Connection", "Mode", "Note"], GPIO, "pins")}
  </div>
  <div>
    <h2>PCF8574 pins</h2>
    {table(["Pin", "Connection", "Mode"], PCF)}
    <h2>I²C addresses</h2>
    {table(["Address", "Device", "How"], I2C)}
  </div>
</section>

<section>
  <h2>5 · Small parts to buy</h2>
  <p class="cap"><b>Used</b> is what the wiring needs; <b>Buy</b> includes spares for testing and the event. The modules themselves (ESP32, sensors, TB6612, bucks, servo, encoders, PCF8574, line array) are already on your main parts list.</p>
  {bom}
</section>

<section>
  <h2>6 · Before you power it up</h2>
  <ol class="notes">{"".join(f"<li><b>{esc(a)}</b> {esc(b)}</li>" for a, b in NOTES)}</ol>
</section>
<footer>Generated by hardware/electronics/build_wiring.py · edit the pin map there and rebuild.</footer>
</main>
"""


if __name__ == "__main__":
    out = HERE / "wiring.html"
    out.write_text(page(), encoding="utf8")
    print("wrote", out, out.stat().st_size, "bytes")
