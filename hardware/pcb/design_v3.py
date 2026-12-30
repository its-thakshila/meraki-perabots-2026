"""Main board v3: single-sided PCB, one connector per device (all of a device's pins together, named on the silk).

Robot frame, top view: x forward, y left, mm. Board x -22..38, y -35..35 (the perfboard was x -22..28: the extra 10 mm
at the front sits over the encoder plugs, between the top-deck standoffs). Mounting holes unchanged.

Connector groups are laid out like small rails, one column per device:
  I2C group (front left):  rows GND / 3V3 / SDA / SCL (+XSHUT under ToF R); columns IMU, ToF L, Colour, ToF R, PCF I2C,
                           then ENC L / ENC R (GND / 3V3 / OUT)
  Sonar group (front middle-right): rows GND / 5V / TRIG / ECHO; columns SONAR F, R, L, Rt (TRIG shared F+R, L+Rt)
  LINE (front right, 1x8), BUTTONS (rear left, 1x7), SERVO (rear, 1x3), BACKSTOP (1x2), power pads.

    python design_v3.py   -> design.json   (then make_pcb.py place, router.py)
"""
import json
import os

HERE = os.path.dirname(os.path.abspath(__file__))
P = 2.54
X0, Y0 = 16.97, 26.67                      # ESP32 VIN pin = lattice origin

BOARD = (-22.0, 38.0, -35.0, 35.0)
HOLES = [(24.59, 29.21), (24.59, -29.21), (-16.05, 11.43), (-16.05, -11.43)]

ESP_F = ["VIN", "GND", "13", "12", "14", "27", "26", "25", "33", "32", "35", "34", "39", "36", "EN"]     # front row, y 26.67 -> -8.89
ESP_R = ["3V3", "GND", "15", "2", "4", "16", "17", "5", "18", "19", "21", "RX0", "TX0", "22", "23"]
GPIO = {   # signal -> ESP32 GPIO (v3).  front row faces the sensor groups, rear row faces buttons / servo / TB6612
    "SCL": "13", "BACKSTOP": "12", "SDA": "14", "ENC L": "27", "ENC R": "26", "TRIG FR": "33", "TRIG LR": "32",
    "ECHO F": "35", "ECHO R": "34", "ECHO L": "39", "ECHO Rt": "36",
    "START": "15", "CAL": "2", "BLUE": "4", "GREEN": "16", "VBAT sense": "25", "SERVO": "17",
    "PWMA": "5", "AIN2": "18", "AIN1": "19", "BIN1": "21", "BIN2": "22", "PWMB": "23",
}
gnet = {v: k for k, v in GPIO.items()}

SOCK = ("Connector_PinSocket_2.54mm", "PinSocket_1x{:02d}_P2.54mm_Vertical")
HEAD = ("Connector_PinHeader_2.54mm", "PinHeader_1x{:02d}_P2.54mm_Vertical")
RES = ("Resistor_THT", "R_Axial_DIN0207_L6.3mm_D2.5mm_P7.62mm_Horizontal")
PAD = ("Connector_Wire", "SolderWire-0.5sqmm_1x01_D0.9mm_OD2.1mm")
comps, labels = [], []


PIN_NAME = {"ECHO F raw": "ECHO", "ECHO R raw": "ECHO", "ECHO L raw": "ECHO", "ECHO Rt raw": "ECHO", "TRIG FR": "TRIG",
            "TRIG LR": "TRIG", "ENC L": "OUT", "ENC R": "OUT", "XSHUT R": "XSHUT", "5V5": "5V5", "SERVO": "SIG", "BACKSTOP": "SIG"}


def comp(ref, value, kind, pins, nets, label=None, pinlabels=None, lab_at=None):
    lib, fp = kind
    if "{" in fp:
        fp = fp.format(len(pins))
    names = [PIN_NAME.get(n, n) if n else "" for n in nets]
    if ref == "J_LINE":
        names = ["GND", "5V", "1", "2", "3", "4", "5", "6"]
    comps.append({"ref": ref, "value": value, "lib": lib, "fp": fp, "pins": pins, "nets": nets, "show_ref": False,
                  "label": label or value, "pinnames": names})
    if label:
        lx, ly = lab_at if lab_at else (pins[0][0] + 2.0, pins[0][1])
        labels.append({"text": label, "x": lx, "y": ly, "h": 1.0})
    for (x, y), t in zip(pins, pinlabels or []):
        if t:
            labels.append({"text": t, "x": x, "y": y, "h": 0.7, "pin": True})


def esp_net(lab):
    if lab in ("VIN",):
        return "5V"
    if lab in ("GND", "3V3"):
        return lab
    if lab in gnet:
        return gnet[lab]
    return None


row = lambda i: X0 + P * i                  # x of lattice row i (i=0 = ESP front row)
col = lambda j: Y0 - P * j                  # y of lattice column j (j=0 = ESP pin 1 column)

# ---------------------------------------------------------------- modules
comp("U1A", "ESP32 DevKit (VIN row)", SOCK, [(row(0), col(j)) for j in range(15)], [esp_net(l) for l in ESP_F])
comp("U1B", "ESP32 DevKit (3V3 row)", SOCK, [(row(-10), col(j)) for j in range(15)], [esp_net(l) for l in ESP_R])
PCF_N = ["XSHUT R", "RED-K", "LINE 1 PCF", "LINE 2 PCF", "LINE 3 PCF", "LINE 4 PCF", "LINE 5 PCF", "LINE 6 PCF", None]   # P0 XSHUT, P1 red LED, P2-P7 line
comp("U2", "PCF8574 module P0..P7 INT", SOCK, [(row(-3), col(3 + j)) for j in range(9)], PCF_N)
TB_L = ["PWMA", "AIN2", "AIN1", "STBY", "BIN1", "BIN2", "PWMB", "GND"]
TB_P = ["VBAT", "5V", "GND", "MOTOR A01", "MOTOR A02", "MOTOR B02", "MOTOR B01", None]   # VCC on 5 V (TB6612 VIH = 2 V)
comp("U3A", "TB6612 logic", SOCK, [(row(-4 - i), col(16)) for i in range(8)], [("5V" if n == "STBY" else n) for n in TB_L])
comp("U3B", "TB6612 power", SOCK, [(row(-4 - i), col(22)) for i in range(8)], TB_P)

# ---------------------------------------------------------------- I2C + encoder group (front left)
R_GND, R_3V3, R_SDA, R_SCL, R_X = row(7), row(6), row(5), row(4), row(3)
cols_i2c = [("IMU", ["GND", "3V3", "SDA", "SCL"]), ("ToF L", ["GND", "3V3", "SDA", "SCL"]),
            ("COLOUR", ["GND", "3V3", "SDA", "SCL"]), ("ToF R", ["GND", "3V3", "SDA", "SCL", "XSHUT R"]),
            ("PCF I2C", ["GND", "3V3", "SDA", "SCL"])]
rows_x = [R_GND, R_3V3, R_SDA, R_SCL, R_X]
for k, (name, nets) in enumerate(cols_i2c):
    y = col(0) - P * k
    comp(f"J_{name.replace(' ', '')}", name, HEAD, [(rows_x[i], y) for i in range(len(nets))], nets,
         label=name, pinlabels=None, lab_at=(row(7) + 2.0, y))
for k, (name, sig) in enumerate((("ENC L", "ENC L"), ("ENC R", "ENC R"))):
    y = col(0) - P * (len(cols_i2c) + 1 + k)
    comp(f"J_{name.replace(' ', '')}", name, HEAD, [(R_GND, y), (R_3V3, y), (R_SDA, y)], ["GND", "3V3", sig],
         label=name, lab_at=(row(7) + 2.0, y))
labels += [{"text": t, "x": x, "y": col(0) + 2.4, "h": 0.7} for t, x in (("GND", R_GND), ("3V3", R_3V3), ("SDA", R_SDA), ("SCL", R_SCL))]
labels.append({"text": "XSHUT", "x": R_X, "y": col(3) + 2.6, "h": 0.7})
labels.append({"text": "OUT", "x": R_SDA, "y": col(7) - 2.2, "h": 0.7})

# ---------------------------------------------------------------- sonar group (front, right of centre)
S_GND, S_5V, S_TRIG, S_ECHO = row(7), row(6), row(5), row(4)
son = [("SONAR F", "TRIG FR", "ECHO F raw"), ("SONAR R", "TRIG FR", "ECHO R raw"),
       ("SONAR L", "TRIG LR", "ECHO L raw"), ("SONAR Rt", "TRIG LR", "ECHO Rt raw")]
for k, (name, trig, echo) in enumerate(son):
    y = col(11) - P * k
    comp(f"J_{name.replace(' ', '')}", name, HEAD, [(S_GND, y), (S_5V, y), (S_TRIG, y), (S_ECHO, y)], ["GND", "5V", trig, echo],
         label=name.replace("SONAR ", "S"), lab_at=(row(7) + 2.0, y))
labels += [{"text": t, "x": x, "y": col(11) + 2.4, "h": 0.7} for t, x in (("GND", S_GND), ("5V", S_5V), ("TRIG", S_TRIG), ("ECHO", S_ECHO))]
labels.append({"text": "SONARS", "x": row(7) + 2.0, "y": col(11) + 3.5, "h": 1.0})

# ---------------------------------------------------------------- line array (front right): GND, 5V, D1..D6 along the front row
line_nets = ["GND", "5V"] + [f"LINE {k}" for k in range(1, 7)]
comp("J_LINE", "LINE", HEAD, [(row(7), col(15) - P * k) for k in range(8)], line_nets,
     label="LINE", lab_at=(row(7) + 2.0, col(15) - 3 * P),
     pinlabels=None)
labels += [{"text": t, "x": row(6) - 0.2, "y": col(15) - P * k, "h": 0.6} for k, t in enumerate(["G", "5V", "1", "2", "3", "4", "5", "6"])]

for k in range(6):                                # line resistors: one standing 2.2 k under each LINE pin
    y = col(15) - P * (k + 2)
    comp(f"RL{k + 1}", "2.2k", ("Resistor_THT", "R_Axial_DIN0207_L6.3mm_D2.5mm_P2.54mm_Vertical"),
         [(row(5), y), (row(6), y)], [f"LINE {k + 1} PCF", f"LINE {k + 1}"])   # body on the row-5 hole, away from the plug

# ---------------------------------------------------------------- rear: buttons, servo, backstop
B_X = row(-11.6)
btn = [("3V3", "3V3"), ("GND", "GND"), ("START", "START"), ("CAL", "CAL"), ("BLUE", "BLUE"), ("GREEN", "GREEN"), ("RED-K", "RED-K")]
comp("J_BTN", "BUTTONS", HEAD, [(row(-11.5), col(k)) for k in range(7)], [n for n, _ in btn],
     label="BUTTONS", lab_at=(row(-11.5) - 2.6, col(3)))
labels += [{"text": t, "x": row(-11.5) - 1.6, "y": col(k), "h": 0.55} for k, (_, t) in enumerate(btn)]
comp("J_SERVO", "SERVO", HEAD, [(row(-11.5), col(8)), (row(-11.5), col(9)), (row(-11.5), col(10))], ["SERVO", "5V5", "GND"],
     label="SERVO", lab_at=(row(-11.5) - 2.6, col(9)))
labels += [{"text": t, "x": row(-11.5) - 1.6, "y": col(8 + k), "h": 0.55} for k, t in enumerate(["SIG", "5V5", "GND"])]
comp("J_BACK", "BACKSTOP", HEAD, [(row(1), col(-2.0)), (row(2), col(-2.0))], ["BACKSTOP", "GND"],
     label="BACK", lab_at=(row(1) - 1.8, col(-2.0)))

# ---------------------------------------------------------------- power pads
pads = [("W_5VA", "5V in (ESP)", (row(-1.5), col(-2.4)), "5V"),
        ("W_5VB", "5V in (sensors)", (row(6), col(9.5)), "5V"),
        ("W_GND1", "GND in", (row(7), col(9.5)), "GND"),
        ("W_VBAT", "VBAT in", (row(-4), col(23.3)), "VBAT"),
        ("W_GNDP", "GND (battery -)", (row(-6), col(23.3)), "GND"),
        ("W_A01", "A01", (row(-7), col(23.3)), "MOTOR A01"),
        ("W_A02", "A02", (row(-8), col(23.3)), "MOTOR A02"),
        ("W_B02", "B02", (row(-9), col(23.3)), "MOTOR B02"),
        ("W_B01", "B01", (row(-10), col(23.3)), "MOTOR B01"),
        ("W_5V5", "5V5 in (LM2596 +)", (row(-14.2), col(9.0)), "5V5"),
        ("W_GNDS", "GND (LM2596 -)", (row(-14.2), col(10.5)), "GND")]
for ref, lab, xy, net in pads:
    comp(ref, lab, PAD, [xy], [net])
    labels.append({"text": lab.split(" (")[0].replace("MOTOR ", ""), "x": xy[0] - 1.9, "y": xy[1], "h": 0.55})

# ---------------------------------------------------------------- resistors (positions refined by hand after routing tries)
def res(ref, val, a, b, na, nb):
    comp(ref, val, RES, [a, b], [na, nb])


# echo dividers, between the sonar group and the ESP32: 1 k raw -> node (= ESP pin), 2.2 k node -> GND
for k, (name, trig, echo) in enumerate(son):
    y = col(11) - P * k
    node = "ECHO " + name.split()[1]
    res(f"RE{k + 1}", "1k", (row(3), y), (row(3) - 7.62, y), echo, node) if False else None
# (placed by the spot finder in dump step below)
json.dump({"board": BOARD, "holes": HOLES, "components": comps, "labels": labels, "gpio": GPIO,
           "extra_res": [
               # ref, value, net a, net b, preferred centre (x, y)
               ["RE1", "1k", "ECHO F raw", "ECHO F", (row(2), col(11))],
               ["RE2", "1k", "ECHO R raw", "ECHO R", (row(2), col(12))],
               ["RE3", "1k", "ECHO L raw", "ECHO L", (row(2), col(13))],
               ["RE4", "1k", "ECHO Rt raw", "ECHO Rt", (row(2), col(14))],

               ["RG1", "2.2k", "ECHO F", "GND", (row(1), col(10))],
               ["RG2", "2.2k", "ECHO R", "GND", (row(1), col(11))],
               ["RG3", "2.2k", "ECHO L", "GND", (row(1), col(12))],
               ["RG4", "2.2k", "ECHO Rt", "GND", (row(1), col(13))],
               ["RV1", "10k", "VBAT", "VBAT sense", (row(-2), col(19))],
               ["RV2", "3.3k", "VBAT sense", "GND", (row(-2), col(19))],
               ["C1", "470uF", "VBAT", "GND", (row(-1), col(23))],
           ]}, open(os.path.join(HERE, "design_v3_raw.json"), "w"), indent=1)
print(len(comps), "components placed by hand")
